use embassy_time::Duration;
use num_traits::{FloatConst, float::FloatCore};

/// How far one moment lies between two others, from 0 to 1.
///
/// It stays exact until a value type converts it to its own precision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fraction {
    part: Duration,
    whole: Duration,
}

impl Fraction {
    /// `part` out of `whole`. Expects `part <= whole`.
    #[must_use]
    pub const fn new(part: Duration, whole: Duration) -> Self {
        Self { part, whole }
    }

    /// The fraction as a float. An empty `whole` gives 0.
    #[must_use]
    pub fn get<T: FloatCore>(self) -> T {
        let ticks = |d: Duration| T::from(d.as_ticks()).unwrap_or_else(T::zero);
        if self.whole.as_ticks() == 0 {
            return T::zero();
        }
        ticks(self.part) / ticks(self.whole)
    }
}

/// A quantity whose value between two measurements can be inferred.
///
/// How to do that depends on what the quantity is, so pick the type that matches
/// the physics:
///
/// | Quantity | Type | Between measurements |
/// |---|---|---|
/// | temperature, voltage, position | `f32`, `f64` | straight line |
/// | acceleration, field, any vector | arrays, `nalgebra` matrices | straight line per component |
/// | heading, phase, shaft angle | [`Angle`] | shortest way round the circle |
/// | 3D orientation | `nalgebra` `UnitQuaternion` | constant angular velocity |
/// | switch, mode, setpoint | [`Held`] | the earlier value, unchanged |
///
/// For counters (pulses, energy, encoder ticks), interpolate the running total and
/// take differences afterwards. Interpolating per-interval counts would create or
/// destroy counts.
pub trait Interpolate: Clone {
    /// The value `fraction` of the way from `self` to `later`.
    ///
    /// `None` means the measurements do not determine it, for example two headings
    /// exactly half a turn apart.
    fn interpolate(&self, later: &Self, fraction: Fraction) -> Option<Self>;
}

/// A quantity that lives in a vector space, so that averaging it means something.
///
/// Angles, rotations and switch states deliberately do not implement this: the
/// arithmetic mean of 359 degrees and 1 degree is not a heading.
pub trait Linear: Interpolate {}

macro_rules! float {
    ($($t:ty),*) => {$(
        impl Interpolate for $t {
            fn interpolate(&self, later: &Self, fraction: Fraction) -> Option<Self> {
                Some(self + (later - self) * fraction.get::<$t>())
            }
        }

        impl Linear for $t {}
    )*};
}

float!(f32, f64);

impl<T: Interpolate, const N: usize> Interpolate for [T; N] {
    fn interpolate(&self, later: &Self, fraction: Fraction) -> Option<Self> {
        let mut out = self.clone();
        for (out, later) in out.iter_mut().zip(later) {
            *out = out.interpolate(later, fraction)?;
        }
        Some(out)
    }
}

impl<T: Linear, const N: usize> Linear for [T; N] {}

/// An angle in radians, where a full turn is the same as none.
///
/// Interpolates the short way round and returns a value in `[-π, π]`. That is only
/// right if the shaft turns less than half a turn between samples, so choose the
/// track's `max_gap` from the fastest rotation you expect.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct Angle<T>(pub T);

/// Wraps an angle into `[-π, π]`.
fn wrap<T: FloatCore + FloatConst>(radians: T) -> T {
    radians - T::TAU() * (radians / T::TAU()).round()
}

impl<T: FloatCore + FloatConst> Interpolate for Angle<T> {
    fn interpolate(&self, later: &Self, fraction: Fraction) -> Option<Self> {
        let turn = wrap(later.0 - self.0);
        // Half a turn: both ways round are equally short.
        let slack = T::epsilon() * T::from(8)?;
        if turn.abs() >= T::PI() * (T::one() - slack) {
            return None;
        }
        Some(Self(wrap(self.0 + turn * fraction.get::<T>())))
    }
}

/// A state that holds until it changes, such as a switch or a setpoint.
///
/// Never blended: halfway between "open" and "closed" is still "open". The change
/// is dated to the first sample that shows it, so it may really have happened up to
/// one sample period earlier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct Held<T>(pub T);

impl<T: Clone> Interpolate for Held<T> {
    fn interpolate(&self, _later: &Self, _fraction: Fraction) -> Option<Self> {
        Some(self.clone())
    }
}

#[cfg(feature = "nalgebra")]
mod with_nalgebra {
    use nalgebra::{RealField, SMatrix, UnitQuaternion};
    use num_traits::float::FloatCore;

    use super::{Fraction, Interpolate, Linear};

    impl<T: RealField + FloatCore, const R: usize, const C: usize> Interpolate for SMatrix<T, R, C> {
        fn interpolate(&self, later: &Self, fraction: Fraction) -> Option<Self> {
            Some(self + (later - self) * fraction.get::<T>())
        }
    }

    impl<T: RealField + FloatCore, const R: usize, const C: usize> Linear for SMatrix<T, R, C> {}

    impl<T: RealField + FloatCore> Interpolate for UnitQuaternion<T> {
        fn interpolate(&self, later: &Self, fraction: Fraction) -> Option<Self> {
            // Rotations half a turn apart have orthogonal quaternions, and the turn could
            // go either way. `try_slerp` does not report this case, so check for it here.
            let slack = <T as FloatCore>::epsilon() * <T as num_traits::NumCast>::from(8)?;
            if FloatCore::abs(self.coords.dot(&later.coords)) <= slack {
                return None;
            }
            self.try_slerp(later, fraction.get::<T>(), <T as FloatCore>::epsilon())
        }
    }
}
