//! Combine noisy sensors into one estimate, with an honest uncertainty.
//!
//! A [`Kalman`] filter is logic like any other, built from parts you inject: a
//! [`Motion`] model that says how the state evolves, and a [`SensorModel`] per sensor
//! that says what it measures and how noisy it is.
//!
//! ```
//! use embassy_time::Instant;
//! use surf::{Either, Ride, Sample};
//! use surf::kalman::{Estimate, Kalman, LinearMotion, ScalarSensor};
//! use surf::nalgebra::{Matrix2, RowVector2, Vector2};
//!
//! // State: position in m and velocity in m/s. Accelerations are random, with a
//! // density of 0.5 m²/s³.
//! let motion = LinearMotion::constant_velocity(0.5_f32);
//! let sensors = (
//!     ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.2), // position, 0.2 m noise
//!     ScalarSensor::new(RowVector2::new(0.0, 1.0), 0.05), // velocity, 0.05 m/s noise
//! );
//! // Start out ignorant: 0 m and 0 m/s, give or take 10.
//! let start = Estimate::new(Vector2::zeros(), Matrix2::identity() * 100.0);
//! let mut filter = Kalman::new(motion, sensors, start).with_gate(4.0);
//!
//! filter.ride(Sample::new(Instant::from_millis(0), Either::First(3.0)));
//! let out = filter.ride(Sample::new(Instant::from_millis(20), Either::Second(1.0)));
//! let estimate = out.unwrap().value.estimate;
//! assert!((estimate.mean[0] - 3.02).abs() < 0.01);
//! assert!(estimate.sigma(1) < 0.051);
//! ```
//!
//! On a device, feed it with [`InOrder`](crate::InOrder), which merges the sensors by
//! timestamp and yields exactly the `Either` that a pair of sensor models expects.
//!
//! # Feed it raw readings, not aligned rows
//!
//! The filter does not need its inputs to coincide. It moves the state to the exact
//! time of each reading. Rows from [`Align`](crate::align::Align) would harm it: if a
//! slow sensor is interpolated onto faster rows, one reading shows up in several
//! rows. The filter would count it as fresh evidence each time and become
//! overconfident. The same goes for sensors behind a low-pass or rolling filter,
//! whose successive outputs share the same noise. Turn those off, or accept that the
//! reported uncertainty is too small.
//!
//! # What makes it valid
//!
//! - **Exact time steps.** [`LinearMotion`] solves the differential equation over the
//!   real gap between readings, for the noise as well. Splitting a gap in two changes
//!   nothing, so the result does not depend on sample rates or jitter.
//! - **Physical noise units.** Motion noise is a density, per second. It does not need
//!   retuning when a rate changes.
//! - **It can be checked.** Every output carries its [`Verdict::surprise`]. Averaged
//!   over time this equals the number of measured values if your noise figures are
//!   right. Well above means the filter is overconfident, well below that it is too
//!   cautious. [`Health`](crate::health::Health) does this for you while running.
//!
//! # What it assumes
//!
//! Noise is independent between readings, zero on average and roughly Gaussian. A
//! constant sensor bias is none of these. Add the bias to the state if another sensor
//! can reveal it.
//!
//! # Timing errors
//!
//! If a sample states a [`timing`](Sample::timing) error, the filter takes it into
//! account. It assumes the worst: that all timestamps of one sensor are off by the same
//! unknown share of the stated error, for good. That is how clock offsets and latencies
//! behave. Such an error does not average out, so the uncertainty stops shrinking at the
//! level that the timing allows. (This is known as a Schmidt-Kalman filter.) It costs
//! extra work only for samples that state an error.
//!
//! The state is a plain vector. Orientation in 3D does not fit in one. There is
//! [`AttitudeFilter`](crate::attitude::AttitudeFilter) for that.

use embassy_time::Instant;
use nalgebra::{RealField, RowSVector, SMatrix, SVector};
use num_traits::float::FloatCore;

use crate::{
    Either, Ride, Sample, TimeError, Uncertain,
    counter::{Counter, Dropped},
    sample::{Late, seconds},
};

/// A float the filter can compute with: `f32` or `f64`.
pub trait Real: RealField + FloatCore {}

impl<T: RealField + FloatCore> Real for T {}

pub(crate) fn real<T: Real>(value: f64) -> T {
    nalgebra::convert(value)
}

/// What is known about a state of `N` numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Estimate<T, const N: usize> {
    /// The most likely state.
    pub mean: SVector<T, N>,
    /// How uncertain it is, and how the errors are related.
    pub covariance: SMatrix<T, N, N>,
}

impl<T: Real, const N: usize> Estimate<T, N> {
    /// An estimate with a symmetric, positive definite covariance.
    ///
    /// For a starting point, be generous with the uncertainty. Claiming too much
    /// certainty makes the filter ignore good readings, while claiming too little only
    /// costs it a few readings to settle.
    pub const fn new(mean: SVector<T, N>, covariance: SMatrix<T, N, N>) -> Self {
        Self { mean, covariance }
    }

    /// The standard deviation of one element.
    ///
    /// # Panics
    ///
    /// If `index` is not below `N`.
    pub fn sigma(&self, index: usize) -> T {
        nalgebra::ComplexField::sqrt(self.covariance[(index, index)])
    }

    /// One element with its uncertainty, ready for a decision.
    ///
    /// # Panics
    ///
    /// If `index` is not below `N`.
    pub fn element(&self, index: usize) -> Uncertain<T> {
        Uncertain {
            value: self.mean[index],
            sigma: self.sigma(index),
        }
    }

    /// A weighted sum of the state with its uncertainty, for instance the difference
    /// between two elements. Accounts for how their errors are related.
    pub fn weighted(&self, weights: &RowSVector<T, N>) -> Uncertain<T> {
        let variance = (weights * self.covariance).dot(weights);
        Uncertain {
            value: weights.dot(&self.mean.transpose()),
            sigma: nalgebra::ComplexField::sqrt(FloatCore::max(variance, T::zero())),
        }
    }
}

/// How a state changes over a time step. See [`Motion`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step<T, const N: usize> {
    /// The expected new state.
    pub state: SVector<T, N>,
    /// How the new state responds to small changes in the old one (the Jacobian).
    pub transition: SMatrix<T, N, N>,
    /// Covariance of the randomness that entered during the step.
    pub noise: SMatrix<T, N, N>,
}

/// How the state evolves on its own.
///
/// Use [`LinearMotion`] if you can. Implement this yourself for nonlinear physics,
/// which makes the filter an extended Kalman filter.
pub trait Motion<T, const N: usize> {
    /// Moves `state` forward by `dt` seconds.
    fn step(&self, state: &SVector<T, N>, dt: T) -> Step<T, N>;
}

/// Motion that follows `dx/dt = rates * x + drive + noise`.
///
/// That covers drifting offsets, constant velocity, springs, and heat or charge
/// leaking away. Steps of any length are solved exactly, up to rounding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinearMotion<T, const N: usize> {
    rates: SMatrix<T, N, N>,
    drive: SVector<T, N>,
    density: SMatrix<T, N, N>,
}

impl<T: Real, const N: usize> LinearMotion<T, N> {
    /// `rates` is per second. `density` is how fast random influences add variance, in
    /// units of the state squared per second. It must be symmetric.
    pub fn new(rates: SMatrix<T, N, N>, density: SMatrix<T, N, N>) -> Self {
        Self {
            rates,
            drive: SVector::zeros(),
            density,
        }
    }

    /// Adds a constant known influence per second, such as gravity.
    #[must_use]
    pub const fn with_drive(mut self, drive: SVector<T, N>) -> Self {
        self.drive = drive;
        self
    }
}

impl<T: Real> LinearMotion<T, 1> {
    /// A quantity that drifts at random, such as a temperature or a sensor bias.
    ///
    /// After `t` seconds without readings its variance has grown by `density * t`.
    pub fn random_walk(density: T) -> Self {
        Self::new(SMatrix::zeros(), SMatrix::from_element(density))
    }
}

impl<T: Real> LinearMotion<T, 2> {
    /// A position and its velocity, disturbed by random acceleration.
    ///
    /// After `t` seconds the velocity's variance has grown by `density * t`. For
    /// accelerations of about `a` that last about `t` seconds, start with `a² * t`.
    pub fn constant_velocity(density: T) -> Self {
        let (zero, one) = (T::zero(), T::one());
        Self::new(
            SMatrix::<T, 2, 2>::new(zero, one, zero, zero),
            SMatrix::<T, 2, 2>::new(zero, zero, zero, density),
        )
    }
}

impl<T: Real, const N: usize> Motion<T, N> for LinearMotion<T, N> {
    fn step(&self, state: &SVector<T, N>, dt: T) -> Step<T, N> {
        // Solve a short step with a Taylor series, then double it back up. For the
        // series to converge fast, the state must barely change in the short step.
        let half = real::<T>(0.5);
        let size = (self.rates * dt).abs();
        let speed = RealField::max(size.row_sum().max(), size.column_sum().max());
        let (mut h, mut change, mut doublings) = (dt, speed, 0);
        while change > real(0.125) && doublings < 100 {
            h *= half;
            change *= half;
            doublings += 1;
        }

        let mut transition = SMatrix::<T, N, N>::identity();
        let mut noise = self.density * h;
        let mut drive = self.drive * h;
        let (mut f, mut q, mut d) = (transition, noise, drive);
        // The remainder after 12 terms is below the precision of `f64`.
        for k in 1..=12 {
            let k = real::<T>(f64::from(k));
            let next = k + T::one();
            f = self.rates * f * (h / k);
            let grown = self.rates * q;
            q = (grown + grown.transpose()) * (h / next);
            d = self.rates * d * (h / next);
            transition += f;
            noise += q;
            drive += d;
            // Simple models are exact after a few terms.
            if f.iter()
                .chain(q.iter())
                .chain(d.iter())
                .all(num_traits::Zero::is_zero)
            {
                break;
            }
        }
        for _ in 0..doublings {
            noise += transition * noise * transition.transpose();
            drive += transition * drive;
            transition *= transition;
        }
        Step {
            state: transition * state + drive,
            transition,
            noise,
        }
    }
}

/// How well a reading fitted the prediction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
pub struct Verdict<T> {
    /// Which sensor it came from, counting from 0 in the order the models are written.
    pub sensor: usize,
    /// Whether the reading was used. If not, the estimate is a pure prediction.
    pub accepted: bool,
    /// The squared distance between reading and prediction, relative to its expected
    /// size (also called NIS). It averages `values` in a filter with correct noise
    /// figures. Infinite for a reading that makes no sense, such as NaN.
    pub surprise: T,
    /// Which way the reading was off, relative to its expected size. Positive means that
    /// it was higher than predicted. In a filter with correct noise figures it averages 0
    /// with a standard deviation of 1. For readings of several numbers it combines them
    /// all, so its sign has no simple meaning.
    pub lean: T,
    /// How many numbers the reading had.
    pub values: usize,
}

/// The filter's output after a reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Fused<T, const N: usize> {
    /// The state at the time of the reading.
    pub estimate: Estimate<T, N>,
    /// How the reading was judged.
    pub verdict: Verdict<T>,
}

/// How the errors of the estimate are tied to errors that a sensor repeats in every
/// reading. This is what stops the filter from averaging them away.
pub trait Shared<T, const N: usize>: Copy + core::fmt::Debug + Default {
    /// Applies a linear change of the state's error.
    fn transform(&mut self, change: &SMatrix<T, N, N>);
}

/// The [`Shared`] error of a single sensor: its timing offset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Offset<T, const N: usize>(
    /// Covariance between the state and the offset, as a share of the stated error.
    SVector<T, N>,
);

impl<T: Real, const N: usize> Default for Offset<T, N> {
    fn default() -> Self {
        Self(SVector::zeros())
    }
}

impl<T: Real, const N: usize> Shared<T, N> for Offset<T, N> {
    fn transform(&mut self, change: &SMatrix<T, N, N>) {
        self.0 = change * self.0;
    }
}

impl<T, const N: usize, A: Shared<T, N>, B: Shared<T, N>> Shared<T, N> for (A, B) {
    fn transform(&mut self, change: &SMatrix<T, N, N>) {
        self.0.transform(change);
        self.1.transform(change);
    }
}

/// How the state changes over the largest possible timing error.
#[derive(Clone, Copy, Debug)]
struct Slip<T, const N: usize> {
    /// The expected change.
    shift: SVector<T, N>,
    /// Covariance of the part that cannot be foreseen: from not knowing the state's rate
    /// of change exactly, and from randomness during that time.
    spread: SMatrix<T, N, N>,
}

/// What is expected just before a reading is used. See [`SensorModel`].
#[derive(Clone, Copy, Debug)]
pub struct Prediction<'a, T, const N: usize> {
    estimate: &'a Estimate<T, N>,
    slip: Slip<T, N>,
    gate: Option<T>,
    /// How many elements of the state a reading may change. Those after it keep their value and
    /// their uncertainty, but the filter still knows that their errors affect the others.
    open: usize,
}

/// The result of [`Prediction::correct`], for a [`SensorModel`] to return.
#[derive(Clone, Copy, Debug)]
pub struct Correction<T, const N: usize> {
    pub(crate) fused: Fused<T, N>,
    /// How the correction changed the state's previous error.
    kept: SMatrix<T, N, N>,
}

/// The variance of an unknown share between -1 and 1 of the stated timing error.
fn share<T: Real>() -> T {
    real(1.0 / 3.0)
}

impl<'a, T: Real, const N: usize> Prediction<'a, T, N> {
    /// For a reading whose timestamp is exact, and that is never rejected as a glitch.
    pub(crate) fn on_time(estimate: &'a Estimate<T, N>) -> Self {
        Self {
            estimate,
            slip: Slip {
                shift: SVector::zeros(),
                spread: SMatrix::zeros(),
            },
            gate: None,
            open: N,
        }
    }

    /// Lets the reading change only the first `open` elements of the state.
    pub(crate) const fn only(mut self, open: usize) -> Self {
        self.open = open;
        self
    }

    /// The expected state. Linearize around this.
    pub const fn state(&self) -> &SVector<T, N> {
        &self.estimate.mean
    }

    /// Corrects the prediction with a reading of `M` numbers.
    ///
    /// - `residual`: the reading minus what `state` predicts. Wrap it if it is an angle.
    /// - `jacobian`: how the reading responds to small changes in the state.
    /// - `noise`: the reading's covariance.
    /// - `offset`: passed in from [`SensorModel::update`].
    pub fn correct<const M: usize>(
        self,
        residual: SVector<T, M>,
        jacobian: SMatrix<T, M, N>,
        noise: SMatrix<T, M, M>,
        offset: &mut Offset<T, N>,
    ) -> Correction<T, N> {
        let Estimate { mean, covariance } = *self.estimate;
        let reject = |surprise| Correction {
            fused: Fused {
                estimate: *self.estimate,
                verdict: Verdict {
                    sensor: 0,
                    accepted: false,
                    surprise,
                    lean: T::zero(),
                    values: M,
                },
            },
            kept: SMatrix::identity(),
        };

        // The reading is `jacobian * state + push * share + noise`, where the share of the
        // timing error is unknown, never changes and is never estimated.
        let push = jacobian * self.slip.shift;
        let noise = noise + jacobian * self.slip.spread * jacobian.transpose();
        let shared = jacobian * covariance + push * offset.0.transpose();
        let expected = shared * jacobian.transpose()
            + (jacobian * offset.0 + push * share::<T>()) * push.transpose()
            + noise;
        // Fails if the noise or the covariance is not a valid one, or contains NaN.
        let Some(expected) = symmetric(expected).cholesky() else {
            return reject(T::infinity());
        };
        // In units where a normal reading has independent errors of size 1.
        let Some(scaled) = expected.l().solve_lower_triangular(&residual) else {
            return reject(T::infinity());
        };
        let surprise = scaled.norm_squared();
        if !FloatCore::is_finite(surprise) {
            return reject(T::infinity());
        }
        let lean = scaled.sum() / nalgebra::ComplexField::sqrt(real::<T>(M as f64));
        if self.gate.is_some_and(|sigmas| surprise > limit(sigmas, M)) {
            let mut rejected = reject(surprise);
            rejected.fused.verdict.lean = lean;
            return rejected;
        }

        let mut gain = expected.solve(&shared).transpose();
        for row in self.open..N {
            gain.row_mut(row).fill(T::zero());
        }
        // The Joseph form. It costs more than the textbook one, but it is far less
        // sensitive to rounding, which matters with `f32`. It also holds for any gain.
        let kept = SMatrix::<T, N, N>::identity() - gain * jacobian;
        let pushed = gain * push;
        let tied = kept * offset.0;
        let cross = tied * pushed.transpose();
        let covariance = kept * covariance * kept.transpose()
            + gain * noise * gain.transpose()
            + pushed * pushed.transpose() * share::<T>()
            - cross
            - cross.transpose();
        offset.0 = tied - pushed * share::<T>();
        Correction {
            fused: Fused {
                estimate: Estimate {
                    mean: mean + gain * residual,
                    covariance: symmetric(covariance),
                },
                verdict: Verdict {
                    sensor: 0,
                    accepted: true,
                    surprise,
                    lean,
                    values: M,
                },
            },
            kept,
        }
    }
}

/// Removes the asymmetry that rounding causes.
pub(crate) fn symmetric<T: Real, const N: usize>(m: SMatrix<T, N, N>) -> SMatrix<T, N, N> {
    (m + m.transpose()) * real::<T>(0.5)
}

/// The surprise that `values` Gaussian numbers exceed as rarely as one Gaussian number
/// exceeds `sigmas` on one side (Wilson and Hilferty's approximation).
pub(crate) fn limit<T: Real>(sigmas: T, values: usize) -> T {
    let n = real::<T>(values as f64);
    let spread = real::<T>(2.0 / 9.0) / n;
    let root = T::one() - spread + sigmas * nalgebra::ComplexField::sqrt(spread);
    n * root * root * root
}

/// What a sensor measures, and how well.
///
/// Use [`ScalarSensor`] or [`LinearSensor`] if the reading is a weighted sum of the
/// state. Implement this for anything else, such as a distance or a bearing: work out
/// the residual and the Jacobian, and pass them to [`Prediction::correct`].
///
/// A pair of models handles a pair of sensors merged by
/// [`InOrder`](crate::InOrder). Nest the pairs the same way as the sources.
pub trait SensorModel<T, const N: usize> {
    /// What the sensor reports.
    type Value;

    /// Errors that repeat in every reading. Use [`Offset`].
    type Shared: Shared<T, N>;

    /// How many sensors this describes. Leave it at 1 for your own model.
    const SENSORS: usize = 1;

    /// Corrects the prediction with a reading.
    fn update(
        &self,
        value: &Self::Value,
        prediction: Prediction<'_, T, N>,
        shared: &mut Self::Shared,
    ) -> Correction<T, N>;
}

/// A sensor that reports one number: a weighted sum of the state, plus noise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ScalarSensor<T, const N: usize> {
    weights: RowSVector<T, N>,
    variance: T,
}

impl<T: Real, const N: usize> ScalarSensor<T, N> {
    /// `sigma` is the noise's standard deviation, in the unit of the reading. Measure it
    /// by logging the sensor at rest.
    pub fn new(weights: RowSVector<T, N>, sigma: T) -> Self {
        Self {
            weights,
            variance: sigma * sigma,
        }
    }
}

impl<T: Real, const N: usize> SensorModel<T, N> for ScalarSensor<T, N> {
    type Value = T;
    type Shared = Offset<T, N>;

    fn update(
        &self,
        value: &T,
        prediction: Prediction<'_, T, N>,
        shared: &mut Offset<T, N>,
    ) -> Correction<T, N> {
        let residual = SVector::<T, 1>::new(*value) - self.weights * prediction.state();
        let noise = SMatrix::from_element(self.variance);
        prediction.correct(residual, self.weights, noise, shared)
    }
}

/// A sensor that reports `M` numbers at once, each a weighted sum of the state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinearSensor<T, const N: usize, const M: usize> {
    weights: SMatrix<T, M, N>,
    noise: SMatrix<T, M, M>,
}

impl<T: Real, const N: usize, const M: usize> LinearSensor<T, N, M> {
    /// `noise` is the covariance of one reading. It must be symmetric and positive
    /// definite.
    pub const fn new(weights: SMatrix<T, M, N>, noise: SMatrix<T, M, M>) -> Self {
        Self { weights, noise }
    }
}

impl<T: Real, const N: usize, const M: usize> SensorModel<T, N> for LinearSensor<T, N, M> {
    type Value = SVector<T, M>;
    type Shared = Offset<T, N>;

    fn update(
        &self,
        value: &Self::Value,
        prediction: Prediction<'_, T, N>,
        shared: &mut Offset<T, N>,
    ) -> Correction<T, N> {
        let residual = value - self.weights * prediction.state();
        prediction.correct(residual, self.weights, self.noise, shared)
    }
}

impl<T, const N: usize, A: SensorModel<T, N>, B: SensorModel<T, N>> SensorModel<T, N> for (A, B) {
    type Value = Either<A::Value, B::Value>;
    type Shared = (A::Shared, B::Shared);

    const SENSORS: usize = A::SENSORS + B::SENSORS;

    fn update(
        &self,
        value: &Self::Value,
        prediction: Prediction<'_, T, N>,
        shared: &mut Self::Shared,
    ) -> Correction<T, N> {
        // Correcting the state with one sensor also changes how its error relates to the
        // offsets of the others.
        match value {
            Either::First(value) => {
                let correction = self.0.update(value, prediction, &mut shared.0);
                shared.1.transform(&correction.kept);
                correction
            }
            Either::Second(value) => {
                let mut correction = self.1.update(value, prediction, &mut shared.1);
                shared.0.transform(&correction.kept);
                correction.fused.verdict.sensor += A::SENSORS;
                correction
            }
        }
    }
}

/// A Kalman filter, as logic for a rider. See the [module docs](self).
///
/// Emits an updated estimate for every reading. Readings must come in time order. One
/// that is older than the last is dropped, because the state has already moved on. After 8 of
/// them in a row, it takes the last timestamp for wrong and goes on from the new time.
#[derive(Clone, Copy, Debug)]
pub struct Kalman<T, const N: usize, P, S: SensorModel<T, N>> {
    motion: P,
    sensors: S,
    estimate: Estimate<T, N>,
    shared: S::Shared,
    /// When `estimate` is valid. `None` until the first reading.
    at: Option<Instant>,
    late: Late,
    gate: Option<T>,
    dropped: Dropped,
}

impl<T: Real, const N: usize, P: Motion<T, N>, S: SensorModel<T, N>> Kalman<T, N, P, S> {
    /// `start` is what you know at the time of the first reading.
    pub fn new(motion: P, sensors: S, start: Estimate<T, N>) -> Self {
        Self {
            motion,
            sensors,
            estimate: start,
            shared: S::Shared::default(),
            at: None,
            late: Late::default(),
            gate: None,
            dropped: Dropped::NOWHERE,
        }
    }

    /// Ignores readings that are too far off to be noise, such as glitches.
    ///
    /// `sigmas` sets how far. A good reading is rejected about 1 time in 740 at 3, and 1
    /// in 30 000 at 4.
    ///
    /// A gate cannot tell a bad sensor from a filter that is wrong itself. While readings
    /// are being rejected the uncertainty keeps growing, so the filter does open up again,
    /// but slowly: when it is off by `e`, only once the variance reaches about
    /// `(e / sigmas)²`. If you see a long run of rejections in [`Verdict::accepted`] and
    /// cannot wait, start a new filter. Without motion noise it never opens up.
    #[must_use]
    pub const fn with_gate(mut self, sigmas: T) -> Self {
        self.gate = Some(sigmas);
        self
    }

    /// Counts readings that are dropped, because they are late or their time makes
    /// no sense. Those that the [gate](Self::with_gate) rejects are not among them.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.dropped = Dropped(Some(counter));
        self
    }

    /// The estimate at `at`, without any new reading.
    ///
    /// Use it to look ahead, for instance to make up for an actuator's delay. Returns
    /// `None` before the first reading, or for a time before the last one.
    pub fn predict(&self, at: Instant) -> Option<Estimate<T, N>> {
        Some(self.advance(at)?.0)
    }

    /// Uses a reading, or drops it.
    fn update(&mut self, input: &Sample<S::Value>) -> Option<Sample<Fused<T, N>>> {
        let last = *self.at.get_or_insert(input.at);
        if self.late.drops(input.at, last) {
            return None;
        }
        // Only earlier if the clock went back. What is known stays, as if no time had passed.
        self.at = Some(last.min(input.at));
        let (estimate, transition) = self.advance(input.at)?;
        let prediction = Prediction {
            estimate: &estimate,
            slip: self.slip(&estimate, input.timing)?,
            gate: self.gate,
            open: N,
        };
        self.shared.transform(&transition);
        let correction = self
            .sensors
            .update(&input.value, prediction, &mut self.shared);
        self.estimate = correction.fused.estimate;
        self.at = Some(input.at);
        // The estimate already accounts for the timing error.
        Some(Sample::new(input.at, correction.fused))
    }

    /// The estimate at `at`, and how its error follows from the present one.
    fn advance(&self, at: Instant) -> Option<(Estimate<T, N>, SMatrix<T, N, N>)> {
        let dt = seconds(at.checked_duration_since(self.at?)?)?;
        if dt == T::zero() {
            return Some((self.estimate, SMatrix::identity()));
        }
        let step = self.motion.step(&self.estimate.mean, dt);
        let moved = step.transition * self.estimate.covariance * step.transition.transpose();
        let estimate = Estimate {
            mean: step.state,
            covariance: symmetric(moved + step.noise),
        };
        Some((estimate, step.transition))
    }

    /// How far the state can move during the largest possible timing error.
    fn slip(&self, estimate: &Estimate<T, N>, error: TimeError) -> Option<Slip<T, N>> {
        if error == TimeError::NONE {
            return Some(Slip {
                shift: SVector::zeros(),
                spread: SMatrix::zeros(),
            });
        }
        let step = self
            .motion
            .step(&estimate.mean, seconds(error.as_duration())?);
        let change = step.transition - SMatrix::identity();
        let unforeseen = change * estimate.covariance * change.transpose() * share::<T>();
        Some(Slip {
            shift: step.state - estimate.mean,
            // Randomness builds up over half the error on average.
            spread: unforeseen + step.noise * real::<T>(0.5),
        })
    }
}

impl<T, const N: usize, P, S> Ride<Sample<S::Value>> for Kalman<T, N, P, S>
where
    T: Real,
    P: Motion<T, N>,
    S: SensorModel<T, N>,
{
    type Out = Sample<Fused<T, N>>;

    fn ride(&mut self, input: Sample<S::Value>) -> Option<Self::Out> {
        let output = self.update(&input);
        self.dropped.unless(output)
    }
}

/// What a [`Kalman`] remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct KalmanState<E, S> {
    estimate: E,
    shared: S,
    at: Option<u64>,
    late: Late,
}

#[cfg(feature = "black-box")]
impl<T, const N: usize, P, S> crate::black_box::Memory for Kalman<T, N, P, S>
where
    T: Real + serde::Serialize + serde::de::DeserializeOwned,
    S: SensorModel<T, N>,
    S::Shared: serde::Serialize + serde::de::DeserializeOwned,
{
    /// The estimate, the errors it shares with the sensors, its time in ticks, and how many late
    /// readings came since then.
    type State = KalmanState<Estimate<T, N>, S::Shared>;

    fn state(&self) -> Self::State {
        KalmanState {
            estimate: self.estimate,
            shared: self.shared,
            at: self.at.map(|at| at.as_ticks()),
            late: self.late,
        }
    }

    fn restore(&mut self, state: Self::State) {
        self.estimate = state.estimate;
        self.shared = state.shared;
        self.at = state.at.map(Instant::from_ticks);
        self.late = state.late;
    }
}

/// Describes the types to a viewer. The matrices are written out column by column.
#[cfg(feature = "stream")]
pub(crate) use schema::Numbers;

#[cfg(feature = "stream")]
mod schema {
    use postcard_schema::{
        Schema,
        schema::{DataModelType, NamedType, NamedValue},
    };

    use super::{Estimate, Fused, Verdict};

    /// Only stands in for a column.
    pub(crate) struct Numbers<T, const N: usize>(core::marker::PhantomData<[T; N]>);

    impl<T: Schema, const N: usize> Schema for Numbers<T, N> {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Vector",
            ty: &DataModelType::Tuple(&[T::SCHEMA; N]),
        };
    }

    impl<T: Schema, const N: usize> Schema for Estimate<T, N> {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Estimate",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "mean",
                    ty: Numbers::<T, N>::SCHEMA,
                },
                &NamedValue {
                    name: "covariance",
                    ty: &NamedType {
                        name: "Matrix",
                        ty: &DataModelType::Tuple(&[Numbers::<T, N>::SCHEMA; N]),
                    },
                },
            ]),
        };
    }

    impl<T: Schema> Schema for Verdict<T> {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Verdict",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "sensor",
                    // `postcard` writes `usize` like this.
                    ty: u64::SCHEMA,
                },
                &NamedValue {
                    name: "accepted",
                    ty: bool::SCHEMA,
                },
                &NamedValue {
                    name: "surprise",
                    ty: T::SCHEMA,
                },
                &NamedValue {
                    name: "lean",
                    ty: T::SCHEMA,
                },
                &NamedValue {
                    name: "values",
                    ty: u64::SCHEMA,
                },
            ]),
        };
    }

    impl<T: Schema, const N: usize> Schema for Fused<T, N> {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Fused",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "estimate",
                    ty: Estimate::<T, N>::SCHEMA,
                },
                &NamedValue {
                    name: "verdict",
                    ty: Verdict::<T>::SCHEMA,
                },
            ]),
        };
    }
}
