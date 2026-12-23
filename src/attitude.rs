//! Which way is up: 3D orientation from a gyroscope and an accelerometer.
//!
//! [`AttitudeFilter`] is a Kalman filter for orientation. The gyroscope says how the board
//! turns, and that is precise for seconds but drifts over minutes. The accelerometer feels
//! gravity, which never drifts, but every shake disturbs it. The filter takes the best of both,
//! and finds out how far off the gyroscope is on the way.
//!
//! ```
//! use embassy_time::Instant;
//! use surf::{Ride, Sample, attitude::{AttitudeFilter, Noise}, imu::Imu};
//!
//! let mut filter = AttitudeFilter::new(Noise::default());
//!
//! // Lying on its side: gravity is felt along y and not along z.
//! let reading = Imu::from_dps_and_g([0.0_f32, 0.0, 0.0], [0.0, 1.0, 0.0]);
//! let out = filter.ride(Sample::new(Instant::from_millis(0), reading)).unwrap();
//! assert!((out.value.roll().to_degrees() - 90.0).abs() < 0.01);
//! ```
//!
//! # What it cannot know
//!
//! - **North.** Gravity says nothing about it. [`Attitude::yaw`] starts at 0 and drifts, and
//!   [`Attitude::yaw_sigma`] says how far. Only a compass or a camera could help.
//! - **The gyroscope's error around the vertical axis,** for the same reason. It shows once the
//!   board lies still in another position. [`Attitude::covariance`] tells which axis is still
//!   unknown.
//! - **Tilt while it speeds up steadily.** In a car that accelerates with 1 m/s², "up" is felt 6°
//!   off. The filter bridges that with the gyroscope: it is off by 0.2° after 2 seconds, by 2.4°
//!   after 10, and by all of it in the end. If the push is there from the first reading, nothing
//!   gives it away. The same goes for a long curve.
//!
//! # How exact it is
//!
//! In simulations of a hand that swings the board by about 15° around each axis, with a cheap
//! gyroscope that nobody calibrated:
//!
//! | Distance to the joint | Typical error of the tilt | In 95 % of all cases |
//! |---|---|---|
//! | 0 | 0.1° | 0.2° |
//! | 10 cm | 0.2° | 0.3° |
//! | 20 cm | 0.3° to 0.5° | 0.5° to 1.1° |
//! | 35 cm | 0.4° | 0.8° |
//!
//! That is if it **lies still for a second first**, because the filter learns the gyroscope's
//! offset only then. If it moves from the start, errors of 2° to 4° are normal until it lies still
//! for the first time. [`Attitude::tilt_sigma`] says so.
//!
//! # What it needs
//!
//! - Both sensors read at the same moment, 50 times per second or more. The turning rate between
//!   two readings is taken to change evenly.
//! - A gyroscope that does not hit its limit. The filter cannot tell, and will be off by what
//!   was cut away.
//! - A sensor whose axes are right. An accelerometer that is off by 0.1 m/s² tilts everything by
//!   0.6°, and the filter cannot see that. Correct such errors before, see
//!   [calibration](crate::imu#calibration).
//!
//! # How it works
//!
//! The math comes from [`skeg::attitude`], which has no clock. This module turns timestamps into elapsed
//! time, and drops and counts what is late.
//!
//! An orientation is not a plain vector, so [`Kalman`](crate::kalman::Kalman) cannot
//! estimate it. This filter keeps it as a quaternion, and estimates the small error around that:
//! three angles and the gyroscope's three offsets. After each reading the error is moved into the
//! quaternion. (This is known as a multiplicative extended Kalman filter.) It has no position in
//! which it stops working, such as straight up.
//!
//! The difficult part is that whatever turns is also pushed. Three rules deal with that:
//!
//! - The faster it turns, the less the accelerometer counts, see [`Noise::arm`].
//! - The gyroscope's offset is only learned while the device is still. Otherwise the filter would
//!   explain a swing with an offset, and that error feeds itself.
//! - Readings within 0.1 s are pushed in the same way, so they do not count as independent. That is
//!   why the claimed uncertainty is honest, and why it does not depend on the sample rate.

use embassy_time::{Duration, Instant};
use nalgebra::Vector3;
use num_traits::float::FloatCore;
pub use skeg::attitude::{Attitude, Brief, Noise};

use crate::{
    Either, Ride, Sample,
    counter::{Counter, Dropped},
    imu::{Calibration, Imu},
    kalman::Real,
    sample::{Late, elapsed, seconds},
};

/// A Kalman filter for orientation, as logic for a rider. See the [module docs](self).
///
/// Emits an [`Attitude`] for every reading, starting with the first one that makes sense. The
/// first one also decides where up is, so it settles faster if the device is held still then.
///
/// Nothing comes out for a reading without a valid turning rate, such as NaN, or for one that is
/// older than the last. After 8 of those in a row, it takes the last timestamp for wrong and starts
/// over, as after a gap. If the gyroscope fails for good, the output stops, so watch it with a
/// [`Timeout`](crate::time::Timeout) or `trip_if_idle`.
///
/// An [`Attitude`] is large. Most riders only need a [`Brief`]: with `f32`, a [`Sample`] of it has 56
/// bytes instead of 216 on a 32-bit chip. Shorten it in the filter's own rider, so that the large one
/// never gets into a wave:
///
/// ```
/// use surf::{Sample, attitude::{Attitude, AttitudeFilter, Noise}, prelude::*};
///
/// let filter = AttitudeFilter::<f32>::new(Noise::default())
///     .then(map(|attitude: Attitude<f32>| attitude.brief()));
/// ```
#[derive(Clone, Copy, Debug)]
pub struct AttitudeFilter<T> {
    filter: skeg::attitude::AttitudeFilter<T>,
    /// When the last reading that was used was taken.
    at: Option<Instant>,
    late: Late,
    dropped: Dropped,
}

impl<T: Real> AttitudeFilter<T> {
    /// A filter that knows nothing yet, for a gyroscope that may be off by about 5 °/s.
    pub fn new(noise: Noise<T>) -> Self {
        Self {
            filter: skeg::attitude::AttitudeFilter::new(noise),
            at: None,
            late: Late::default(),
            dropped: Dropped::NOWHERE,
        }
    }

    /// Says what the gyroscope reads when it does not turn, give or take `sigma`, in rad/s.
    ///
    /// With a good value, the filter is precise from the start, and the yaw drifts less. Do not claim
    /// too much: an offset that is more than about 3 `sigma` away looks like a slow turn, and is
    /// never learned.
    #[must_use]
    pub const fn with_bias(mut self, bias: Vector3<T>, sigma: T) -> Self {
        self.filter = self.filter.with_bias(bias, sigma);
        self
    }

    /// Finds up anew if no reading comes for longer than `gap`. It is 200 ms unless you change
    /// it.
    ///
    /// Nobody knows how the board turned in that time. The yaw is kept as a guess, and
    /// [`Attitude::yaw_sigma`] jumps to over 100°. What is known about the bias stays.
    #[must_use]
    pub fn with_longest_gap(mut self, gap: Duration) -> Self {
        let gap = seconds(gap).unwrap_or_else(<T as FloatCore>::max_value);
        self.filter = self.filter.with_longest_gap(gap);
        self
    }

    /// Counts readings that are dropped, because they are late, contain NaN or
    /// come before gravity could be felt.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.dropped = Dropped(Some(counter));
        self
    }

    /// Uses a reading, or drops it.
    fn update(&mut self, input: Sample<Imu<T>>) -> Option<Sample<Attitude<T>>> {
        let Sample { at, timing, value } = input;
        // These do not count as late.
        if !value.gyro.iter().all(|rate| FloatCore::is_finite(*rate)) {
            return None;
        }
        let last = self.at.unwrap_or(at);
        if self.late.drops(at, last) {
            return None;
        }
        let attitude = match at.checked_duration_since(last) {
            Some(since) => self.filter.step(&value, elapsed(since, timing)?),
            // If the clock went back, nobody knows how long the gap was.
            None => self.filter.step_after_gap(&value),
        }?;
        self.at = Some(at);
        Some(input.map(|_| attitude))
    }
}

impl<T: Real> Ride<Sample<Imu<T>>> for AttitudeFilter<T> {
    type Out = Sample<Attitude<T>>;

    fn ride(&mut self, input: Sample<Imu<T>>) -> Option<Self::Out> {
        let output = self.update(input);
        self.dropped.unless(output)
    }
}

/// For an input that is merged with the calibrations that [`Compensate`](crate::imu::Compensate)
/// gets. A new one changes what the gyroscope reads when it is still, so what the filter has learned
/// about that is wrong from then on. It starts over with the next reading, and the yaw with 0.
impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Calibration<T>>>> for AttitudeFilter<T> {
    type Out = Sample<Attitude<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Calibration<T>>>) -> Option<Self::Out> {
        match input {
            Either::First(reading) => self.ride(reading),
            Either::Second(_) => {
                self.filter.reset();
                self.at = None;
                self.late = Late::default();
                None
            }
        }
    }
}

/// What [`AttitudeFilter`] remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(bound(
    serialize = "T: nalgebra::Scalar + serde::Serialize",
    deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
))]
pub struct AttitudeState<T>(Option<recorded::Known<T>>, Late);

#[cfg(feature = "black-box")]
impl<T> crate::black_box::Memory for AttitudeFilter<T>
where
    T: Real + serde::Serialize + serde::de::DeserializeOwned,
{
    type State = AttitudeState<T>;

    fn state(&self) -> Self::State {
        let known = self.at.zip(self.filter.state());
        AttitudeState(
            known.map(|(at, known)| recorded::Known::new(*known, at)),
            self.late,
        )
    }

    fn restore(&mut self, state: Self::State) {
        self.at = state.0.map(|known| known.at());
        self.filter.restore(state.0.map(recorded::Known::known));
        self.late = state.1;
    }
}

/// The format of recordings. It has timestamps where the filter counts elapsed time.
#[cfg(feature = "black-box")]
mod recorded {
    use embassy_time::Instant;
    use nalgebra::{Matrix6, UnitQuaternion, Vector3};

    use crate::{imu::recorded::Window, kalman::Real};

    #[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
    #[serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))]
    pub(super) struct Known<T> {
        #[serde(with = "crate::black_box::instant")]
        at: Instant,
        orientation: UnitQuaternion<T>,
        bias: Vector3<T>,
        covariance: Matrix6<T>,
        gyro: Vector3<T>,
        spin: Vector3<T>,
        window: Window<T>,
    }

    impl<T: Real> Known<T> {
        pub(super) const fn new(known: skeg::attitude::AttitudeState<T>, at: Instant) -> Self {
            Self {
                at,
                orientation: known.orientation,
                bias: known.bias,
                covariance: known.covariance,
                gyro: known.gyro,
                spin: known.spin,
                window: Window::new(known.rest, at),
            }
        }

        pub(super) const fn at(&self) -> Instant {
            self.at
        }

        pub(super) const fn known(self) -> skeg::attitude::AttitudeState<T> {
            skeg::attitude::AttitudeState {
                orientation: self.orientation,
                bias: self.bias,
                covariance: self.covariance,
                gyro: self.gyro,
                spin: self.spin,
                rest: self.window.rest(),
            }
        }
    }
}
