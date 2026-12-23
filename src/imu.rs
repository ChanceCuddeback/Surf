//! Readings of a motion sensor (IMU): how fast something turns, and what pushes on it.
//!
//! # Calibration
//!
//! No sensor is perfect. A still gyroscope does not read 0, and an accelerometer has offsets,
//! scales that are off by a few percent, and axes that are not quite at right angles. That turns
//! into a tilt that is wrong by degrees, and nothing later on can notice it.
//!
//! [`Calibrator`] finds a [`Calibration`] while you hold the device in different positions, and
//! [`Compensate`] applies it:
//!
//! ```text
//! sensor -> RAW -> Compensate -> COMPENSATED -> AttitudeFilter -> ATTITUDE
//!            |         ^
//!            |         +---- CALIBRATION
//!            v                    ^
//!   START -> Calibrator ----------+
//! ```
//!
//! Both waves carry an [`Imu`], so whatever listens to one can listen to the other.
//!
//! The only thing it relies on is that gravity is equally strong in all positions. That is why
//! the positions do not have to be exact. It also means that it cannot find everything:
//!
//! - **How the sensor is turned in its case.** For that you need something that is known to be level.
//! - **The gyroscope's scale.** It has to turn by a known angle for that.
//! - **Changes with temperature.** Let the device warm up first, and calibrate again if it is much
//!   colder or warmer.
//!
//! The math comes from [`skeg::imu`], which has no clock.

use embassy_time::{Duration, Instant};
use num_traits::float::FloatCore;
pub use skeg::imu::{Calibrated, Calibration, Failure, GRAVITY, Imu, Poses, Progress, Side};

use crate::{
    Either, Ride, Sample, TimeError,
    kalman::Real,
    sample::{elapsed, seconds},
};

/// Applies a [`Calibration`] to every reading, as logic for a rider.
///
/// The input is a [`Merge`](crate::Merge) of the readings and of new calibrations. For one that
/// never changes, `map(|raw| calibration.apply(&raw))` is enough.
///
/// ```
/// use embassy_time::Instant;
/// use surf::{Either, Ride, Sample, imu::{Calibration, Compensate, Imu}, nalgebra::Vector3};
///
/// let at = Instant::from_millis(0);
/// let raw = Imu { gyro: Vector3::new(0.1_f32, 0.0, 0.0), accel: Vector3::new(0.0, 0.0, 9.8) };
/// let mut logic = Compensate::new(Calibration::none());
/// assert_eq!(logic.ride(Either::First(Sample::new(at, raw))).unwrap().value, raw);
///
/// let new = Calibration { gyro_offset: raw.gyro, ..Calibration::none() };
/// logic.ride(Either::Second(Sample::new(at, new)));
/// let better = logic.ride(Either::First(Sample::new(at, raw))).unwrap().value;
/// assert_eq!(better.gyro, Vector3::zeros());
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Compensate<T> {
    calibration: Calibration<T>,
}

impl<T: Real> Compensate<T> {
    /// Uses `calibration` until another one arrives.
    pub const fn new(calibration: Calibration<T>) -> Self {
        Self { calibration }
    }
}

impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Calibration<T>>>> for Compensate<T> {
    type Out = Sample<Imu<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Calibration<T>>>) -> Option<Self::Out> {
        match input {
            Either::First(raw) => Some(raw.map(|raw| self.calibration.apply(&raw))),
            Either::Second(new) => {
                self.calibration = new.value;
                None
            }
        }
    }
}

/// Tells a [`Calibrator`] to begin, or to begin again.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct Start;

/// Finds a [`Calibration`] while you hold the device in different positions, as logic for a rider.
///
/// Its input is a [`Merge`](crate::Merge) of the **raw** readings and of something that sends
/// [`Start`], such as a button. Then it guides you with [`Progress`]:
///
/// 1. Put the device down, or hold it against something that does not move. After a second, the
///    position is taken.
/// 2. Go on with another side up, until each of the six was up once. The order does not matter, and
///    neither does the exact angle, as long as it is within 30 degrees.
///
/// Positions in between are used as well if they differ from all others by 25 degrees or more. The
/// six sides give the offsets and scales. The angles between the axes only show in positions in
/// between, so ask for 12 or more [`with_poses`](Self::with_poses) if these matter to you.
///
/// What to expect from a cheap sensor that tilts by up to 9 degrees without a calibration, in
/// simulations with a hand that is not perfectly calm:
///
/// | Positions | Tilt that is left, in 95 % of all cases |
/// |---|---|
/// | 6 | below 1.4 degrees |
/// | 12 | below 1.2 degrees |
/// | 18 | below 1 degree |
///
/// The simulated sensor is off by about 0.5 m/s² and 1.5 %, and each axis is tilted by about 0.3
/// degrees in a direction of its own. The axes together are then turned a little as well, and that
/// part always remains, because gravity cannot tell it from a device that is turned.
///
/// It refuses to give a result that does not fit what it measured, see [`Failure`]. With only six
/// positions it cannot notice everything: a push in one of them looks like a sensor that is off in
/// another way. While no calibration is going on, it ignores all readings.
#[derive(Clone, Debug)]
pub struct Calibrator<T> {
    calibrator: skeg::imu::Calibrator<T>,
    /// When the last reading was taken, or when the calibration started.
    last: Instant,
}

impl<T: Real> Default for Calibrator<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Real> Calibrator<T> {
    /// Takes the six sides, each held for one second, and gives up after a minute without a new
    /// one.
    #[must_use]
    pub fn new() -> Self {
        Self {
            calibrator: skeg::imu::Calibrator::new(),
            last: Instant::from_ticks(0),
        }
    }

    /// How long the device must be still. A longer time averages more noise away.
    #[must_use]
    pub fn with_hold(mut self, hold: Duration) -> Self {
        self.calibrator = self.calibrator.with_hold(limit(hold));
        self
    }

    /// How long to wait for the next position before it gives up.
    #[must_use]
    pub fn with_patience(mut self, patience: Duration) -> Self {
        self.calibrator = self.calibrator.with_patience(limit(patience));
        self
    }

    /// Takes at least this many positions, instead of just the six sides.
    ///
    /// # Panics
    ///
    /// If it is not from 6 to 24.
    #[must_use]
    pub fn with_poses(mut self, poses: usize) -> Self {
        self.calibrator = self.calibrator.with_poses(poses);
        self
    }

    /// How far the accelerometer's average in one position may be off, in m/s². It is 0.03 unless
    /// you change it, which allows for a hand that is not perfectly calm.
    #[must_use]
    pub fn with_noise(mut self, sigma: T) -> Self {
        self.calibrator = self.calibrator.with_noise(sigma);
        self
    }

    fn reading(&mut self, new: &Sample<Imu<T>>) -> Option<Progress<T>> {
        // A reading that is late takes no time.
        let since = new.at.saturating_duration_since(self.last);
        self.last = self.last.max(new.at);
        self.calibrator
            .step(&new.value, elapsed(since, TimeError::NONE)?)
    }
}

/// In seconds, or as long as it gets.
fn limit<T: Real>(time: Duration) -> T {
    seconds(time).unwrap_or_else(<T as FloatCore>::max_value)
}

impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Start>>> for Calibrator<T> {
    type Out = Sample<Progress<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Start>>) -> Option<Self::Out> {
        match input {
            Either::First(new) => {
                let progress = self.reading(&new)?;
                Some(new.map(|_| progress))
            }
            Either::Second(start) => {
                self.last = start.at;
                Some(start.map(|_| self.calibrator.start()))
            }
        }
    }
}

#[cfg(feature = "black-box")]
impl<T> crate::black_box::Memory for Compensate<T>
where
    T: Real + serde::Serialize + serde::de::DeserializeOwned,
{
    type State = Calibration<T>;

    fn state(&self) -> Self::State {
        self.calibration
    }

    fn restore(&mut self, state: Self::State) {
        self.calibration = state;
    }
}

/// What a [`Calibrator`] remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(bound(
    serialize = "T: nalgebra::Scalar + serde::Serialize",
    deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
))]
pub struct CalibratorState<T>(Option<recorded::Run<T>>);

#[cfg(feature = "black-box")]
impl<T> crate::black_box::Memory for Calibrator<T>
where
    T: Real + serde::Serialize + serde::de::DeserializeOwned,
{
    type State = CalibratorState<T>;

    fn state(&self) -> Self::State {
        let run = self.calibrator.state();
        CalibratorState(run.map(|run| recorded::Run::new(run.clone(), self.last)))
    }

    fn restore(&mut self, state: Self::State) {
        let run = state.0.map(recorded::Run::run);
        if let Some((_, last)) = &run {
            self.last = *last;
        }
        self.calibrator.restore(run.map(|(run, _)| run));
    }
}

/// The format of recordings. It has timestamps where the calibrator counts elapsed time.
#[cfg(feature = "black-box")]
pub(crate) mod recorded {
    use embassy_time::{Duration, Instant};
    use skeg::imu::{CalibratorState, Imu, Rest};

    use crate::kalman::Real;

    /// Readings since the device last moved.
    #[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
    #[serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))]
    pub(crate) struct Window<T> {
        #[serde(with = "crate::black_box::instant")]
        since: Instant,
        #[serde(with = "crate::black_box::instant")]
        until: Instant,
        readings: u32,
        mean: Imu<T>,
    }

    impl<T: Real> Window<T> {
        /// `at` is when the last of the readings was taken.
        pub(crate) const fn new(rest: Rest<T>, at: Instant) -> Self {
            Self {
                since: at.saturating_sub(Duration::from_micros(rest.micros)),
                until: at,
                readings: rest.readings,
                mean: rest.mean,
            }
        }

        pub(crate) const fn rest(self) -> Rest<T> {
            Rest {
                micros: self.until.saturating_duration_since(self.since).as_micros(),
                readings: self.readings,
                mean: self.mean,
            }
        }
    }

    /// A calibration that is going on.
    #[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
    #[serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))]
    pub(super) struct Run<T> {
        /// When it started, or got its last position.
        #[serde(with = "crate::black_box::instant")]
        since: Instant,
        window: Option<Window<T>>,
        poses: heapless::Vec<Imu<T>, 24>,
        sides: [bool; 6],
    }

    impl<T: Real> Run<T> {
        /// `last` is when the last reading was taken.
        pub(super) fn new(run: CalibratorState<T>, last: Instant) -> Self {
            Self {
                since: last.saturating_sub(Duration::from_micros(run.waited)),
                window: run.rest.map(|rest| Window::new(rest, last)),
                poses: run.poses,
                sides: run.sides,
            }
        }

        /// The calibration, and when its last reading was taken.
        pub(super) fn run(self) -> (CalibratorState<T>, Instant) {
            // Without a window, it only matters how long ago `since` is, and that is the same if no
            // time has passed since then.
            let last = self.window.map_or(self.since, |window| window.until);
            let run = CalibratorState {
                waited: last.saturating_duration_since(self.since).as_micros(),
                rest: self.window.map(Window::rest),
                poses: self.poses,
                sides: self.sides,
            };
            (run, last)
        }
    }
}
