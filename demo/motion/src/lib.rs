//! Finds out how a device is held, from its motion sensor (IMU): raw readings go in, and out comes which way is up.
//!
//! The math is that of [Trimline](https://github.com/ChanceCuddeback/Trimline), in [`attitude`] and [`imu`]. In here is
//! how to connect it in Surf, with a calibration that can change while it runs.
//!
//! ```text
//! sensor -> RAW -> Compensate -> COMPENSATED -> Leveler -> ATTITUDE
//!            |         ^                          ^
//!            |         +------ CALIBRATION -------+
//!            v                     ^
//!   START -> Calibrate ------------+
//! ```
//!
//! Both waves carry an [`Imu`], so whatever listens to one can listen to the other.
//!
//! Each of these takes two kinds of input, so put a [`Merge`](surf::Merge) in front of them. Without a calibration
//! that can change, none of them is needed: `Timed::new(AttitudeFilter::new(…))` is enough.
#![no_std]

pub use trimline::{attitude, imu};

use postcard_schema::Schema;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use skeg::{Controller, real::Real};
use surf::{
    Either, Ride, Sample,
    black_box::Memory,
    control::{Timed, TimedState},
};

use trimline::{
    attitude::{Attitude, AttitudeFilter, AttitudeState},
    imu::{Calibration, Calibrator, Imu, Progress},
};

/// Applies a [`Calibration`] to every reading, as logic for a rider.
///
/// For one that never changes, `map(|raw| calibration.apply(&raw))` is enough.
///
/// ```
/// use embassy_time::Instant;
/// use motion::{Compensate, imu::{Calibration, Imu}};
/// use surf::{Either, Ride, Sample, nalgebra::Vector3};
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

impl<T: Real + Serialize + DeserializeOwned> Memory for Compensate<T> {
    type State = Calibration<T>;

    fn state(&self) -> Self::State {
        self.calibration
    }

    fn restore(&mut self, state: Self::State) {
        self.calibration = state;
    }
}

/// An [`AttitudeFilter`] that starts over whenever there is a new [`Calibration`], as logic for a rider.
///
/// What it has learned about the gyroscope is wrong then. The calibration itself has to be applied before, by
/// [`Compensate`].
///
/// ```
/// use motion::{Leveler, attitude::{Attitude, AttitudeFilter, Noise}};
/// use surf::{Counter, RideExt, control::Timed, ops::map};
///
/// static DROPPED: Counter = Counter::new();
///
/// // An `Attitude` is large. Most riders only need a `Brief`, so shorten it before it gets into a wave.
/// let level = Leveler::new(Timed::new(AttitudeFilter::<f32>::new(Noise::default())).count_dropped(&DROPPED))
///     .then(map(|attitude: Attitude<f32>| attitude.brief()));
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Leveler<T> {
    filter: Timed<AttitudeFilter<T>>,
}

impl<T: Real> Leveler<T> {
    /// Runs this filter.
    pub const fn new(filter: Timed<AttitudeFilter<T>>) -> Self {
        Self { filter }
    }
}

impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Calibration<T>>>> for Leveler<T> {
    type Out = Sample<Attitude<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Calibration<T>>>) -> Option<Self::Out> {
        match input {
            Either::First(reading) => self.filter.ride(reading),
            Either::Second(_) => {
                self.filter.controller_mut().reset();
                None
            }
        }
    }
}

impl<T: Real + Serialize + DeserializeOwned> Memory for Leveler<T> {
    type State = TimedState<Option<AttitudeState<T>>>;

    fn state(&self) -> Self::State {
        self.filter.state()
    }

    fn restore(&mut self, state: Self::State) {
        self.filter.restore(state);
    }
}

/// Tells a [`Calibrate`] to begin, or to begin again.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub struct Start;

/// A [`Calibrator`] that begins when it is told to, as logic for a rider.
///
/// Its input is the **raw** readings, and something that sends [`Start`], such as a button.
#[derive(Clone, Debug)]
pub struct Calibrate<T> {
    calibrator: Timed<Calibrator<T>>,
}

impl<T: Real> Calibrate<T> {
    /// Runs this calibrator.
    pub const fn new(calibrator: Calibrator<T>) -> Self {
        Self {
            calibrator: Timed::new(calibrator),
        }
    }
}

impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Start>>> for Calibrate<T> {
    type Out = Sample<Progress<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Start>>) -> Option<Self::Out> {
        match input {
            Either::First(new) => self.calibrator.ride(new)?.transpose(),
            Either::Second(start) => {
                self.calibrator.start_at(start.at);
                Some(start.map(|_| self.calibrator.controller_mut().start()))
            }
        }
    }
}

impl<T: Real + Serialize + DeserializeOwned> Memory for Calibrate<T> {
    type State = TimedState<<Calibrator<T> as Controller>::State>;

    fn state(&self) -> Self::State {
        self.calibrator.state()
    }

    fn restore(&mut self, state: Self::State) {
        self.calibrator.restore(state);
    }
}
