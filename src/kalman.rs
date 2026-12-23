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
//! # Commands
//!
//! A filter for something that you drive should know the commands. See [`control`](crate::control).
//!
//! # The math
//!
//! It comes from [`skeg`], which has no clock. This module turns timestamps into elapsed time.
//!
//! The state is a plain vector. Orientation in 3D does not fit in one. There is
//! [`AttitudeFilter`](crate::attitude::AttitudeFilter) for that.

use embassy_time::Instant;
pub(crate) use skeg::{
    kalman::limit,
    real::{real, symmetric},
};
pub use skeg::{
    kalman::{
        Actuated, Correction, Estimate, Fused, LinearMotion, LinearSensor, Motion, Offset,
        Prediction, ScalarSensor, SensorModel, Shared, Step, Verdict,
    },
    real::Real,
};

use crate::{
    Ride, Sample, TimeError,
    counter::{Counter, Dropped},
    sample::{Late, elapsed},
};

/// A Kalman filter, as logic for a rider. See the [module docs](self).
///
/// Emits an updated estimate for every reading. Readings must come in time order. One
/// that is older than the last is dropped, because the state has already moved on. After 8 of
/// them in a row, it takes the last timestamp for wrong and goes on from the new time.
#[derive(Clone, Copy, Debug)]
pub struct Kalman<T, const N: usize, P, S: SensorModel<T, N>> {
    filter: skeg::kalman::Kalman<T, N, P, S>,
    /// When the estimate is valid. `None` until the first reading.
    at: Option<Instant>,
    late: Late,
    dropped: Dropped,
}

impl<T: Real, const N: usize, P: Motion<T, N>, S: SensorModel<T, N>> Kalman<T, N, P, S> {
    /// `start` is what you know at the time of the first reading.
    pub fn new(motion: P, sensors: S, start: Estimate<T, N>) -> Self {
        Self {
            filter: skeg::kalman::Kalman::new(motion, sensors, start),
            at: None,
            late: Late::default(),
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
    pub fn with_gate(mut self, sigmas: T) -> Self {
        self.filter = self.filter.with_gate(sigmas);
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
        let time = elapsed(at.checked_duration_since(self.at?)?, TimeError::NONE)?;
        Some(self.filter.predict(time.since_last))
    }

    /// Uses a reading, or drops it.
    fn update(&mut self, input: &Sample<S::Value>) -> Option<Sample<Fused<T, N>>> {
        let last = *self.at.get_or_insert(input.at);
        if self.late.drops(input.at, last) {
            return None;
        }
        // Only earlier if the clock went back. What is known stays, as if no time had passed.
        let last = last.min(input.at);
        self.at = Some(last);
        let time = elapsed(input.at.checked_duration_since(last)?, input.timing)?;
        let fused = self.filter.step(&input.value, time);
        self.at = Some(input.at);
        // The estimate already accounts for the timing error.
        Some(Sample::new(input.at, fused))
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
            estimate: *self.filter.estimate(),
            shared: *self.filter.shared(),
            at: self.at.map(|at| at.as_ticks()),
            late: self.late,
        }
    }

    fn restore(&mut self, state: Self::State) {
        self.filter.restore(state.estimate, state.shared);
        self.at = state.at.map(Instant::from_ticks);
        self.late = state.late;
    }
}

/// Stands in for a column of numbers when a type is described to a viewer.
#[cfg(feature = "stream")]
pub(crate) struct Numbers<T, const N: usize>(core::marker::PhantomData<[T; N]>);

#[cfg(feature = "stream")]
impl<T: postcard_schema::Schema, const N: usize> postcard_schema::Schema for Numbers<T, N> {
    const SCHEMA: &'static postcard_schema::schema::NamedType =
        &postcard_schema::schema::NamedType {
            name: "Vector",
            ty: &postcard_schema::schema::DataModelType::Tuple(&[T::SCHEMA; N]),
        };
}
