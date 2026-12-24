//! Controllers and filters as logic for a rider: from a measurement to a command or an estimate.
//!
//! There are none in here. [Skeg](https://github.com/ChanceCuddeback/Skeg/tree/main/crates/skeg) has them: PID,
//! LQR, Kalman filters, planners and more. What they have in common is [`Controller`]. They have no clock, so
//! [`Timed`] tells them how much time has passed between two samples.
//!
//! Add `skeg` to your `Cargo.toml`, in the same version that Surf uses. If the versions differ, the compiler says
//! that `Controller` is not implemented.
//!
//! ```
//! use embassy_time::Instant;
//! use skeg::pid::{Gains, Pid, Tracking};
//! use surf::{Ride, RideExt, Sample, control::Timed, ops::map};
//!
//! // Keeps something at 60 °C with 0 to 100 % power.
//! let gains = Gains { proportional: 8.0_f32, integral: 0.5, derivative: 0.0 };
//! let mut heater = map(|measured: f32| Tracking { target: 60.0, measured })
//!     .then(Timed::new(Pid::new(gains, 0.0, 100.0)));
//!
//! let power = |sample: Option<Sample<f32>>| sample.map(|power| power.value);
//! assert_eq!(power(heater.ride(Sample::new(Instant::from_secs(1), 57.5))), Some(20.0));
//! // Still too cold a second later, so it adds 0.5 % for each degree.
//! assert_eq!(power(heater.ride(Sample::new(Instant::from_secs(2), 57.5))), Some(21.25));
//! ```
//!
//! # Filters
//!
//! A Kalman filter works the same way. To watch its sensors, put a monitor behind it:
//!
//! ```
//! use embassy_time::Instant;
//! use skeg::{
//!     health::Health, kalman::{Estimate, Fused, Kalman, LinearMotion, ScalarSensor},
//!     nalgebra::{Matrix1, RowVector1, Vector1},
//! };
//! use surf::{Ride, RideExt, Sample, control::Timed, ops::map, ride_fn};
//!
//! let filter = Kalman::new(
//!     LinearMotion::random_walk(0.05_f32), // how fast the room can get warmer
//!     ScalarSensor::new(RowVector1::new(1.0), 0.2), // the noise of the thermometer
//!     Estimate::new(Vector1::new(20.0), Matrix1::new(1.0)),
//! );
//! let mut filter = Timed::new(filter);
//! let mut health = map(|fused: Fused<f32, 1>| fused.verdict)
//!     .then(Timed::new(Health::<f32, 1>::new(50, 4.0)))
//!     .then(ride_fn(Sample::transpose)); // most of the time, there is nothing to report
//!
//! let fused = filter.ride(Sample::new(Instant::from_secs(1), 21.0)).expect("the first one is on time");
//! assert!(fused.value.verdict.accepted);
//! assert_eq!(health.ride(fused), None);
//! // Look ahead, for instance to make up for a delay.
//! let later = filter.elapsed(Instant::from_secs(3)).expect("it is after the last reading");
//! assert_eq!(filter.controller().predict(later.since_last).mean, fused.value.estimate.mean);
//! ```
//!
//! # Safety
//!
//! - **Guard the rider that holds the actuator,** and let it trip if commands stop coming, with
//!   [`trip_if_idle`](crate::halt::Guarded::trip_if_idle). A controller gives no command for a reading that
//!   makes no sense. It does not repeat the last one, because that would hide a dead sensor.
//! - **Commands get old.** Put them into a [`Latest`](crate::wave::Latest) wave, or one that drops the
//!   oldest, so that the actuator never works off a queue.
//! - **Do not put a filter with a delay in front** without taking it into account in the design.

use embassy_time::Instant;
use num_traits::float::FloatCore;
pub use skeg::{Anytime, Constant, Controller, Elapsed, Policy};

use crate::{
    Ride, Sample, TimeError,
    counter::{Counter, Dropped},
    sample::{Late, elapsed},
};

/// Runs a [`Controller`] with the time between samples. See the [module docs](self).
///
/// Samples must come in time order. One that is older than the last is dropped. After 8 of them in a
/// row, it takes the last timestamp for wrong and goes on from the new time.
///
/// The command has the timestamp of the measurement that it is based on, so everyone can see how old
/// that is. It also keeps the timing error of the measurement, unless the controller already
/// [allows for that](Controller::COUNTS_TIMING).
#[derive(Clone, Copy, Debug)]
pub struct Timed<C> {
    controller: C,
    /// When the last sample was taken. `None` until the first one.
    at: Option<Instant>,
    late: Late,
    dropped: Dropped,
}

impl<C> Timed<C> {
    /// For the first sample, no time has passed.
    pub const fn new(controller: C) -> Self {
        Self {
            controller,
            at: None,
            late: Late::NONE,
            dropped: Dropped::NOWHERE,
        }
    }

    /// Counts samples without a command, because they are late or make no sense.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.dropped = Dropped(Some(counter));
        self
    }

    /// The controller, to look at it.
    pub const fn controller(&self) -> &C {
        &self.controller
    }

    /// The time counts from `at` on, as if a sample had come then.
    ///
    /// For logic of your own around this one that tells the controller to begin something new.
    pub const fn start_at(&mut self, at: Instant) {
        self.at = Some(at);
        self.late = Late::NONE;
    }

    /// The controller, for logic of your own around this one that changes a target or a gain.
    ///
    /// A recording only knows what the controller [remembers](Controller::State), and not its settings.
    pub const fn controller_mut(&mut self) -> &mut C {
        &mut self.controller
    }
}

impl<C> Timed<C>
where
    C: Controller,
    C::Scalar: FloatCore,
{
    /// How much time will have passed at `at` since the last sample that was used.
    ///
    /// `None` before the first one, or if `at` is before the last one.
    pub fn elapsed(&self, at: Instant) -> Option<Elapsed<C::Scalar>> {
        elapsed(at.checked_duration_since(self.at?)?, TimeError::NONE)
    }

    /// Uses a sample, or drops it.
    fn update(&mut self, input: &Sample<C::Input>) -> Option<Sample<C::Output>> {
        let last = self.at.unwrap_or(input.at);
        if self.late.drops(input.at, last) {
            return None;
        }
        // Only earlier if the clock went back. Then it goes on as if no time had passed.
        let since = input.at.saturating_duration_since(last);
        let command = self
            .controller
            .step(&input.value, elapsed(since, input.timing)?);
        // The controller has forgotten a sample without a command, so its time does not count either.
        if command.is_some() || input.at < last {
            self.at = Some(input.at);
        }
        Some(Sample {
            at: input.at,
            timing: if C::COUNTS_TIMING {
                TimeError::NONE
            } else {
                input.timing
            },
            value: command?,
        })
    }
}

impl<C> Ride<Sample<C::Input>> for Timed<C>
where
    C: Controller,
    C::Scalar: FloatCore,
{
    type Out = Sample<C::Output>;

    fn ride(&mut self, input: Sample<C::Input>) -> Option<Self::Out> {
        let output = self.update(&input);
        self.dropped.unless(output)
    }
}

/// What a [`Timed`] controller remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct TimedState<S> {
    controller: S,
    at: Option<u64>,
    late: Late,
}

#[cfg(feature = "black-box")]
impl<C> crate::black_box::Memory for Timed<C>
where
    C: Controller,
    C::State: serde::Serialize + serde::de::DeserializeOwned,
{
    /// What the controller remembers, its time in ticks, and how many late samples came since then.
    type State = TimedState<C::State>;

    fn state(&self) -> Self::State {
        TimedState {
            controller: self.controller.state(),
            at: self.at.map(|at| at.as_ticks()),
            late: self.late,
        }
    }

    fn restore(&mut self, state: Self::State) {
        self.controller.restore(state.controller);
        self.at = state.at.map(Instant::from_ticks);
        self.late = state.late;
    }
}
