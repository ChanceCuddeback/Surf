//! Notice a sensor that is going bad before it fails.
//!
//! A [`Kalman`](crate::kalman::Kalman) filter predicts every reading. From a healthy sensor
//! the differences are random, centered on zero and as large as its noise figure says.
//! [`Health`] watches those differences for each sensor and reports when they stop looking
//! like that.
//!
//! ```
//! # use surf::{Ride, Sample, kalman::{Estimate, Fused, Verdict}};
//! # use surf::nalgebra::{Matrix1, Vector1};
//! use surf::health::{Health, Condition};
//!
//! // Judge two sensors on every 50 readings of each.
//! let mut health = Health::<f32, 2>::new(50, 4.0);
//! # let estimate = Estimate::new(Vector1::new(0.0), Matrix1::new(1.0));
//! # let mut last = None;
//! # for i in 0..50 {
//! #     let lean = if i % 2 == 0 { 2.0 } else { 0.1 };
//! #     let verdict = Verdict { sensor: 1, accepted: true, surprise: lean * lean, lean, values: 1 };
//! #     let fused = Fused { estimate, verdict };
//! #     last = health.ride(Sample::new(embassy_time::Instant::from_millis(i), fused));
//! # }
//! // ... feed it the filter's output. Sensor 1 reads about one noise level too high.
//! let report = last.unwrap().value;
//! assert_eq!((report.sensor, report.status), (1, Condition::High));
//! ```
//!
//! # Reading the reports
//!
//! - **It cannot tell who is right.** If two sensors measure the same thing and drift
//!   apart, both can be reported, one high and one low. With three, the odd one out
//!   usually stands out.
//! - **It judges your model too.** If all sensors are reported at once, suspect the motion
//!   model or the noise figures first.
//! - **Tune the filter first.** Every sensor should be [`Condition::Healthy`] on a recording
//!   that you trust.
//! - **It needs readings.** A sensor that sends nothing at all is not judged. Use a
//!   [`Timeout`](crate::time::Timeout) for that.

pub use skeg::health::{Condition, Health, Report, Tally};

use crate::{
    Ride, Sample,
    kalman::{Fused, Real},
};

impl<T: Real, const N: usize, const S: usize> Ride<Sample<Fused<T, N>>> for Health<T, S> {
    type Out = Sample<Report>;

    /// Ignores sensors numbered `S` or higher.
    fn ride(&mut self, input: Sample<Fused<T, N>>) -> Option<Sample<Report>> {
        let report = self.judge(&input.value.verdict)?;
        Some(input.map(|_| report))
    }
}

/// What [`Health`] remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HealthState<T, const S: usize>(heapless::Vec<Tally<T>, S>);

#[cfg(feature = "black-box")]
impl<T, const S: usize> crate::black_box::Memory for Health<T, S>
where
    T: Copy + serde::Serialize + serde::de::DeserializeOwned,
{
    type State = HealthState<T, S>;

    fn state(&self) -> Self::State {
        HealthState(self.tallies().iter().copied().collect())
    }

    fn restore(&mut self, state: Self::State) {
        Self::restore(self, state.0);
    }
}
