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

use nalgebra::ComplexField;
use num_traits::float::FloatCore;

use crate::{
    Ride, Sample,
    kalman::{Fused, Real, limit, real},
};

/// The state of a sensor, as far as its readings show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub enum Condition {
    /// The readings are what the noise figure and the other sensors lead to expect.
    Healthy,
    /// Reads higher than expected most of the time, as when drifting.
    High,
    /// Reads lower than expected most of the time, as when drifting.
    Low,
    /// Scatters more than its noise figure allows.
    Noisy,
    /// Scatters less than its noise makes possible, as when frozen on one value. It also
    /// means that the noise figure is too large.
    Quiet,
}

/// A sensor's new status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
pub struct Report {
    /// Which sensor, counted like [`Verdict::sensor`](crate::kalman::Verdict::sensor).
    pub sensor: usize,
    /// How it is doing now.
    pub status: Condition,
}

/// What has been seen of one sensor in the current window.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
struct Tally<T> {
    readings: usize,
    values: usize,
    surprise: T,
    lean: T,
    status: Option<Condition>,
}

/// Logic that judges `S` sensors by the output of a filter. See the [module docs](self).
///
/// It emits a report when a sensor's status changes, and a first one for each sensor.
#[derive(Clone, Copy, Debug)]
pub struct Health<T, const S: usize> {
    window: usize,
    sigmas: T,
    tolerance: T,
    tallies: [Tally<T>; S],
}

impl<T: Real, const S: usize> Health<T, S> {
    /// Judges each sensor on every `window` of its readings.
    ///
    /// A longer window detects smaller problems but takes longer. It finds an offset of
    /// about `2 * sigmas / sqrt(window)` times the noise reliably. Use 50 or more at 4
    /// `sigmas`, or a single glitch counts too much. At 50, a window with one glitch is
    /// reported about 1 time in 110, and at 100 about 1 time in 330.
    ///
    /// `sigmas` sets how unusual a window must be. A healthy sensor is reported about once
    /// in 200 windows at 3, and once in 8 000 at 4.
    ///
    /// # Panics
    ///
    /// If `window` is below 2.
    pub fn new(window: usize, sigmas: T) -> Self {
        assert!(window >= 2, "a window needs at least two readings");
        let tally = Tally {
            readings: 0,
            values: 0,
            surprise: T::zero(),
            lean: T::zero(),
            status: None,
        };
        Self {
            window,
            sigmas,
            tolerance: T::zero(),
            tallies: [tally; S],
        }
    }

    /// Puts up with a constant lean of this many times the expected scatter.
    ///
    /// No sensor is perfectly free of offset, and with a long window even a harmless one
    /// gets noticed. Set this if you know of an offset, including one that comes from
    /// timing errors. 0.3 is a reasonable start.
    #[must_use]
    pub const fn with_tolerance(mut self, tolerance: T) -> Self {
        self.tolerance = tolerance;
        self
    }

    fn judge(&self, tally: &Tally<T>) -> Condition {
        let n = real::<T>(tally.readings as f64);
        let lean = tally.lean / n;
        let allowed = self.tolerance + self.sigmas / ComplexField::sqrt(n);
        if lean > allowed {
            return Condition::High;
        }
        if lean < -allowed {
            return Condition::Low;
        }
        // The scatter around the average lean, which has one degree of freedom less.
        let scatter = tally.surprise - lean * lean * n;
        let values = tally.values - 1;
        if scatter > limit(self.sigmas, values) {
            Condition::Noisy
        } else if scatter < limit(-self.sigmas, values) {
            Condition::Quiet
        } else {
            Condition::Healthy
        }
    }
}

impl<T: Real, const N: usize, const S: usize> Ride<Sample<Fused<T, N>>> for Health<T, S> {
    type Out = Sample<Report>;

    /// Ignores sensors numbered `S` or higher.
    fn ride(&mut self, input: Sample<Fused<T, N>>) -> Option<Sample<Report>> {
        let verdict = input.value.verdict;
        let sensor = verdict.sensor;
        let tally = self.tallies.get_mut(sensor)?;

        // Limit what a single reading can do, so that one glitch rarely counts as a failure.
        let most = real::<T>(5.0);
        tally.readings += 1;
        tally.values += verdict.values;
        tally.surprise += FloatCore::min(
            verdict.surprise,
            most * most * real::<T>(verdict.values as f64),
        );
        tally.lean += FloatCore::max(FloatCore::min(verdict.lean, most), -most);
        if tally.readings < self.window {
            return None;
        }

        let done = *tally;
        let status = self.judge(&done);
        self.tallies[sensor] = Tally {
            readings: 0,
            values: 0,
            surprise: T::zero(),
            lean: T::zero(),
            status: Some(status),
        };
        (done.status != Some(status)).then_some(input.map(|_| Report { sensor, status }))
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
        HealthState(self.tallies.iter().copied().collect())
    }

    fn restore(&mut self, state: Self::State) {
        for (tally, saved) in self.tallies.iter_mut().zip(state.0) {
            *tally = saved;
        }
    }
}

#[cfg(feature = "stream")]
impl postcard_schema::Schema for Report {
    const SCHEMA: &'static postcard_schema::schema::NamedType = {
        use postcard_schema::schema::{DataModelType, NamedType, NamedValue};

        &NamedType {
            name: "Report",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "sensor",
                    // `postcard` writes `usize` like this.
                    ty: u64::SCHEMA,
                },
                &NamedValue {
                    name: "status",
                    ty: Condition::SCHEMA,
                },
            ]),
        }
    };
}
