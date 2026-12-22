use embassy_time::{Duration, Instant};
use num_traits::float::FloatCore;

/// A value and the moment it was acquired.
///
/// The timestamp travels with the value, so time spent waiting in a wave never
/// distorts the data. Operators read time from here and never from the clock,
/// which is what makes them replayable on a host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sample<T> {
    /// When the value was acquired.
    pub at: Instant,
    /// The value itself.
    pub value: T,
}

impl<T> Sample<T> {
    /// Pairs a value with its acquisition time.
    pub const fn new(at: Instant, value: T) -> Self {
        Self { at, value }
    }

    /// Transforms the value and keeps the timestamp.
    pub fn map<U>(self, f: impl FnOnce(T) -> U) -> Sample<U> {
        Sample {
            at: self.at,
            value: f(self.value),
        }
    }
}

/// Converts a duration to seconds in `T`, or `None` if `T` cannot hold it.
pub(crate) fn seconds<T: FloatCore>(d: Duration) -> Option<T> {
    Some(T::from(d.as_micros())? / T::from(1_000_000u32)?)
}
