use embassy_time::{Duration, Instant};
use num_traits::float::FloatCore;

use crate::{Fraction, Interpolate};

/// How far a timestamp may be off, in either direction.
///
/// It is a limit and not an average. Zero means that nothing was stated, or that the
/// error is below the clock's resolution. Stored in 32 bits so that a `Sample<f32>` stays
/// at 16 bytes. Longer errors saturate, at over an hour with a 1 MHz clock.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct TimeError(u32);

impl TimeError {
    /// No error worth mentioning.
    pub const NONE: Self = Self(0);

    /// The largest error, as a duration.
    #[must_use]
    pub const fn as_duration(self) -> Duration {
        Duration::from_ticks(self.0 as u64)
    }

    /// The error `part` of the way from this one to `other`. Rounds up.
    pub(crate) fn blend<T: FloatCore>(self, other: Self, part: T) -> Self {
        let ticks = |e: Self| T::from(e.0).unwrap_or_else(T::max_value);
        let mixed = ticks(self) + (ticks(other) - ticks(self)) * part;
        Self(FloatCore::ceil(mixed).to_u32().unwrap_or(u32::MAX))
    }
}

impl From<Duration> for TimeError {
    fn from(error: Duration) -> Self {
        Self(u32::try_from(error.as_ticks()).unwrap_or(u32::MAX))
    }
}

/// A value and the moment it was acquired.
///
/// The timestamp travels with the value, so time spent waiting in a wave never
/// distorts the data. Operators read time from here and never from the clock,
/// which is what makes them replayable on a host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
pub struct Sample<T> {
    /// When the value was acquired.
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    pub at: Instant,
    /// How far off `at` may be.
    pub timing: TimeError,
    /// The value itself.
    pub value: T,
}

// Waves copy samples a lot, so a change of this should not go unnoticed.
const _: () = assert!(size_of::<Sample<f32>>() == 16);

impl<T> Sample<T> {
    /// Pairs a value with its acquisition time, which is taken to be exact.
    pub const fn new(at: Instant, value: T) -> Self {
        Self {
            at,
            timing: TimeError::NONE,
            value,
        }
    }

    /// States how far off the timestamp may be.
    #[must_use]
    pub fn give_or_take(mut self, error: impl Into<TimeError>) -> Self {
        self.timing = error.into();
        self
    }

    /// Transforms the value and keeps the timestamp.
    pub fn map<U>(self, f: impl FnOnce(T) -> U) -> Sample<U> {
        Sample {
            at: self.at,
            timing: self.timing,
            value: f(self.value),
        }
    }
}

impl<T: Interpolate> Sample<T> {
    /// The value at `at`, or `None` if `at` is not between the two samples.
    pub(crate) fn between(before: &Self, after: &Self, at: Instant) -> Option<T> {
        // Return measurements untouched when `at` lands on one.
        if at == after.at {
            return Some(after.value.clone());
        }
        if at == before.at {
            return Some(before.value.clone());
        }
        let part = at.checked_duration_since(before.at)?;
        let whole = after.at.checked_duration_since(before.at)?;
        if part > whole {
            return None;
        }
        before
            .value
            .interpolate(&after.value, Fraction::new(part, whole))
    }
}

impl<T> Sample<Option<T>> {
    /// Nothing if the value is `None`. The same as for [`Option::transpose`].
    ///
    /// `ride_fn(Sample::transpose)` only lets through what is there.
    pub fn transpose(self) -> Option<Sample<T>> {
        Some(Sample {
            at: self.at,
            timing: self.timing,
            value: self.value?,
        })
    }
}

/// Tells readings that are late from a clock that went back.
///
/// Logic that moves forward in time has to drop what is older than its last reading. But if that one
/// had a wrong timestamp from the future, everything after it would look old.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Late(u8);

impl Late {
    pub(crate) const NONE: Self = Self(0);

    /// So many old readings in a row mean that the last timestamp was wrong, and not these.
    const MOST: u8 = 8;

    /// Whether to drop a reading from `at`, if the last one was from `last`.
    pub(crate) fn drops(&mut self, at: Instant, last: Instant) -> bool {
        if at >= last {
            self.0 = 0;
            return false;
        }
        self.0 += 1;
        if self.0 < Self::MOST {
            return true;
        }
        self.0 = 0;
        false
    }
}

/// What a [`Controller`](skeg::Controller) wants to know about time.
pub(crate) fn elapsed<T: FloatCore>(since: Duration, error: TimeError) -> Option<skeg::Elapsed<T>> {
    Some(skeg::Elapsed {
        since_last: seconds(since)?,
        give_or_take: seconds(error.as_duration())?,
    })
}

/// Converts a duration to seconds in `T`, or `None` if `T` cannot hold it.
pub(crate) fn seconds<T: FloatCore>(d: Duration) -> Option<T> {
    Some(T::from(d.as_micros())? / T::from(1_000_000u32)?)
}
