use embassy_time::{Duration, Instant};
use heapless::Deque;
use num_traits::float::FloatCore;

use crate::{Sample, sample::seconds};

/// The trail a rider leaves behind: its last `N` samples, oldest first.
///
/// Storage is inline and fixed. Once full, each push evicts the oldest sample.
/// Samples are expected in time order, as one acquisition rider produces them.
#[derive(Clone, Debug)]
pub struct Wake<T, const N: usize> {
    samples: Deque<Sample<T>, N>,
}

impl<T, const N: usize> Wake<T, N> {
    /// An empty wake.
    pub const fn new() -> Self {
        const { assert!(N > 0, "a wake needs room for at least one sample") };
        Self {
            samples: Deque::new(),
        }
    }

    /// Adds the newest sample and returns the one it evicted, if any.
    pub fn push(&mut self, sample: Sample<T>) -> Option<Sample<T>> {
        let evicted = if self.samples.is_full() {
            self.samples.pop_front()
        } else {
            None
        };
        // Cannot fail: there is room, because N > 0 and a full buffer just gave up a slot.
        let _ = self.samples.push_back(sample);
        evicted
    }

    /// The newest sample.
    pub fn latest(&self) -> Option<&Sample<T>> {
        self.samples.back()
    }

    /// The oldest sample still held.
    pub fn oldest(&self) -> Option<&Sample<T>> {
        self.samples.front()
    }

    /// Every sample, oldest first. Call `.rev()` for newest first.
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = &Sample<T>> {
        self.samples.iter()
    }

    /// Samples acquired at or after `start`, oldest first.
    pub fn since(&self, start: Instant) -> impl DoubleEndedIterator<Item = &Sample<T>> {
        self.iter().filter(move |s| s.at >= start)
    }

    /// Time between the oldest and newest samples.
    pub fn span(&self) -> Duration {
        match (self.oldest(), self.latest()) {
            (Some(a), Some(b)) => b.at.saturating_duration_since(a.at),
            _ => Duration::from_ticks(0),
        }
    }

    /// How many samples are held.
    pub fn len(&self) -> usize {
        self.samples.iter().len()
    }

    /// Whether nothing has been pushed yet.
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// Whether the next push will evict a sample.
    pub fn is_full(&self) -> bool {
        self.samples.is_full()
    }

    /// Forgets everything.
    pub fn clear(&mut self) {
        self.samples.clear();
    }
}

impl<T: FloatCore, const N: usize> Wake<T, N> {
    /// The value at `at`, linearly interpolated between its neighbours.
    ///
    /// Returns `None` outside the held range, because that would be a guess.
    /// This is the building block for lining up sensors with different rates.
    pub fn value_at(&self, at: Instant) -> Option<T> {
        let mut before: Option<&Sample<T>> = None;
        for after in self.iter() {
            if after.at == at {
                return Some(after.value);
            }
            if after.at > at {
                let before = before?;
                let whole = seconds::<T>(after.at.checked_duration_since(before.at)?)?;
                let part = seconds::<T>(at.checked_duration_since(before.at)?)?;
                return Some(before.value + (after.value - before.value) * (part / whole));
            }
            before = Some(after);
        }
        None
    }
}

impl<T, const N: usize> Default for Wake<T, N> {
    fn default() -> Self {
        Self::new()
    }
}
