use core::{cell::Cell, fmt};

use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};

/// Counts readings that a part of a pipeline had to drop.
///
/// Logic lives inside its rider, where nobody can ask it anything. So the count is kept outside, in a
/// `static`, and any rider or interrupt can read it:
///
/// ```
/// use embassy_time::Duration;
/// use surf::{Counter, clock::{ClockSpec, Synced}};
///
/// static DROPPED: Counter = Counter::new();
///
/// let ms = Duration::from_millis;
/// // A sensor that counts microseconds with 32 bits, and with an error of up to 100 ppm.
/// let synced = Synced::new(ClockSpec::new(1_000_000, 32, 100), ms(0)..=ms(4), ms(2))
///     .count_dropped(&DROPPED);
/// assert_eq!(DROPPED.get(), 0);
/// ```
///
/// It stops at [`u32::MAX`]. Several parts can share one, but then you cannot tell who dropped what.
///
/// Waves count what they lose by themselves, see [`Broadcast::lost`](crate::wave::Broadcast::lost).
pub struct Counter(Mutex<CriticalSectionRawMutex, Cell<u32>>);

impl Counter {
    /// Starts at 0.
    #[must_use]
    pub const fn new() -> Self {
        Self(Mutex::new(Cell::new(0)))
    }

    /// How many so far.
    pub fn get(&self) -> u32 {
        self.0.lock(Cell::get)
    }

    /// Counts one more. For your own logic that drops something.
    pub fn count(&self) {
        self.0.lock(|n| n.set(n.get().saturating_add(1)));
    }
}

impl Default for Counter {
    fn default() -> Self {
        Self::new()
    }
}

impl fmt::Debug for Counter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Counter").field(&self.get()).finish()
    }
}

/// Where a part counts, if anybody wants to know.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Dropped(pub(crate) Option<&'static Counter>);

impl Dropped {
    pub(crate) const NOWHERE: Self = Self(None);

    pub(crate) fn count(self) {
        if let Some(counter) = self.0 {
            counter.count();
        }
    }

    /// Counts if there is no output, for logic that always has one unless it drops its input.
    pub(crate) fn unless<T>(self, output: Option<T>) -> Option<T> {
        if output.is_none() {
            self.count();
        }
        output
    }
}
