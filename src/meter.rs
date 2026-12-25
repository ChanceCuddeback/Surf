use core::{cell::Cell, fmt};

use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::{Duration, Instant};

use crate::{Sample, Sink, halt::SafeState};

/// Records how long it takes from a reading to what comes of it.
///
/// Put it in front of an output, with [`on`](Self::on). It compares the time at which the output has taken a
/// sample with the sample's timestamp. So it counts everything in between: waiting in waves, other riders
/// that were in the way, and the computing.
///
/// ```
/// use embassy_time::Duration;
/// use surf::{Pass, Rider, Sample, time::Meter, wave::Latest};
///
/// static SPEED: Latest<Sample<f32>, 1> = Latest::new();
/// static DEMAND: Latest<Sample<f32>, 1> = Latest::new();
/// static METER: Meter = Meter::new(Duration::from_micros(500));
///
/// let rider = Rider::new(SPEED.rx(), Pass, METER.on(DEMAND.tx()));
/// // Later, in any other rider:
/// let timing = METER.timing();
/// assert_eq!(timing.late, 0);
/// ```
///
/// **The longest delay so far is not the longest that can happen.** Let it run for long, and under the worst
/// conditions that you can think of. Then leave some room.
pub struct Meter {
    limit: Duration,
    state: Mutex<CriticalSectionRawMutex, Cell<State>>,
}

#[derive(Clone, Copy)]
struct State {
    timing: Timing,
    last: Option<Instant>,
}

/// What a [`Meter`] has seen so far.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timing {
    /// How many samples there were.
    pub count: u32,
    /// How many of them were later than the limit.
    pub late: u32,
    /// The longest delay from the timestamp of a sample to the end of its delivery.
    pub delay: Duration,
    /// The longest time from one delivery to the next. For a loop with a period, this shows a missing one.
    pub gap: Duration,
}

impl Timing {
    const NONE: Self = Self {
        count: 0,
        late: 0,
        delay: Duration::from_ticks(0),
        gap: Duration::from_ticks(0),
    };
}

impl Meter {
    /// Counts what takes longer than `limit`.
    #[must_use]
    pub const fn new(limit: Duration) -> Self {
        Self {
            limit,
            state: Mutex::new(Cell::new(State {
                timing: Timing::NONE,
                last: None,
            })),
        }
    }

    /// Measures all that goes to this output.
    pub const fn on<O>(&self, output: O) -> Metered<'_, O> {
        Metered {
            meter: self,
            output,
        }
    }

    /// What it has seen so far. The counts stop at [`u32::MAX`].
    pub fn timing(&self) -> Timing {
        self.state.lock(Cell::get).timing
    }

    /// Forgets everything, such as what happened while the program started.
    pub fn reset(&self) {
        let blank = State {
            timing: Timing::NONE,
            last: None,
        };
        self.state.lock(|state| state.set(blank));
    }

    /// Something is done now that was due `at` this time. For code of your own, such as in an interrupt.
    pub fn done(&self, at: Instant) {
        let now = Instant::now();
        let delay = now.saturating_duration_since(at);
        self.state.lock(|state| {
            let State { mut timing, last } = state.get();
            timing.count = timing.count.saturating_add(1);
            timing.late = timing.late.saturating_add(u32::from(delay > self.limit));
            timing.delay = timing.delay.max(delay);
            if let Some(last) = last {
                timing.gap = timing.gap.max(now.saturating_duration_since(last));
            }
            state.set(State {
                timing,
                last: Some(now),
            });
        });
    }
}

impl fmt::Debug for Meter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Meter")
            .field("limit", &self.limit)
            .field("timing", &self.timing())
            .finish_non_exhaustive()
    }
}

/// An output with a [`Meter`]. Made by [`Meter::on`].
#[derive(Debug)]
pub struct Metered<'a, O> {
    meter: &'a Meter,
    output: O,
}

impl<T, O: Sink<Sample<T>>> Sink<Sample<T>> for Metered<'_, O> {
    async fn put(&mut self, item: Sample<T>) {
        let at = item.at;
        self.output.put(item).await;
        self.meter.done(at);
    }
}

impl<O: SafeState> SafeState for Metered<'_, O> {
    async fn make_safe(&mut self) {
        self.output.make_safe().await;
    }
}
