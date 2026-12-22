use crate::{Ride, Sample};

/// Which way a signal crossed a [`Threshold`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Crossing {
    /// The signal reached the high limit.
    Rising,
    /// The signal reached the low limit.
    Falling,
}

/// Emits an event when a signal crosses a limit, with hysteresis.
///
/// It reports only changes, so noise between `low` and `high` cannot make an
/// actuator chatter. The first event tells you the starting state, once the
/// signal is clearly on one side. NaN never causes an event.
#[derive(Clone, Copy, Debug)]
pub struct Threshold<T> {
    low: T,
    high: T,
    state: Option<Crossing>,
}

impl<T> Threshold<T> {
    /// Rises at or above `high` and falls at or below `low`. Expects `low < high`.
    pub const fn new(low: T, high: T) -> Self {
        Self {
            low,
            high,
            state: None,
        }
    }
}

impl<T: PartialOrd> Ride<Sample<T>> for Threshold<T> {
    type Out = Sample<Crossing>;

    fn ride(&mut self, input: Sample<T>) -> Option<Sample<Crossing>> {
        let now = if input.value >= self.high {
            Crossing::Rising
        } else if input.value <= self.low {
            Crossing::Falling
        } else {
            return None;
        };
        let changed = self.state != Some(now);
        self.state = Some(now);
        changed.then_some(Sample::new(input.at, now))
    }
}
