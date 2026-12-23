use num_traits::float::FloatCore;

use crate::{Ride, Sample, Uncertain};

/// Which way a signal crossed a [`Threshold`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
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
/// signal is clearly on one side. NaN never causes an event. To hear something for every reading,
/// make it [`repeating`](Self::repeating).
#[derive(Clone, Copy, Debug)]
pub struct Threshold<T> {
    low: T,
    high: T,
    state: Option<Crossing>,
    repeats: bool,
}

impl<T> Threshold<T> {
    /// Rises at or above `high` and falls at or below `low`. Expects `low < high`.
    pub const fn new(low: T, high: T) -> Self {
        Self {
            low,
            high,
            state: None,
            repeats: false,
        }
    }

    /// Says for every reading on which side the signal is, and not only when that changes.
    ///
    /// Between `low` and `high` it repeats the last answer. A reading that makes no sense, such as
    /// NaN, still gives nothing. So if there is no answer, there is no reading, which is what
    /// [`trip_if_idle`](crate::halt::Guarded::trip_if_idle) needs to know.
    #[must_use]
    pub const fn repeating(mut self) -> Self
    where
        T: Copy,
    {
        self.repeats = true;
        self
    }

    /// Reacts only when an [`Uncertain`] value is past the limit almost certainly.
    ///
    /// `sigmas` sets how certain. The value has to be past the limit by that many of its
    /// own standard deviations:
    ///
    /// | `sigmas` | Certainty |
    /// |---|---|
    /// | 1.28 | 90% |
    /// | 2.33 | 99% |
    /// | 3.09 | 99.9% |
    ///
    /// Each is the chance that the true value is past the limit, for a value sitting
    /// exactly on the edge. It applies to one value at a time. Over many values that sit
    /// close to the edge, one of them will be wrong sooner or later.
    pub const fn when_sure(self, sigmas: T) -> SureThreshold<T> {
        SureThreshold {
            threshold: self,
            sigmas,
        }
    }
}

impl<T: PartialOrd> Threshold<T> {
    /// Handles a value that lies between `least` and `most`.
    fn cross<V>(&mut self, input: Sample<V>, least: &T, most: &T) -> Option<Sample<Crossing>> {
        let now = if *least >= self.high {
            Crossing::Rising
        } else if *most <= self.low {
            Crossing::Falling
        } else if self.repeats && least <= most {
            // NaN is neither above nor below anything.
            return self.state.map(|state| input.map(|_| state));
        } else {
            return None;
        };
        let changed = self.state != Some(now);
        self.state = Some(now);
        (changed || self.repeats).then_some(input.map(|_| now))
    }
}

impl<T: PartialOrd + Copy> Ride<Sample<T>> for Threshold<T> {
    type Out = Sample<Crossing>;

    fn ride(&mut self, input: Sample<T>) -> Option<Sample<Crossing>> {
        self.cross(input, &input.value, &input.value)
    }
}

/// A [`Threshold`] that waits until it is sure. See [`Threshold::when_sure`].
///
/// While it is not sure it says nothing and the last event stands. If doing nothing is
/// not safe, watch for silence with a [`Timeout`](crate::time::Timeout).
#[derive(Clone, Copy, Debug)]
pub struct SureThreshold<T> {
    threshold: Threshold<T>,
    sigmas: T,
}

impl<T: FloatCore> Ride<Sample<Uncertain<T>>> for SureThreshold<T> {
    type Out = Sample<Crossing>;

    fn ride(&mut self, input: Sample<Uncertain<T>>) -> Option<Sample<Crossing>> {
        let Uncertain { value, sigma } = input.value;
        let margin = sigma * self.sigmas;
        if !margin.is_finite() {
            // It could be anything, so this is no reading.
            return None;
        }
        self.threshold
            .cross(input, &(value - margin), &(value + margin))
    }
}

#[cfg(feature = "black-box")]
mod memory {
    use super::{Crossing, SureThreshold, Threshold};
    use crate::black_box::Memory;

    impl<T> Memory for Threshold<T> {
        type State = Option<Crossing>;

        fn state(&self) -> Self::State {
            self.state
        }

        fn restore(&mut self, state: Self::State) {
            self.state = state;
        }
    }

    impl<T> Memory for SureThreshold<T> {
        type State = Option<Crossing>;

        fn state(&self) -> Self::State {
            self.threshold.state
        }

        fn restore(&mut self, state: Self::State) {
            self.threshold.state = state;
        }
    }
}
