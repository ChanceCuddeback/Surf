use embassy_time::Duration;
use num_traits::float::FloatCore;

use crate::{Ride, Sample, Uncertain, sample::seconds};

/// A first-order low-pass filter with time constant `tau`.
///
/// The smoothing factor comes from the real gap between samples, so jitter and
/// dropouts do not change the filter's behavior. The first sample passes through.
///
/// Like any causal filter it lags: slow signals come out about `tau` late. Follow
/// it with [`Latency`]`::new(tau)` if the timestamp has to be right.
#[derive(Clone, Copy, Debug)]
pub struct LowPass<T> {
    tau: Duration,
    last: Option<Sample<T>>,
}

impl<T> LowPass<T> {
    /// A longer `tau` smooths more and responds more slowly.
    #[must_use]
    pub const fn new(tau: Duration) -> Self {
        Self { tau, last: None }
    }
}

impl<T: FloatCore> Ride<Sample<T>> for LowPass<T> {
    type Out = Sample<T>;

    fn ride(&mut self, input: Sample<T>) -> Option<Sample<T>> {
        let out = match self.last {
            None => input,
            Some(last) => {
                let dt = seconds::<T>(input.at.saturating_duration_since(last.at))?;
                let total = dt + seconds::<T>(self.tau)?;
                // With no smoothing and no elapsed time, the newest value wins.
                let alpha = if total > T::zero() {
                    dt / total
                } else {
                    T::one()
                };
                let mut out = input.map(|v| last.value + (v - last.value) * alpha);
                out.timing = last.timing.blend(input.timing, alpha);
                out
            }
        };
        self.last = Some(out);
        Some(out)
    }
}

/// Corrects timestamps for a known, constant delay.
///
/// A reading describes the world as it was some time before you received it: the
/// sensor integrates, converts and filters first. Datasheets call this group
/// delay, latency or response delay. For an averaging sensor it is half the
/// integration time. Put this in the acquisition rider, where the hardware is known.
///
/// An uncorrected delay `d` causes an error of `d` times the signal's rate of
/// change, which no later processing can see.
#[derive(Clone, Copy, Debug)]
pub struct Latency {
    delay: Duration,
    spread: Duration,
}

impl Latency {
    /// Moves timestamps `delay` into the past.
    #[must_use]
    pub const fn new(delay: Duration) -> Self {
        Self {
            delay,
            spread: Duration::from_ticks(0),
        }
    }

    /// States that the delay itself is only known to within `spread`. It is added to each
    /// sample's timing error.
    #[must_use]
    pub const fn give_or_take(mut self, spread: Duration) -> Self {
        self.spread = spread;
        self
    }
}

impl<T> Ride<Sample<T>> for Latency {
    type Out = Sample<T>;

    /// Emits nothing for values measured before the clock started.
    fn ride(&mut self, input: Sample<T>) -> Option<Sample<T>> {
        let error = input.timing.as_duration() + self.spread;
        let at = input.at.checked_sub(self.delay)?;
        Some(Sample::new(at, input.value).give_or_take(error))
    }
}

/// The rate of change per second between consecutive samples.
///
/// Emits nothing for the first sample, or when time did not advance.
#[derive(Clone, Copy, Debug)]
pub struct Rate<T> {
    last: Option<Sample<T>>,
}

impl<T> Rate<T> {
    /// Starts with no previous sample.
    #[must_use]
    pub const fn new() -> Self {
        Self { last: None }
    }
}

impl<T> Default for Rate<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: FloatCore> Ride<Sample<T>> for Rate<T> {
    type Out = Sample<T>;

    fn ride(&mut self, input: Sample<T>) -> Option<Sample<T>> {
        let last = self.last.replace(input)?;
        let dt = seconds::<T>(input.at.saturating_duration_since(last.at))?;
        let mut out = input.map(|v| (v - last.value) / dt);
        out.timing = input.timing.max(last.timing);
        (dt > T::zero()).then_some(out)
    }
}

/// Keeps the first of every `n` items and drops the rest.
///
/// Filter first if the signal has content above the new rate, or it will alias.
#[derive(Clone, Copy, Debug)]
pub struct Decimate {
    n: u32,
    seen: u32,
}

impl Decimate {
    /// Keeps one item in `n`. Zero is treated as one.
    #[must_use]
    pub const fn new(n: u32) -> Self {
        Self { n, seen: 0 }
    }
}

impl<T> Ride<T> for Decimate {
    type Out = T;

    fn ride(&mut self, input: T) -> Option<T> {
        let keep = self.seen == 0;
        self.seen += 1;
        if self.seen >= self.n {
            self.seen = 0;
        }
        keep.then_some(input)
    }
}

/// Attaches a sensor's noise to its values, for logic that needs to know it.
#[derive(Clone, Copy, Debug)]
pub struct WithSigma<T>(T);

impl<T> WithSigma<T> {
    /// `sigma` is the standard deviation of the noise, in the unit of the values.
    pub const fn new(sigma: T) -> Self {
        Self(sigma)
    }
}

impl<T: Copy> Ride<Sample<T>> for WithSigma<T> {
    type Out = Sample<Uncertain<T>>;

    fn ride(&mut self, input: Sample<T>) -> Option<Self::Out> {
        let sigma = self.0;
        Some(input.map(|value| Uncertain { value, sigma }))
    }
}

#[cfg(feature = "black-box")]
mod memory {
    use serde::{Serialize, de::DeserializeOwned};

    use super::{Decimate, Latency, LowPass, Rate, Sample, WithSigma};
    use crate::black_box::Memory;

    impl<T: Copy + Serialize + DeserializeOwned> Memory for LowPass<T> {
        type State = Option<Sample<T>>;

        fn state(&self) -> Self::State {
            self.last
        }

        fn restore(&mut self, state: Self::State) {
            self.last = state;
        }
    }

    impl<T: Copy + Serialize + DeserializeOwned> Memory for Rate<T> {
        type State = Option<Sample<T>>;

        fn state(&self) -> Self::State {
            self.last
        }

        fn restore(&mut self, state: Self::State) {
            self.last = state;
        }
    }

    impl Memory for Decimate {
        type State = u32;

        fn state(&self) -> u32 {
            self.seen
        }

        fn restore(&mut self, state: u32) {
            self.seen = state;
        }
    }

    impl Memory for Latency {
        type State = ();

        fn state(&self) {}

        fn restore(&mut self, (): ()) {}
    }

    impl<T> Memory for WithSigma<T> {
        type State = ();

        fn state(&self) {}

        fn restore(&mut self, (): ()) {}
    }
}
