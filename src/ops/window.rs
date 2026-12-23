use embassy_time::Duration;
use num_traits::float::FloatCore;

use crate::opaque::opaque;
use crate::{Ride, Sample, Wake};

/// Runs a closure over the history after every sample.
///
/// ```
/// use embassy_time::Instant;
/// use surf::{ops::Windowed, Ride, Sample, Wake};
///
/// // Peak-to-peak over the last 3 samples.
/// let mut swing = Windowed::new(|w: &Wake<i32, 3>| {
///     let values = || w.iter().map(|s| s.value);
///     Some(values().max()? - values().min()?)
/// });
/// let at = Instant::from_millis(0);
/// swing.ride(Sample::new(at, 5));
/// assert_eq!(swing.ride(Sample::new(at, 9)).unwrap().value, 4);
/// ```
pub struct Windowed<F, T, const N: usize> {
    wake: Wake<T, N>,
    f: F,
}

opaque!([F, T, const N: usize] Windowed<F, T, N> as "Windowed");

impl<F, T, Out, const N: usize> Windowed<F, T, N>
where
    F: FnMut(&Wake<T, N>) -> Option<Out>,
{
    /// Calls `f` with the last `N` samples each time one arrives.
    pub const fn new(f: F) -> Self {
        Self {
            wake: Wake::new(),
            f,
        }
    }
}

impl<F, T, Out, const N: usize> Ride<Sample<T>> for Windowed<F, T, N>
where
    F: FnMut(&Wake<T, N>) -> Option<Out>,
{
    type Out = Sample<Out>;

    fn ride(&mut self, input: Sample<T>) -> Option<Sample<Out>> {
        let at = input.at;
        self.wake.push(input);
        let out = Sample::new(at, (self.f)(&self.wake)?);
        Some(out.give_or_take(self.wake.timing()))
    }
}

/// The mean of a wake, or `None` if it is empty.
fn mean<T: FloatCore, const N: usize>(wake: &Wake<T, N>) -> Option<T> {
    let sum = wake.iter().fold(T::zero(), |acc, s| acc + s.value);
    (!wake.is_empty()).then_some(sum / T::from(wake.len())?)
}

/// The mean of the last `N` samples. Emits nothing until it has `N`.
///
/// Sums the window every time. That costs `N` additions, but unlike a running
/// total it cannot accumulate rounding error over months of uptime.
///
/// A mean of past samples describes the middle of the window, not its end. With
/// [`new`](Self::new) the output carries the newest timestamp, so it lags the
/// real signal by half a window. Use [`centered`](Self::centered) when the
/// timestamp has to be right, above all before [`Align`](crate::align::Align).
#[derive(Clone, Debug, Default)]
pub struct RollingMean<T, const N: usize> {
    wake: Wake<T, N>,
    centered: bool,
}

impl<T, const N: usize> RollingMean<T, N> {
    /// Stamps each mean with the time of the newest sample.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            wake: Wake::new(),
            centered: false,
        }
    }

    /// Stamps each mean with the mean time of its samples, which removes the lag
    /// from the data. The output is no fresher, only correctly labelled.
    #[must_use]
    pub const fn centered() -> Self {
        Self {
            wake: Wake::new(),
            centered: true,
        }
    }
}

impl<T: FloatCore, const N: usize> Ride<Sample<T>> for RollingMean<T, N> {
    type Out = Sample<T>;

    fn ride(&mut self, input: Sample<T>) -> Option<Sample<T>> {
        self.wake.push(input);
        if !self.wake.is_full() {
            return None;
        }
        let at = if self.centered {
            // Average offsets rather than absolute times, so the sum cannot overflow.
            let start = self.wake.oldest()?.at;
            let offsets = self
                .wake
                .iter()
                .map(|s| s.at.saturating_duration_since(start));
            let total: u64 = offsets.map(|d| d.as_ticks()).sum();
            start + Duration::from_ticks(total / self.wake.len() as u64)
        } else {
            input.at
        };
        Some(Sample::new(at, mean(&self.wake)?).give_or_take(self.wake.timing()))
    }
}

/// A summary of one window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Stats<T> {
    /// Arithmetic mean.
    pub mean: T,
    /// Population variance (divides by `N`, not `N - 1`).
    pub variance: T,
    /// Smallest value.
    pub min: T,
    /// Largest value.
    pub max: T,
}

/// [`Stats`] of the last `N` samples. Emits nothing until it has `N`.
#[derive(Clone, Debug, Default)]
pub struct RollingStats<T, const N: usize>(Wake<T, N>);

impl<T, const N: usize> RollingStats<T, N> {
    /// An empty window.
    #[must_use]
    pub const fn new() -> Self {
        Self(Wake::new())
    }
}

impl<T: FloatCore, const N: usize> Ride<Sample<T>> for RollingStats<T, N> {
    type Out = Sample<Stats<T>>;

    fn ride(&mut self, input: Sample<T>) -> Option<Self::Out> {
        self.0.push(input);
        if !self.0.is_full() {
            return None;
        }
        let mean = mean(&self.0)?;
        let mut stats = Stats {
            mean,
            variance: T::zero(),
            min: input.value,
            max: input.value,
        };
        for s in self.0.iter() {
            let d = s.value - mean;
            stats.variance = stats.variance + d * d;
            stats.min = stats.min.min(s.value);
            stats.max = stats.max.max(s.value);
        }
        stats.variance = stats.variance / T::from(N)?;
        Some(Sample::new(input.at, stats).give_or_take(self.0.timing()))
    }
}

#[cfg(feature = "black-box")]
mod memory {
    use serde::{Serialize, de::DeserializeOwned};

    use super::{RollingMean, RollingStats, Wake, Windowed};
    use crate::black_box::Memory;

    impl<T: Clone + Serialize + DeserializeOwned, const N: usize> Memory for RollingMean<T, N> {
        type State = Wake<T, N>;

        fn state(&self) -> Self::State {
            self.wake.clone()
        }

        fn restore(&mut self, state: Self::State) {
            self.wake = state;
        }
    }

    impl<T: Clone + Serialize + DeserializeOwned, const N: usize> Memory for RollingStats<T, N> {
        type State = Wake<T, N>;

        fn state(&self) -> Self::State {
            self.0.clone()
        }

        fn restore(&mut self, state: Self::State) {
            self.0 = state;
        }
    }

    impl<F, T: Clone + Serialize + DeserializeOwned, const N: usize> Memory for Windowed<F, T, N> {
        type State = Wake<T, N>;

        fn state(&self) -> Self::State {
            const { crate::rider::assert_no_captures::<F>() }
            self.wake.clone()
        }

        fn restore(&mut self, state: Self::State) {
            self.wake = state;
        }
    }
}
