//! Run a pipeline on a host with recorded data in place of hardware.
//!
//! Swap the sensor for a [`Replay`] and the final sink for a [`Collect`], then
//! drive everything with [`run_until_stalled`] (needs the `std` feature).

use embassy_futures::yield_now;

use embassy_time::Timer;

use crate::{Sample, Sink, Source};

/// A source that plays back an iterator, then waits forever.
///
/// It yields to the other riders before each item, so a recording does not
/// overrun a wave just because it is always ready.
#[derive(Clone, Debug)]
pub struct Replay<I>(I);

impl<I: Iterator> Replay<I> {
    /// Plays back `items` in order.
    pub fn new(items: impl IntoIterator<IntoIter = I>) -> Self {
        Self(items.into_iter())
    }
}

impl<I: Iterator> Source for Replay<I> {
    type Item = I::Item;

    async fn next(&mut self) -> I::Item {
        yield_now().await;
        match self.0.next() {
            Some(item) => item,
            None => core::future::pending().await,
        }
    }
}

/// A source that plays back samples at the times they were taken, by the clock.
///
/// Use it with a mock clock and [`run_for`] to test logic that depends on time itself, such as
/// a [`Timeout`](crate::time::Timeout) or a [time limit](crate::halt::Guarded::trip_if_idle).
/// Samples from the past come at once.
#[derive(Clone, Debug)]
pub struct OnTime<I: Iterator> {
    samples: I,
    next: Option<I::Item>,
}

impl<T, I: Iterator<Item = Sample<T>>> OnTime<I> {
    /// Plays back `samples`, which must be in time order.
    pub fn new(samples: impl IntoIterator<IntoIter = I>) -> Self {
        Self {
            samples: samples.into_iter(),
            next: None,
        }
    }
}

impl<T, I: Iterator<Item = Sample<T>>> Source for OnTime<I> {
    type Item = Sample<T>;

    async fn next(&mut self) -> Sample<T> {
        if self.next.is_none() {
            self.next = self.samples.next();
        }
        if let Some(sample) = &self.next {
            Timer::at(sample.at).await;
        }
        match self.next.take() {
            Some(sample) => sample,
            None => core::future::pending().await,
        }
    }
}

/// A sink that appends to any collection, such as a `Vec`.
#[derive(Debug)]
pub struct Collect<'a, C>(pub &'a mut C);

impl<T, C: Extend<T>> Sink<T> for Collect<'_, C> {
    async fn put(&mut self, item: T) {
        self.0.extend(core::iter::once(item));
    }
}

/// Polls `future` until it finishes or has nothing left to do.
///
/// Riders never finish, so for a pipeline fed by [`Replay`] this returns
/// `Pending` once all the data has flowed through. Call it again after advancing
/// a mock clock to continue. It never returns if a source is endless.
#[cfg(feature = "std")]
pub fn run_until_stalled<F: Future>(
    mut future: core::pin::Pin<&mut F>,
) -> core::task::Poll<F::Output> {
    use core::{
        sync::atomic::{AtomicBool, Ordering},
        task::{Context, Poll, Waker},
    };
    use std::{sync::Arc, task::Wake};

    struct Flag(AtomicBool);

    impl Wake for Flag {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::SeqCst);
        }
    }

    let flag = Arc::new(Flag(AtomicBool::new(true)));
    let waker = Waker::from(flag.clone());
    while flag.0.swap(false, Ordering::SeqCst) {
        if let Poll::Ready(out) = future.as_mut().poll(&mut Context::from_waker(&waker)) {
            return Poll::Ready(out);
        }
    }
    Poll::Pending
}

/// Runs `future` while a mock clock moves forward by `time`, in steps of `step`.
///
/// `advance` moves the clock. With `embassy-time`'s `mock-driver` feature, pass
/// `|step| MockDriver::get().advance(step)`. That clock is shared by the whole program, so
/// do not let tests that use it run at the same time.
///
/// If the riders should change what they measure, or if they are launched on an executor, use `surf::sim`. That needs
/// the `sim` feature.
#[cfg(feature = "std")]
pub fn run_for<F: Future>(
    mut future: core::pin::Pin<&mut F>,
    time: embassy_time::Duration,
    step: embassy_time::Duration,
    mut advance: impl FnMut(embassy_time::Duration),
) -> core::task::Poll<F::Output> {
    let steps = time.as_ticks().div_ceil(step.as_ticks());
    for _ in 0..steps {
        let state = run_until_stalled(future.as_mut());
        if state.is_ready() {
            return state;
        }
        advance(step);
    }
    run_until_stalled(future)
}
