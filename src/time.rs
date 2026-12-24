//! Timing events: periodic ticks, sampled sensors and silence detection.

use embassy_time::{Duration, Instant, Ticker, with_deadline};

use crate::{Sample, Source};

pub use crate::meter::{Meter, Metered, Timing};

/// A sensor that can be read on demand.
///
/// Implement this for your driver. If reads can fail, make `Value` a `Result`
/// and let the next rider decide what an error means.
pub trait Sensor {
    /// What one reading produces.
    type Value;

    /// Takes one reading.
    async fn read(&mut self) -> Self::Value;
}

/// Reads a [`Sensor`] on a fixed period and timestamps each reading.
///
/// The measurement happened at some point during the read. The timestamp is the middle of
/// it, and half its duration is the timing error. That holds for sensors that convert on
/// request. If yours returns an older reading, correct for that with
/// [`Latency`](crate::ops::Latency).
///
/// The period does not drift with read time. If a read overruns, the missed ticks fire
/// back to back.
///
/// Not cancel safe, because a read could be abandoned halfway. Give it its own
/// rider and merge downstream of a wave.
#[derive(Debug)]
pub struct Sampler<S> {
    ticker: Ticker,
    sensor: S,
}

impl<S: Sensor> Sampler<S> {
    /// Reads `sensor` once per `period`, starting one period from now.
    pub fn every(period: Duration, sensor: S) -> Self {
        Self {
            ticker: Ticker::every(period),
            sensor,
        }
    }
}

impl<S: Sensor> Source for Sampler<S> {
    type Item = Sample<S::Value>;

    async fn next(&mut self) -> Self::Item {
        self.ticker.next().await;
        let start = Instant::now();
        let value = self.sensor.read().await;
        let end = Instant::now();
        let middle = start + (end - start) / 2;
        Sample::new(middle, value).give_or_take(end - middle)
    }
}

/// Yields the current time once per period.
///
/// Merge it with a wave to do periodic work, such as flushing a log.
#[derive(Debug)]
pub struct Ticks(Ticker);

impl Ticks {
    /// Ticks once per `period`, starting one period from now.
    #[must_use]
    pub fn every(period: Duration) -> Self {
        Self(Ticker::every(period))
    }
}

impl Source for Ticks {
    type Item = Instant;

    async fn next(&mut self) -> Instant {
        self.0.next().await;
        Instant::now()
    }
}

/// What a [`Timeout`] saw.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub enum Heard<T> {
    /// An item arrived in time.
    Item(T),
    /// Nothing arrived for a whole limit. Repeats once per limit until it does.
    Silent,
}

/// Wraps a source and reports when it goes quiet, so a dead sensor is an event.
///
/// The inner source must be cancel safe. See [`Source`].
#[derive(Debug)]
pub struct Timeout<S> {
    source: S,
    limit: Duration,
    deadline: Instant,
}

impl<S: Source> Timeout<S> {
    /// Expects an item from `source` at least once per `limit`, starting now.
    pub fn new(source: S, limit: Duration) -> Self {
        Self {
            source,
            limit,
            deadline: Instant::now() + limit,
        }
    }
}

impl<S: Source> Source for Timeout<S> {
    type Item = Heard<S::Item>;

    async fn next(&mut self) -> Self::Item {
        // The deadline lives in `self` so that cancelling `next` does not extend it.
        let watched = match with_deadline(self.deadline, self.source.next()).await {
            Ok(item) => Heard::Item(item),
            Err(_) => Heard::Silent,
        };
        self.deadline = Instant::now() + self.limit;
        watched
    }
}
