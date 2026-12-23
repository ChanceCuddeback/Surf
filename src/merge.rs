use embassy_futures::select::{self, select};
use embassy_time::{Duration, Instant, with_deadline};

use crate::{Counter, Sample, Source, counter::Dropped};

/// An item from one of two sources. See [`Merge`] and [`InOrder`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub enum Either<A, B> {
    /// From the first one.
    First(A),
    /// From the second one.
    Second(B),
}

/// One source made from two, so a rider can react to several inputs.
///
/// Items arrive as [`Either`], in the order they become ready. When both are
/// ready the inputs take turns, so a busy one cannot starve the other. Nest
/// merges for more than two inputs.
///
/// Items are not sorted by timestamp. For logic that needs that, use [`InOrder`].
///
/// Both sources must be cancel safe. See [`Source`].
#[derive(Debug)]
pub struct Merge<A, B> {
    a: A,
    b: B,
    b_first: bool,
}

impl<A: Source, B: Source> Merge<A, B> {
    /// Merges two sources.
    pub const fn new(a: A, b: B) -> Self {
        Self {
            a,
            b,
            b_first: false,
        }
    }
}

impl<A: Source, B: Source> Source for Merge<A, B> {
    type Item = Either<A::Item, B::Item>;

    async fn next(&mut self) -> Self::Item {
        // `select` polls its first argument first, so whoever won last goes second.
        let item = if self.b_first {
            match select(self.b.next(), self.a.next()).await {
                select::Either::First(b) => Either::Second(b),
                select::Either::Second(a) => Either::First(a),
            }
        } else {
            match select(self.a.next(), self.b.next()).await {
                select::Either::First(a) => Either::First(a),
                select::Either::Second(b) => Either::Second(b),
            }
        };
        self.b_first = matches!(item, Either::First(_));
        item
    }
}

/// Two sampled sources merged by timestamp, oldest first.
///
/// Readings rarely arrive in the order they were taken, because sensors have
/// different delays. This holds the newest reading of one source until the other has
/// reported something newer, so time never runs backwards. Other readings wait in
/// their waves, so make those deep enough to cover the difference in delay.
///
/// A silent source therefore stops the output. Set a limit with
/// [`with_patience`](Self::with_patience) if the other one has to carry on alone.
///
/// It trusts the timestamps. One from the future holds up its source until that time has come.
///
/// Nest for more than two sources. Cancel safe, and so must both sources be.
#[derive(Debug)]
pub struct InOrder<A: Source, B: Source> {
    a: A,
    b: B,
    next_a: Option<A::Item>,
    next_b: Option<B::Item>,
    patience: Option<Duration>,
    /// Timestamp of the last output.
    last: Instant,
    dropped: Dropped,
}

impl<A: Source, B: Source> InOrder<A, B> {
    /// Merges two sources, each of which must already be in time order.
    pub const fn new(a: A, b: B) -> Self {
        Self {
            a,
            b,
            next_a: None,
            next_b: None,
            patience: None,
            last: Instant::from_ticks(0),
            dropped: Dropped::NOWHERE,
        }
    }

    /// Stops waiting for a source once a reading from the other is this old.
    ///
    /// Choose the longest delay you expect. A reading that turns up even later is
    /// dropped if something newer has already gone out.
    #[must_use]
    pub const fn with_patience(mut self, patience: Duration) -> Self {
        self.patience = Some(patience);
        self
    }

    /// Counts readings that are dropped, because something newer has already
    /// gone out.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.dropped = Dropped(Some(counter));
        self
    }
}

/// Waits for `source`, but only until `deadline`.
async fn next_before<S: Source>(source: &mut S, deadline: Option<Instant>) -> Option<S::Item> {
    match deadline {
        None => Some(source.next().await),
        Some(at) => with_deadline(at, source.next()).await.ok(),
    }
}

impl<T, U, A, B> Source for InOrder<A, B>
where
    A: Source<Item = Sample<T>>,
    B: Source<Item = Sample<U>>,
{
    type Item = Sample<Either<T, U>>;

    async fn next(&mut self) -> Self::Item {
        loop {
            let a_first = match (&self.next_a, &self.next_b) {
                (None, None) => {
                    match select(self.a.next(), self.b.next()).await {
                        select::Either::First(a) => self.next_a = Some(a),
                        select::Either::Second(b) => self.next_b = Some(b),
                    }
                    continue;
                }
                (Some(a), Some(b)) => a.at <= b.at,
                (Some(a), None) => {
                    let deadline = self.patience.map(|p| a.at + p);
                    self.next_b = next_before(&mut self.b, deadline).await;
                    if self.next_b.is_some() {
                        continue;
                    }
                    true
                }
                (None, Some(b)) => {
                    let deadline = self.patience.map(|p| b.at + p);
                    self.next_a = next_before(&mut self.a, deadline).await;
                    if self.next_a.is_some() {
                        continue;
                    }
                    false
                }
            };
            let item = if a_first {
                self.next_a.take().map(|a| a.map(Either::First))
            } else {
                self.next_b.take().map(|b| b.map(Either::Second))
            };
            let item = item.filter(|item| item.at >= self.last);
            if let Some(item) = self.dropped.unless(item) {
                self.last = item.at;
                return item;
            }
        }
    }
}
