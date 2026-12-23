//! Waves: the channels that carry items between riders.
//!
//! | Wave | Who receives an item | Use it for |
//! |---|---|---|
//! | [`Broadcast`] | every receiver | samples that several riders need |
//! | [`Latest`] | every receiver, newest value only | state, where old values are useless |
//! | [`Queue`] | exactly one receiver (MPMC) | sharing out work, or a private link |
//!
//! Waves are `const` constructible, so they normally live in a `static`. `M` is an
//! Embassy raw mutex: use `CriticalSectionRawMutex` when an interrupt or another
//! executor is involved, and `ThreadModeRawMutex` or `NoopRawMutex` otherwise.

use core::{
    cell::{Cell, RefCell},
    future::poll_fn,
    task::Poll,
};

use embassy_sync::{
    blocking_mutex::{Mutex, raw::RawMutex},
    pubsub::{PubSubChannel, Publisher, Subscriber, WaitResult},
    waitqueue::MultiWakerRegistration,
    watch::{self, Watch},
};
use heapless::Deque;

use crate::opaque::opaque;
use crate::{Sink, Source};

/// What a sender does when the wave is full.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Overflow {
    /// Wait for room. Nothing is lost, but a slow receiver stalls the sender.
    Block,
    /// Discard the item being sent. Keeps the oldest data.
    DropNewest,
    /// Discard the oldest item in the wave. Keeps the freshest data.
    DropOldest,
}

/// Every sender or receiver slot of a wave is taken.
///
/// Raise the wave's `SUBS` or `PUBS` parameter.
#[derive(thiserror::Error, Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[error("every sender or receiver slot of this wave is taken")]
pub struct NoSlots;

/// A saturating loss counter. Uses the wave's mutex, so it needs no atomics.
struct Losses<M: RawMutex>(Mutex<M, Cell<u32>>);

impl<M: RawMutex> Losses<M> {
    const fn new() -> Self {
        Self(Mutex::new(Cell::new(0)))
    }

    fn add(&self, n: u64) {
        let n = u32::try_from(n).unwrap_or(u32::MAX);
        self.0.lock(|c| c.set(c.get().saturating_add(n)));
    }

    fn get(&self) -> u32 {
        self.0.lock(Cell::get)
    }
}

/// A wave where every receiver sees every item.
///
/// Holds up to `CAP` items, for at most `SUBS` receivers and `PUBS` senders.
///
/// A receiver sees only what is sent after it was created. An item sent while
/// there are no receivers goes nowhere and is not counted as lost.
#[doc(alias = "pubsub")]
pub struct Broadcast<
    M: RawMutex,
    T: Clone,
    const CAP: usize,
    const SUBS: usize,
    const PUBS: usize = 1,
> {
    channel: PubSubChannel<M, T, CAP, SUBS, PUBS>,
    losses: Losses<M>,
}

opaque!([M: RawMutex, T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize] Broadcast<M, T, CAP, SUBS, PUBS> as "Broadcast");

impl<M: RawMutex, T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize>
    Broadcast<M, T, CAP, SUBS, PUBS>
{
    /// An empty wave.
    #[must_use]
    pub const fn new() -> Self {
        const { assert!(CAP > 0, "a wave needs room for at least one item") };
        Self {
            channel: PubSubChannel::new(),
            losses: Losses::new(),
        }
    }

    /// Claims a sender slot.
    ///
    /// # Errors
    ///
    /// [`NoSlots`] if there are already `PUBS` senders.
    pub fn tx(
        &self,
        overflow: Overflow,
    ) -> Result<BroadcastTx<'_, M, T, CAP, SUBS, PUBS>, NoSlots> {
        Ok(BroadcastTx {
            publisher: self.channel.publisher().map_err(|_| NoSlots)?,
            losses: &self.losses,
            overflow,
        })
    }

    /// Claims a receiver slot.
    ///
    /// # Errors
    ///
    /// [`NoSlots`] if there are already `SUBS` receivers.
    pub fn rx(&self) -> Result<BroadcastRx<'_, M, T, CAP, SUBS, PUBS>, NoSlots> {
        Ok(BroadcastRx {
            subscriber: self.channel.subscriber().map_err(|_| NoSlots)?,
            losses: &self.losses,
        })
    }

    /// Items lost so far.
    ///
    /// With [`Overflow::DropOldest`] this counts per receiver, when the receiver
    /// next reads: one item missed by two receivers counts twice.
    pub fn lost(&self) -> u32 {
        self.losses.get()
    }
}

impl<M: RawMutex, T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize> Default
    for Broadcast<M, T, CAP, SUBS, PUBS>
{
    fn default() -> Self {
        Self::new()
    }
}

/// Sends into a [`Broadcast`].
pub struct BroadcastTx<
    'a,
    M: RawMutex,
    T: Clone,
    const CAP: usize,
    const SUBS: usize,
    const PUBS: usize,
> {
    publisher: Publisher<'a, M, T, CAP, SUBS, PUBS>,
    losses: &'a Losses<M>,
    overflow: Overflow,
}

opaque!([M: RawMutex, T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize] BroadcastTx<'_, M, T, CAP, SUBS, PUBS> as "BroadcastTx", overflow);

impl<M: RawMutex, T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize> Sink<T>
    for BroadcastTx<'_, M, T, CAP, SUBS, PUBS>
{
    async fn put(&mut self, item: T) {
        match self.overflow {
            Overflow::Block => self.publisher.publish(item).await,
            Overflow::DropNewest => {
                if self.publisher.try_publish(item).is_err() {
                    self.losses.add(1);
                }
            }
            // Receivers find out that they lagged, and count it, on their next read.
            Overflow::DropOldest => self.publisher.publish_immediate(item),
        }
    }
}

/// Receives from a [`Broadcast`].
pub struct BroadcastRx<
    'a,
    M: RawMutex,
    T: Clone,
    const CAP: usize,
    const SUBS: usize,
    const PUBS: usize,
> {
    subscriber: Subscriber<'a, M, T, CAP, SUBS, PUBS>,
    losses: &'a Losses<M>,
}

opaque!([M: RawMutex, T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize] BroadcastRx<'_, M, T, CAP, SUBS, PUBS> as "BroadcastRx");

impl<M: RawMutex, T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize> Source
    for BroadcastRx<'_, M, T, CAP, SUBS, PUBS>
{
    type Item = T;

    async fn next(&mut self) -> T {
        loop {
            match self.subscriber.next_message().await {
                WaitResult::Message(item) => return item,
                WaitResult::Lagged(missed) => self.losses.add(missed),
            }
        }
    }
}

/// A wave that holds only the newest value, for at most `SUBS` receivers.
///
/// Sending never waits. Overwriting an unread value is the point of this wave,
/// so it is not counted as a loss.
#[doc(alias = "watch")]
pub struct Latest<M: RawMutex, T: Clone, const SUBS: usize> {
    watch: Watch<M, T, SUBS>,
}

opaque!([M: RawMutex, T: Clone, const SUBS: usize] Latest<M, T, SUBS> as "Latest");

impl<M: RawMutex, T: Clone, const SUBS: usize> Latest<M, T, SUBS> {
    /// A wave with no value yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            watch: Watch::new(),
        }
    }

    /// Creates a sender. There is no limit on senders.
    pub fn tx(&self) -> LatestTx<'_, M, T, SUBS> {
        LatestTx(self.watch.sender())
    }

    /// Claims a receiver slot. It first yields the current value, if there is one.
    ///
    /// # Errors
    ///
    /// [`NoSlots`] if there are already `SUBS` receivers.
    pub fn rx(&self) -> Result<LatestRx<'_, M, T, SUBS>, NoSlots> {
        self.watch.receiver().map(LatestRx).ok_or(NoSlots)
    }
}

impl<M: RawMutex, T: Clone, const SUBS: usize> Default for Latest<M, T, SUBS> {
    fn default() -> Self {
        Self::new()
    }
}

/// Sends into a [`Latest`].
pub struct LatestTx<'a, M: RawMutex, T: Clone, const SUBS: usize>(watch::Sender<'a, M, T, SUBS>);

opaque!([M: RawMutex, T: Clone, const SUBS: usize] LatestTx<'_, M, T, SUBS> as "LatestTx");

impl<M: RawMutex, T: Clone, const SUBS: usize> Sink<T> for LatestTx<'_, M, T, SUBS> {
    async fn put(&mut self, item: T) {
        self.0.send(item);
    }
}

/// Receives from a [`Latest`].
pub struct LatestRx<'a, M: RawMutex, T: Clone, const SUBS: usize>(watch::Receiver<'a, M, T, SUBS>);

opaque!([M: RawMutex, T: Clone, const SUBS: usize] LatestRx<'_, M, T, SUBS> as "LatestRx");

impl<M: RawMutex, T: Clone, const SUBS: usize> Source for LatestRx<'_, M, T, SUBS> {
    type Item = T;

    async fn next(&mut self) -> T {
        self.0.changed().await
    }
}

/// A multi-producer, multi-consumer wave where each item goes to one receiver.
///
/// Holds up to `CAP` items. There is no limit on senders or receivers.
///
/// `WAITERS` is how many receivers can sleep at the same time while the wave is empty, and
/// how many senders while it is full. With more, it still works, but they keep waking each
/// other and the processor never rests.
#[doc(alias = "channel")]
#[doc(alias = "mpmc")]
pub struct Queue<M: RawMutex, T, const CAP: usize, const WAITERS: usize = 4> {
    inner: Mutex<M, RefCell<Inner<T, CAP, WAITERS>>>,
    losses: Losses<M>,
}

opaque!([M: RawMutex, T, const CAP: usize, const WAITERS: usize] Queue<M, T, CAP, WAITERS> as "Queue");

struct Inner<T, const CAP: usize, const WAITERS: usize> {
    items: Deque<T, CAP>,
    receivers: MultiWakerRegistration<WAITERS>,
    senders: MultiWakerRegistration<WAITERS>,
}

impl<T, const CAP: usize, const WAITERS: usize> Inner<T, CAP, WAITERS> {
    /// Hands the item back if there is no room.
    fn push(&mut self, item: T) -> Result<(), T> {
        self.items.push_back(item)?;
        self.receivers.wake();
        Ok(())
    }

    fn pop(&mut self) -> Option<T> {
        let item = self.items.pop_front()?;
        self.senders.wake();
        Some(item)
    }
}

impl<M: RawMutex, T, const CAP: usize, const WAITERS: usize> Queue<M, T, CAP, WAITERS> {
    /// An empty wave.
    #[must_use]
    pub const fn new() -> Self {
        const {
            assert!(CAP > 0, "a wave needs room for at least one item");
            assert!(WAITERS > 0, "someone has to be able to wait");
        };
        Self {
            inner: Mutex::new(RefCell::new(Inner {
                items: Deque::new(),
                receivers: MultiWakerRegistration::new(),
                senders: MultiWakerRegistration::new(),
            })),
            losses: Losses::new(),
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut Inner<T, CAP, WAITERS>) -> R) -> R {
        self.inner.lock(|inner| f(&mut inner.borrow_mut()))
    }

    /// Creates a sender.
    pub const fn tx(&self, overflow: Overflow) -> QueueTx<'_, M, T, CAP, WAITERS> {
        QueueTx {
            queue: self,
            overflow,
        }
    }

    /// Creates a receiver.
    pub const fn rx(&self) -> QueueRx<'_, M, T, CAP, WAITERS> {
        QueueRx { queue: self }
    }

    /// Items lost so far.
    pub fn lost(&self) -> u32 {
        self.losses.get()
    }
}

impl<M: RawMutex, T, const CAP: usize, const WAITERS: usize> Default for Queue<M, T, CAP, WAITERS> {
    fn default() -> Self {
        Self::new()
    }
}

/// Sends into a [`Queue`].
pub struct QueueTx<'a, M: RawMutex, T, const CAP: usize, const WAITERS: usize = 4> {
    queue: &'a Queue<M, T, CAP, WAITERS>,
    overflow: Overflow,
}

opaque!([M: RawMutex, T, const CAP: usize, const WAITERS: usize] QueueTx<'_, M, T, CAP, WAITERS> as "QueueTx", overflow);

impl<M: RawMutex, T, const CAP: usize, const WAITERS: usize> Sink<T>
    for QueueTx<'_, M, T, CAP, WAITERS>
{
    async fn put(&mut self, item: T) {
        let queue = self.queue;
        match self.overflow {
            Overflow::Block => {
                let mut item = Some(item);
                poll_fn(|cx| {
                    queue.with(|inner| {
                        let Some(sending) = item.take() else {
                            return Poll::Ready(());
                        };
                        match inner.push(sending) {
                            Ok(()) => Poll::Ready(()),
                            Err(back) => {
                                item = Some(back);
                                inner.senders.register(cx.waker());
                                Poll::Pending
                            }
                        }
                    })
                })
                .await;
            }
            Overflow::DropNewest => {
                if queue.with(|inner| inner.push(item)).is_err() {
                    queue.losses.add(1);
                }
            }
            Overflow::DropOldest => {
                let lost = queue.with(|inner| {
                    let lost = inner.items.is_full() && inner.pop().is_some();
                    // Cannot fail: there is room now, and nobody else can take it.
                    let _ = inner.push(item);
                    lost
                });
                queue.losses.add(lost.into());
            }
        }
    }
}

/// Receives from a [`Queue`].
pub struct QueueRx<'a, M: RawMutex, T, const CAP: usize, const WAITERS: usize = 4> {
    queue: &'a Queue<M, T, CAP, WAITERS>,
}

opaque!([M: RawMutex, T, const CAP: usize, const WAITERS: usize] QueueRx<'_, M, T, CAP, WAITERS> as "QueueRx");

impl<M: RawMutex, T, const CAP: usize, const WAITERS: usize> Source
    for QueueRx<'_, M, T, CAP, WAITERS>
{
    type Item = T;

    async fn next(&mut self) -> T {
        poll_fn(|cx| {
            self.queue.with(|inner| {
                if let Some(item) = inner.pop() {
                    Poll::Ready(item)
                } else {
                    inner.receivers.register(cx.waker());
                    Poll::Pending
                }
            })
        })
        .await
    }
}
