//! Waves: the channels that carry items between riders.
//!
//! | Wave | Who receives an item | Use it for |
//! |---|---|---|
//! | [`Broadcast`] | every receiver | samples that several riders need |
//! | [`Latest`] | every receiver, newest value only | state, where old values are useless |
//! | [`Queue`] | exactly one receiver (MPMC) | sharing out work, or a private link |
//!
//! They normally live in a `static`:
//!
//! ```
//! use surf::{Pass, Rider, Sample, wave::{Broadcast, Overflow}};
//!
//! // Room for 8 samples and 2 receivers. If one of them is too slow, it misses the oldest.
//! static RAW: Broadcast<Sample<f32>, 8, 2> = Broadcast::new(Overflow::DropOldest);
//! static COPY: Broadcast<Sample<f32>, 8, 1> = Broadcast::new(Overflow::Block);
//!
//! let rider = Rider::new(RAW.rx(), Pass, COPY.tx());
//! ```
//!
//! `tx` and `rx` are for the start of a program. They panic if a wave has no more room for
//! senders or receivers, so you notice it the first time it runs. If they come and go later, use
//! `try_tx` and `try_rx`.
//!
//! # Interrupts and executors
//!
//! Riders can sit in different executors or interrupts, because waves protect themselves with
//! a critical section. That is what `M` at the end of their types stands for. If everything runs
//! on one executor, an Embassy mutex such as `ThreadModeRawMutex` there never blocks
//! interrupts.

use core::{
    cell::{Cell, RefCell},
    future::poll_fn,
    task::Poll,
};

use embassy_sync::{
    blocking_mutex::{
        Mutex,
        raw::{CriticalSectionRawMutex, RawMutex},
    },
    pubsub::{PubSubChannel, Publisher, Subscriber, WaitResult},
    waitqueue::MultiWakerRegistration,
    watch::{self, Watch},
};
use heapless::Deque;

use crate::opaque::opaque;
use crate::{Sink, Source};

/// What happens when something is sent to a wave that is full.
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
    T: Clone,
    const CAP: usize,
    const SUBS: usize,
    const PUBS: usize = 1,
    M: RawMutex = CriticalSectionRawMutex,
> {
    channel: PubSubChannel<M, T, CAP, SUBS, PUBS>,
    losses: Losses<M>,
    overflow: Overflow,
}

opaque!([T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize, M: RawMutex] Broadcast<T, CAP, SUBS, PUBS, M> as "Broadcast", overflow);

impl<T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize, M: RawMutex>
    Broadcast<T, CAP, SUBS, PUBS, M>
{
    /// An empty wave. `overflow` says what happens if a receiver is too slow.
    #[must_use]
    pub const fn new(overflow: Overflow) -> Self {
        const { assert!(CAP > 0, "a wave needs room for at least one item") };
        Self {
            channel: PubSubChannel::new(),
            losses: Losses::new(),
            overflow,
        }
    }

    /// Creates a sender.
    ///
    /// # Panics
    ///
    /// If there are already `PUBS` senders.
    #[track_caller]
    pub fn tx(&self) -> BroadcastTx<'_, T, CAP, SUBS, PUBS, M> {
        let Ok(tx) = self.try_tx() else {
            panic!("this `Broadcast` has room for {PUBS} sender(s). Raise its `PUBS`");
        };
        tx
    }

    /// Creates a receiver.
    ///
    /// # Panics
    ///
    /// If there are already `SUBS` receivers.
    #[track_caller]
    pub fn rx(&self) -> BroadcastRx<'_, T, CAP, SUBS, PUBS, M> {
        let Ok(rx) = self.try_rx() else {
            panic!("this `Broadcast` has room for {SUBS} receiver(s). Raise its `SUBS`");
        };
        rx
    }

    /// Creates a sender if there is room for one. Dropping it makes room again.
    ///
    /// # Errors
    ///
    /// [`NoSlots`] if there are already `PUBS` senders.
    pub fn try_tx(&self) -> Result<BroadcastTx<'_, T, CAP, SUBS, PUBS, M>, NoSlots> {
        Ok(BroadcastTx {
            publisher: self.channel.publisher().map_err(|_| NoSlots)?,
            losses: &self.losses,
            overflow: self.overflow,
        })
    }

    /// Creates a receiver if there is room for one. Dropping it makes room again.
    ///
    /// # Errors
    ///
    /// [`NoSlots`] if there are already `SUBS` receivers.
    pub fn try_rx(&self) -> Result<BroadcastRx<'_, T, CAP, SUBS, PUBS, M>, NoSlots> {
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

/// Sends into a [`Broadcast`].
pub struct BroadcastTx<
    'a,
    T: Clone,
    const CAP: usize,
    const SUBS: usize,
    const PUBS: usize,
    M: RawMutex = CriticalSectionRawMutex,
> {
    publisher: Publisher<'a, M, T, CAP, SUBS, PUBS>,
    losses: &'a Losses<M>,
    overflow: Overflow,
}

opaque!([T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize, M: RawMutex] BroadcastTx<'_, T, CAP, SUBS, PUBS, M> as "BroadcastTx", overflow);

impl<T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize, M: RawMutex> Sink<T>
    for BroadcastTx<'_, T, CAP, SUBS, PUBS, M>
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
    T: Clone,
    const CAP: usize,
    const SUBS: usize,
    const PUBS: usize,
    M: RawMutex = CriticalSectionRawMutex,
> {
    subscriber: Subscriber<'a, M, T, CAP, SUBS, PUBS>,
    losses: &'a Losses<M>,
}

opaque!([T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize, M: RawMutex] BroadcastRx<'_, T, CAP, SUBS, PUBS, M> as "BroadcastRx");

impl<T: Clone, const CAP: usize, const SUBS: usize, const PUBS: usize, M: RawMutex> Source
    for BroadcastRx<'_, T, CAP, SUBS, PUBS, M>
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
pub struct Latest<T: Clone, const SUBS: usize, M: RawMutex = CriticalSectionRawMutex> {
    watch: Watch<M, T, SUBS>,
}

opaque!([T: Clone, const SUBS: usize, M: RawMutex] Latest<T, SUBS, M> as "Latest");

impl<T: Clone, const SUBS: usize, M: RawMutex> Latest<T, SUBS, M> {
    /// A wave with no value yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            watch: Watch::new(),
        }
    }

    /// Creates a sender. There is no limit on senders.
    pub fn tx(&self) -> LatestTx<'_, T, SUBS, M> {
        LatestTx(self.watch.sender())
    }

    /// Creates a receiver. It first yields the current value, if there is one.
    ///
    /// # Panics
    ///
    /// If there are already `SUBS` receivers.
    #[track_caller]
    pub fn rx(&self) -> LatestRx<'_, T, SUBS, M> {
        let Ok(rx) = self.try_rx() else {
            panic!("this `Latest` has room for {SUBS} receiver(s). Raise its `SUBS`");
        };
        rx
    }

    /// Like [`rx`](Self::rx), if there is room for one. Dropping it makes room again.
    ///
    /// # Errors
    ///
    /// [`NoSlots`] if there are already `SUBS` receivers.
    pub fn try_rx(&self) -> Result<LatestRx<'_, T, SUBS, M>, NoSlots> {
        self.watch.receiver().map(LatestRx).ok_or(NoSlots)
    }
}

impl<T: Clone, const SUBS: usize, M: RawMutex> Default for Latest<T, SUBS, M> {
    fn default() -> Self {
        Self::new()
    }
}

/// Sends into a [`Latest`].
pub struct LatestTx<'a, T: Clone, const SUBS: usize, M: RawMutex = CriticalSectionRawMutex>(
    watch::Sender<'a, M, T, SUBS>,
);

opaque!([T: Clone, const SUBS: usize, M: RawMutex] LatestTx<'_, T, SUBS, M> as "LatestTx");

impl<T: Clone, const SUBS: usize, M: RawMutex> Sink<T> for LatestTx<'_, T, SUBS, M> {
    async fn put(&mut self, item: T) {
        self.0.send(item);
    }
}

/// Receives from a [`Latest`].
pub struct LatestRx<'a, T: Clone, const SUBS: usize, M: RawMutex = CriticalSectionRawMutex>(
    watch::Receiver<'a, M, T, SUBS>,
);

opaque!([T: Clone, const SUBS: usize, M: RawMutex] LatestRx<'_, T, SUBS, M> as "LatestRx");

impl<T: Clone, const SUBS: usize, M: RawMutex> Source for LatestRx<'_, T, SUBS, M> {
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
pub struct Queue<
    T,
    const CAP: usize,
    const WAITERS: usize = 4,
    M: RawMutex = CriticalSectionRawMutex,
> {
    inner: Mutex<M, RefCell<Inner<T, CAP, WAITERS>>>,
    losses: Losses<M>,
    overflow: Overflow,
}

opaque!([T, const CAP: usize, const WAITERS: usize, M: RawMutex] Queue<T, CAP, WAITERS, M> as "Queue", overflow);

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

impl<T, const CAP: usize, const WAITERS: usize, M: RawMutex> Queue<T, CAP, WAITERS, M> {
    /// An empty wave. `overflow` says what happens if the receivers are too slow.
    #[must_use]
    pub const fn new(overflow: Overflow) -> Self {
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
            overflow,
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut Inner<T, CAP, WAITERS>) -> R) -> R {
        self.inner.lock(|inner| f(&mut inner.borrow_mut()))
    }

    /// Creates a sender.
    pub const fn tx(&self) -> QueueTx<'_, T, CAP, WAITERS, M> {
        QueueTx { queue: self }
    }

    /// Creates a receiver.
    pub const fn rx(&self) -> QueueRx<'_, T, CAP, WAITERS, M> {
        QueueRx { queue: self }
    }

    /// Items lost so far.
    pub fn lost(&self) -> u32 {
        self.losses.get()
    }
}

/// Sends into a [`Queue`].
pub struct QueueTx<
    'a,
    T,
    const CAP: usize,
    const WAITERS: usize = 4,
    M: RawMutex = CriticalSectionRawMutex,
> {
    queue: &'a Queue<T, CAP, WAITERS, M>,
}

opaque!([T, const CAP: usize, const WAITERS: usize, M: RawMutex] QueueTx<'_, T, CAP, WAITERS, M> as "QueueTx");

impl<T, const CAP: usize, const WAITERS: usize, M: RawMutex> Sink<T>
    for QueueTx<'_, T, CAP, WAITERS, M>
{
    async fn put(&mut self, item: T) {
        let queue = self.queue;
        match queue.overflow {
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
pub struct QueueRx<
    'a,
    T,
    const CAP: usize,
    const WAITERS: usize = 4,
    M: RawMutex = CriticalSectionRawMutex,
> {
    queue: &'a Queue<T, CAP, WAITERS, M>,
}

opaque!([T, const CAP: usize, const WAITERS: usize, M: RawMutex] QueueRx<'_, T, CAP, WAITERS, M> as "QueueRx");

impl<T, const CAP: usize, const WAITERS: usize, M: RawMutex> Source
    for QueueRx<'_, T, CAP, WAITERS, M>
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
