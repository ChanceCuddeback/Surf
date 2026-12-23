//! Values that hold until they change, for everyone who listens.

use core::cell::RefCell;

use embassy_sync::blocking_mutex::{
    Mutex,
    raw::{CriticalSectionRawMutex, RawMutex},
};
use embassy_time::Instant;
use serde::Serialize;

use super::{Control, Outlet};
use crate::opaque::opaque;
use crate::{Sample, Sink, codec::Plain};

/// Something that stays true until it changes, such as whether a motor runs.
///
/// Every change is sent at once, like the samples of a [`LinkTx`](super::LinkTx). The
/// [`Link`](super::Link) also repeats the newest value about once per second, with the time
/// since when it holds. So a computer that connects late knows it within a second, and so does
/// one that has missed a change.
///
/// ```no_run
/// # use surf::link::{Link, State};
/// # static LINK: Link<8_192> = Link::new(7);
/// static RUNS: State<bool> = State::new(false);
///
/// LINK.show("motor", &RUNS); // once, at the start
/// RUNS.set(true);            // from anywhere
/// ```
///
/// It is also a [`Sink`], so it can be the output of a rider, alone or next to another one.
///
/// Time must not go backwards: a value with an older timestamp than the one before may not be
/// repeated correctly.
pub struct State<T, M: RawMutex = CriticalSectionRawMutex> {
    inner: Mutex<M, RefCell<Inner<T>>>,
}

opaque!([T, M: RawMutex] State<T, M> as "State");

struct Inner<T> {
    current: Sample<T>,
    /// Where to send changes, once it is known.
    exit: Option<Exit>,
}

#[derive(Clone, Copy)]
struct Exit {
    link: &'static dyn Outlet,
    channel: u8,
}

impl<T, M: RawMutex> State<T, M> {
    /// `value` holds from the start of the device.
    pub const fn new(value: T) -> Self {
        Self {
            inner: Mutex::new(RefCell::new(Inner {
                current: Sample::new(Instant::MIN, value),
                exit: None,
            })),
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut Inner<T>) -> R) -> R {
        self.inner.lock(|inner| f(&mut inner.borrow_mut()))
    }

    /// The newest value, and since when it holds.
    pub fn get(&self) -> Sample<T>
    where
        T: Clone,
    {
        self.with(|inner| inner.current.clone())
    }

    /// Sets a value that holds from now on. Never waits, and works from interrupts.
    pub fn set(&self, value: T)
    where
        T: Clone + Serialize,
    {
        self.update(&Sample::new(Instant::now(), value));
    }

    /// Like [`set`](Self::set), with the time from which on the value holds.
    pub fn update(&self, sample: &Sample<T>)
    where
        T: Clone + Serialize,
    {
        let exit = self.with(|inner| {
            inner.current = sample.clone();
            inner.exit
        });
        if let Some(Exit { link, channel }) = exit {
            let mut write = |to: &mut [u8]| written(postcard::to_slice(sample, to));
            link.record(channel, &Plain, &mut write);
        }
    }

    pub(super) fn connect(&self, link: &'static dyn Outlet, channel: u8) {
        self.with(|inner| inner.exit = Some(Exit { link, channel }));
    }
}

impl<T: Clone + Serialize, M: RawMutex> Sink<Sample<T>> for &State<T, M> {
    async fn put(&mut self, sample: Sample<T>) {
        self.update(&sample);
    }
}

/// A [`State`], whatever its type is.
pub(super) trait Repeat: Sync {
    /// Writes the newest value, for those who do not know it. Returns the size.
    fn repeat(&self, channel: u8, to: &mut [u8]) -> Option<usize>;
}

impl<T: Clone + Serialize + Send, M: RawMutex + Sync> Repeat for State<T, M> {
    fn repeat(&self, channel: u8, to: &mut [u8]) -> Option<usize> {
        with_head(&Control::State { channel }, &self.get(), to)
    }
}

/// Writes `head` and `value` one after the other. Returns the size of both.
pub(super) fn with_head(
    head: &Control<'_>,
    value: &impl Serialize,
    to: &mut [u8],
) -> Option<usize> {
    let head = written(postcard::to_slice(head, to))?;
    Some(head + written(postcard::to_slice(value, &mut to[head..]))?)
}

fn written(result: postcard::Result<&mut [u8]>) -> Option<usize> {
    result.ok().map(|data| data.len())
}
