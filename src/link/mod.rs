//! Stream samples to a computer while the device runs.
//!
//! ```ignore
//! static LINK: Link<CriticalSectionRawMutex, 8_192> = Link::new(7); // firmware version 7
//!
//! // Send what a rider emits, next to its real output:
//! launch!(spawner, filter = Rider::new(
//!     RAW.rx().unwrap(),
//!     my_filter(),
//!     (SMOOTH.tx(Overflow::DropOldest).unwrap(), LINK.tx("smooth")),
//! ));
//!
//! // Any `embedded_io_async::Write` will do: USB, a serial port, a network socket.
//! loop {
//!     usb.wait_connection().await;
//!     LINK.run(&mut usb).await; // returns when the connection breaks
//! }
//! ```
//!
//! Then open it with the viewer in `view/`. Every channel describes its own name and type, so
//! the viewer needs to know nothing about your firmware.
//!
//! # It never holds up the device
//!
//! Sending puts a record into a buffer and returns. If the connection is too slow or not
//! there, the oldest records are dropped, and the other side is told how many.
//!
//! For large data such as images there is [`LinkTx::offer`]. It waits for room instead of
//! pushing out other records, but not forever.
//!
//! # The format
//!
//! It is the same in both directions, so that messages to the device can follow later. The
//! stream consists of frames. Each one is encoded with COBS and ends with a zero byte, so a
//! receiver that joins late or loses bytes finds the start of the next one. Inside:
//!
//! | Bytes | Meaning |
//! |---|---|
//! | 1 | format, currently 1 |
//! | 2 | sequence number, to notice missing frames |
//! | any | records |
//! | 4 | CRC-32 of everything before |
//!
//! A record is a channel (1 byte), a [codec](crate::codec) (1 byte), a size (2 bytes) and that
//! many bytes of data. Numbers have their lowest byte first. The data is a [`Sample`] in the
//! `postcard` format. If a codec is used, its original size comes first (2 bytes).
//!
//! Channel 255 carries messages about the stream itself. Receivers skip those that they do not
//! know, which leaves room for more kinds.

#[cfg(feature = "std")]
mod receiver;
#[cfg(feature = "std")]
mod value;

use core::{cell::RefCell, future::poll_fn, marker::PhantomData, task::Poll};

use embassy_futures::select::{Either, select};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::RawMutex},
    waitqueue::{MultiWakerRegistration, WakerRegistration},
};
use embassy_time::{Duration, Instant, TICK_HZ, Timer};
use embedded_io_async::Write;
use postcard_schema::{Schema, schema::NamedType};
use serde::Serialize;

use crate::{
    Sample, Sink,
    black_box::CHECKSUM,
    codec::{Codec, Plain},
    ring::{FRAME as RING_FRAME, Ring, frame},
};
#[cfg(feature = "std")]
pub use receiver::{Channel, Event, Receiver};
#[cfg(feature = "std")]
pub use value::Value;

const FORMAT: u8 = 1;
/// Format and sequence number.
const HEAD: usize = 3;
const CHECK: usize = 4;
/// Channel, codec and size.
const RECORD_HEAD: usize = 4;
/// The channel for messages about the stream.
const CONTROL: u8 = 255;
/// How often channels are described again, for receivers that join late.
const ANNOUNCE: Duration = Duration::from_secs(1);

/// Messages about the stream itself. New ones go at the end.
#[derive(Serialize)]
enum Control<'a> {
    /// The firmware's version, clock ticks per second, and the time since the start.
    Hello { version: u32, hz: u64, now: u64 },
    /// What a channel carries.
    Channel {
        channel: u8,
        name: &'a str,
        schema: &'static NamedType,
    },
    /// How many records were dropped since the start.
    Lost(u32),
}

#[derive(Clone, Copy)]
struct Announcement {
    name: &'static str,
    schema: &'static NamedType,
}

struct State<const BYTES: usize, const CHANNELS: usize> {
    ring: Ring<BYTES>,
    channels: heapless::Vec<Announcement, CHANNELS>,
    sender: WakerRegistration,
    /// Those who wait for room.
    waiting: MultiWakerRegistration<4>,
    lost: u32,
    sequence: u16,
}

/// A connection to a computer. See the [module docs](self).
///
/// - `BYTES` is the size of the buffer that bridges the time while the connection is busy.
/// - `FRAME` is the size of the largest frame. A single sample has to fit into one. Sending
///   takes this much from the stack, twice.
/// - `CHANNELS` is the largest number of channels.
pub struct Link<
    M: RawMutex,
    const BYTES: usize,
    const FRAME: usize = 512,
    const CHANNELS: usize = 16,
> {
    state: Mutex<M, RefCell<State<BYTES, CHANNELS>>>,
    version: u32,
}

impl<M: RawMutex, const BYTES: usize, const FRAME: usize, const CHANNELS: usize>
    Link<M, BYTES, FRAME, CHANNELS>
{
    /// The largest frame before COBS adds its part.
    const PLAIN: usize = FRAME - FRAME / 254 - 2;
    /// The largest data of a record.
    const DATA: usize = Self::PLAIN - HEAD - RECORD_HEAD - CHECK;

    /// A link without channels. `version` is up to you and should change with the firmware.
    pub const fn new(version: u32) -> Self {
        const {
            assert!(FRAME >= 64, "a frame needs some room");
            assert!(FRAME <= 32_768, "a frame must be smaller than 32 KB");
            assert!(BYTES >= FRAME, "the buffer must fit a frame");
            assert!(CHANNELS < CONTROL as usize, "too many channels");
        };
        Self {
            state: Mutex::new(RefCell::new(State {
                ring: Ring::new(),
                channels: heapless::Vec::new(),
                sender: WakerRegistration::new(),
                waiting: MultiWakerRegistration::new(),
                lost: 0,
                sequence: 0,
            })),
            version,
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut State<BYTES, CHANNELS>) -> R) -> R {
        self.state.lock(|state| f(&mut state.borrow_mut()))
    }

    /// Opens a channel for samples of `T`.
    ///
    /// `T` needs `Serialize` from `serde` and `Schema` from `postcard-schema`, both of which can
    /// be derived. `Schema` does not know `usize`, so use a `u32` in your types.
    ///
    /// # Panics
    ///
    /// If there are more channels than `CHANNELS`, or if the description of the type does not
    /// fit into a frame.
    pub fn tx<T: Serialize + Schema>(
        &self,
        name: &'static str,
    ) -> LinkTx<'_, T, Plain, M, BYTES, FRAME, CHANNELS> {
        let schema = T::SCHEMA;
        let channel = self.with(|state| {
            let channel = state.channels.len() as u8;
            let added = state.channels.push(Announcement { name, schema });
            added.is_ok().then_some(channel)
        });
        let channel = channel.expect("more channels than this `Link` has");
        let description = Control::Channel {
            channel,
            name,
            schema,
        };
        assert!(
            postcard::to_slice(&description, &mut [0; FRAME][..Self::DATA]).is_ok(),
            "the type is too complex to be described in one frame"
        );
        LinkTx {
            link: self,
            channel,
            codec: Plain,
            item: PhantomData,
        }
    }

    /// Records that were dropped because the connection could not keep up, or because they did
    /// not fit into a frame.
    pub fn lost(&self) -> u32 {
        self.with(|state| state.lost)
    }

    fn lose(&self, records: u32) {
        self.with(|state| state.lost = state.lost.saturating_add(records));
    }

    /// Puts a record into the buffer.
    fn send(&self, channel: u8, item: &impl Serialize, codec: &impl Codec) {
        // In the buffer, a record starts with its codec.
        let mut buffer = [0; FRAME];
        let size = postcard::to_slice(item, &mut buffer[1..=Self::DATA]).map(|data| data.len());
        let Ok(size) = size else {
            self.lose(1);
            return;
        };
        let mut packed = [0; FRAME];
        let mut record = &buffer[..=size];
        if codec.id() != 0 {
            let [id, a, b, to @ ..] = &mut packed[..=size] else {
                return;
            };
            // Only worth it if it saves something, including the two bytes for the size.
            if let Some(n) = codec
                .encode(&buffer[1..=size], to)
                .filter(|n| *n <= to.len())
            {
                *id = codec.id();
                [*a, *b] = (size as u16).to_le_bytes();
                record = &packed[..3 + n];
            }
        }
        self.with(|state| {
            while state.ring.length + RING_FRAME + record.len() > BYTES {
                state.ring.drop_oldest();
                state.lost = state.lost.saturating_add(1);
            }
            if let Some(head) = frame(channel, 0, record.len()) {
                state.ring.push(head, record);
            }
            state.sender.wake();
        });
    }

    /// Sends everything to `out` until that fails, and returns the error.
    ///
    /// Call it again after reconnecting. Only one task may run it at a time.
    pub async fn run<W: Write>(&self, mut out: W) -> W::Error {
        loop {
            if let Err(error) = self.announce(&mut out).await {
                return error;
            }
            let next = Instant::now() + ANNOUNCE;
            while Instant::now() < next {
                let mut plain = [0; FRAME];
                let mut size = HEAD;
                let mut records = 0;
                self.with(|state| {
                    while let Some((channel, length)) = state.ring.oldest() {
                        // The codec is part of the record, but not of its size.
                        let record = &mut plain[size..];
                        if size + RECORD_HEAD + length - 1 + CHECK > Self::PLAIN {
                            break;
                        }
                        let [a, b] = (length as u16 - 1).to_le_bytes();
                        state.ring.read(RING_FRAME, &mut record[1..2]);
                        (record[0], record[2], record[3]) = (channel, a, b);
                        state.ring.read(RING_FRAME + 1, &mut record[4..3 + length]);
                        state.ring.drop_oldest();
                        size += RECORD_HEAD + length - 1;
                        records += 1;
                    }
                    if records > 0 {
                        state.waiting.wake();
                    }
                });
                if size == HEAD {
                    select(self.something_to_send(), Timer::at(next)).await;
                    continue;
                }
                if let Err(error) = self.write(&mut out, &mut plain, size).await {
                    self.lose(records);
                    return error;
                }
            }
        }
    }

    /// Waits until a record of any size fits and a quarter of the buffer is still left for
    /// others.
    async fn room(&self) {
        poll_fn(|cx| {
            self.with(|state| {
                let full = state.ring.length + RING_FRAME + FRAME + BYTES / 4;
                if state.ring.length == 0 || full <= BYTES {
                    Poll::Ready(())
                } else {
                    state.waiting.register(cx.waker());
                    Poll::Pending
                }
            })
        })
        .await;
    }

    async fn something_to_send(&self) {
        poll_fn(|cx| {
            self.with(|state| {
                state.sender.register(cx.waker());
                if state.ring.length > 0 {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
        })
        .await;
    }

    /// Describes the stream and all channels.
    async fn announce<W: Write>(&self, out: &mut W) -> Result<(), W::Error> {
        let hello = Control::Hello {
            version: self.version,
            hz: TICK_HZ,
            now: Instant::now().as_ticks(),
        };
        self.control(out, &hello).await?;
        self.control(out, &Control::Lost(self.lost())).await?;
        for channel in 0..CHANNELS {
            let Some(Announcement { name, schema }) =
                self.with(|state| state.channels.get(channel).copied())
            else {
                break;
            };
            let description = Control::Channel {
                channel: channel as u8,
                name,
                schema,
            };
            self.control(out, &description).await?;
        }
        Ok(())
    }

    async fn control<W: Write>(&self, out: &mut W, message: &Control<'_>) -> Result<(), W::Error> {
        let mut plain = [0; FRAME];
        let start = HEAD + RECORD_HEAD;
        // `tx` made sure that descriptions fit, and the others are small.
        let data = postcard::to_slice(message, &mut plain[start..start + Self::DATA]);
        let size = data.map_or(0, |data| data.len());
        let [a, b] = (size as u16).to_le_bytes();
        plain[HEAD..start].copy_from_slice(&[CONTROL, 0, a, b]);
        self.write(out, &mut plain, start + size).await
    }

    /// Completes a frame of `size` bytes and writes it.
    async fn write<W: Write>(
        &self,
        out: &mut W,
        plain: &mut [u8; FRAME],
        size: usize,
    ) -> Result<(), W::Error> {
        let sequence = self.with(|state| {
            state.sequence = state.sequence.wrapping_add(1);
            state.sequence
        });
        let [a, b] = sequence.to_le_bytes();
        plain[..HEAD].copy_from_slice(&[FORMAT, a, b]);
        let sum = CHECKSUM.checksum(&plain[..size]).to_le_bytes();
        plain[size..size + CHECK].copy_from_slice(&sum);

        // `PLAIN` leaves room for what COBS adds and for the zero at the end.
        let mut encoded = [0; FRAME];
        let length = cobs::encode(&plain[..size + CHECK], &mut encoded);
        encoded[length] = 0;
        out.write_all(&encoded[..=length]).await?;
        out.flush().await
    }
}

/// Sends samples through a [`Link`]. Made by [`Link::tx`].
///
/// It never waits, so it can stand next to a rider's real output.
pub struct LinkTx<
    'a,
    T,
    C,
    M: RawMutex,
    const BYTES: usize,
    const FRAME: usize,
    const CHANNELS: usize,
> {
    link: &'a Link<M, BYTES, FRAME, CHANNELS>,
    channel: u8,
    codec: C,
    // So that a channel for `Strip<'static>` also takes shorter ones.
    item: PhantomData<fn() -> T>,
}

impl<'a, T, C, M: RawMutex, const BYTES: usize, const FRAME: usize, const CHANNELS: usize>
    LinkTx<'a, T, C, M, BYTES, FRAME, CHANNELS>
{
    /// Compresses this channel. Samples that would not get smaller are sent as they are.
    pub fn with<D: Codec>(self, codec: D) -> LinkTx<'a, T, D, M, BYTES, FRAME, CHANNELS> {
        LinkTx {
            link: self.link,
            channel: self.channel,
            codec,
            item: PhantomData,
        }
    }

    /// Sends one sample without waiting.
    pub fn send(&self, sample: &Sample<T>)
    where
        T: Serialize,
        C: Codec,
    {
        self.link.send(self.channel, sample, &self.codec);
    }

    /// Sends one sample as soon as there is room, without pushing out what others have sent.
    ///
    /// Returns `false` if there is no room for as long as `patience`. The sample is then
    /// dropped and counts as [lost](Link::lost).
    pub async fn offer(&self, sample: &Sample<T>, patience: Duration) -> bool
    where
        T: Serialize,
        C: Codec,
    {
        let room = matches!(
            select(self.link.room(), Timer::after(patience)).await,
            Either::First(())
        );
        if room {
            self.send(sample);
        } else {
            self.link.lose(1);
        }
        room
    }

    /// The most bytes that a sample can have, including its timestamp.
    pub const fn most(&self) -> usize {
        Link::<M, BYTES, FRAME, CHANNELS>::DATA
    }
}

impl<T, C, M, const BYTES: usize, const FRAME: usize, const CHANNELS: usize> Sink<Sample<T>>
    for LinkTx<'_, T, C, M, BYTES, FRAME, CHANNELS>
where
    T: Serialize,
    C: Codec,
    M: RawMutex,
{
    async fn put(&mut self, sample: Sample<T>) {
        self.send(&sample);
    }
}
