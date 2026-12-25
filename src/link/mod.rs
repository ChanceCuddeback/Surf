//! Stream samples to a computer while the device runs.
//!
//! ```no_run
//! # use embedded_io_async::Write;
//! # use surf::{
//! #     Rider, Sample, launch, link::Link, ops::LowPass, wave::{Broadcast, Overflow},
//! # };
//! # type Wave = Broadcast<Sample<f32>, 16, 1>;
//! # static RAW: Wave = Wave::new(Overflow::DropOldest);
//! # static SMOOTH: Wave = Wave::new(Overflow::DropOldest);
//! # const fn my_filter() -> LowPass<f32> { todo!() }
//! # struct Usb;
//! # impl Usb { async fn wait_connection(&mut self) {} }
//! # impl embedded_io_async::ErrorType for Usb { type Error = core::convert::Infallible; }
//! # impl Write for Usb {
//! #     async fn write(&mut self, bytes: &[u8]) -> Result<usize, Self::Error> { Ok(bytes.len()) }
//! #     async fn flush(&mut self) -> Result<(), Self::Error> { Ok(()) }
//! # }
//! static LINK: Link<8_192> = Link::new(7); // firmware version 7
//!
//! // Send what a rider emits, next to its real output:
//! # fn start(spawner: embassy_executor::Spawner) {
//! launch!(spawner, filter = Rider::new(
//!     RAW.rx(),
//!     my_filter(),
//!     (SMOOTH.tx(), LINK.tx("smooth")),
//! ));
//!
//! # }
//! # async fn stream(mut usb: Usb) {
//! // Any `embedded_io_async::Write` will do: USB, a serial port, a network socket.
//! loop {
//!     usb.wait_connection().await;
//!     LINK.run(&mut usb).await; // returns when the connection breaks
//! }
//! # }
//! ```
//!
//! In a program on a computer, `surf::port` has the connections. That needs the `std` feature.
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
//! # What holds until it changes
//!
//! A sample is sent once, so whoever connects later has missed it. For something like "the motor
//! runs", use a [`State`] and [`Link::show`]. It is sent when it changes and then repeated about
//! once per second, with the time since when it holds. The values of [`Setting`]s are reported in
//! the same way. Repeats take part of the connection, so keep states small.
//!
//! The receiver tells repeats from news: a change yields one event, however often it is repeated.
//!
//! # Messages to the device
//!
//! A computer can change a [`Setting`] or give [`Commands`]. Both arrive as a source for a
//! rider. The computer sends them with the viewer, or with a program that uses `Client`. That needs
//! the `std` feature.
//!
//! ```no_run
//! # use embedded_io_async::{Read, Write};
//! # use surf::{Pass, Rider, Sample, Sink, launch, link::{Commands, Link, Order}, postcard_schema::Schema, serde::Deserialize};
//! # static LINK: Link<8_192> = Link::new(7);
//! # #[derive(serde::Deserialize, Schema)]
//! # enum Valve { Open, Closed }
//! # struct Pins;
//! # impl Sink<Sample<Order<Valve>>> for Pins { async fn put(&mut self, _: Sample<Order<Valve>>) {} }
//! static VALVE: Commands<Valve> = Commands::new();
//!
//! # fn start(spawner: embassy_executor::Spawner, pins: Pins) {
//! launch!(spawner, valve[pins: Pins] = Rider::new(LINK.rx("valve", &VALVE), Pass, pins));
//! # }
//! # async fn connect(mut usb_tx: impl Write, mut usb_rx: impl Read) {
//! LINK.connect(&mut usb_tx, &mut usb_rx).await; // both directions
//! # }
//! ```
//!
//! They are not encrypted, and anyone who can connect can send them.
//!
//! # The format
//!
//! It is the same in both directions. The stream consists of frames. Each one is encoded with COBS
//! and ends with a zero byte, so a receiver that joins late or loses bytes finds the start of the
//! next one. Inside:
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
mod client;
mod inbox;
#[cfg(feature = "std")]
mod receiver;
#[cfg(feature = "std")]
mod remote;
#[cfg(feature = "std")]
mod shape;
mod state;
#[cfg(feature = "std")]
mod value;

use core::{
    cell::RefCell,
    future::poll_fn,
    marker::PhantomData,
    task::{Context, Poll, Waker},
};

use embassy_futures::select::{Either, select};
use embassy_sync::{
    blocking_mutex::{
        Mutex,
        raw::{CriticalSectionRawMutex, RawMutex},
    },
    waitqueue::{MultiWakerRegistration, WakerRegistration},
};
use embassy_time::{Duration, Instant, TICK_HZ, Timer};
use embedded_io_async::{Read, Write};
use postcard_schema::{Schema, schema::NamedType};
use serde::{Deserialize, Serialize};

use crate::opaque::opaque;
use crate::{
    Sample, Sink,
    black_box::CHECKSUM,
    codec::{Codec, Plain},
    def::{self, Definition},
    narrow,
    ring::{FRAME as RING_FRAME, Ring, frame},
};
#[cfg(feature = "std")]
pub use client::{Client, ClientError};
use inbox::Envelope;
pub use inbox::{Commands, Defined, Inbox, InputKind, Order, Outcome, Setting, Ticket};
#[cfg(feature = "std")]
pub use receiver::{Channel, Event, Input, Receiver};
#[cfg(feature = "std")]
pub use remote::{
    Answer, Difference, Mismatch, Reading, Receipt, Refusal, Remote, Reply, SendError,
};
use state::Repeat;
pub use state::State;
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
    /// What an input answers. It comes before the input itself.
    Answers {
        input: u8,
        schema: &'static NamedType,
    },
    /// What an input takes.
    Input {
        input: u8,
        name: &'a str,
        kind: InputKind,
        schema: &'static NamedType,
    },
    /// A computer may send messages, with this `since` and in frames of up to `room` bytes.
    Welcome {
        client: u32,
        since: u64,
        now: u64,
        room: u32,
    },
    /// What became of a message. The answer comes behind it.
    Answer {
        client: u32,
        input: u8,
        number: u32,
        outcome: Outcome,
    },
    /// That was everything: so many channels and inputs.
    Described { channels: u8, inputs: u8 },
    /// The newest value of a channel that holds until it changes. The sample comes behind it.
    State { channel: u8 },
    /// The value of a setting. The sample comes behind it.
    Setting { input: u8 },
}

/// Messages to the device about the stream itself. New ones go at the end.
#[derive(Serialize, Deserialize)]
enum Request {
    /// Asks to be allowed to send. `client` is picked at random.
    Join { client: u32 },
}

// Programs read from the port in one thread and draw in another.
#[cfg(feature = "std")]
const _: () = {
    const fn can_move_to_another_thread<T: Send>() {}
    can_move_to_another_thread::<Receiver>();
    can_move_to_another_thread::<Remote>();
};

/// How many computers can send messages at the same time.
const CLIENTS: usize = 4;

/// A computer that has joined.
#[derive(Clone, Copy)]
struct Guest {
    id: u32,
    /// When it joined. After a restart of the device this is different, so that nothing from
    /// before is accepted.
    since: u64,
    /// When it was last heard.
    heard: Instant,
}

/// Something to tell a computer right away.
#[derive(Clone, Copy)]
enum Note {
    Welcome {
        client: u32,
        since: u64,
    },
    Outcome {
        client: u32,
        input: u8,
        number: u32,
        outcome: Outcome,
    },
}

#[derive(Clone, Copy)]
struct Entrance {
    name: &'static str,
    inbox: &'static dyn Inbox,
}

#[derive(Clone, Copy)]
struct Announcement {
    name: &'static str,
    schema: &'static NamedType,
    /// Only if it is a state.
    state: Option<&'static dyn Repeat>,
}

struct Buffers<const BYTES: usize, const CHANNELS: usize> {
    ring: Ring<BYTES>,
    channels: heapless::Vec<Announcement, CHANNELS>,
    sender: WakerRegistration,
    /// Those who wait for room.
    waiting: MultiWakerRegistration<4>,
    lost: u32,
    sequence: u16,
    inputs: heapless::Vec<Entrance, CHANNELS>,
    clients: heapless::Vec<Guest, CLIENTS>,
    /// If it is full, the computers have to ask again.
    notes: heapless::Deque<Note, 8>,
    /// The longest frame that can be received.
    room: u32,
}

impl<const BYTES: usize, const CHANNELS: usize> Buffers<BYTES, CHANNELS> {
    fn note(&mut self, note: Note) {
        // If there is no room, the computer gets no reply and asks again.
        let _ = self.notes.push_back(note);
        self.sender.wake();
    }

    const fn lose(&mut self, records: u32) {
        self.lost = self.lost.saturating_add(records);
    }
}

/// A connection to a computer. See the [module docs](self).
///
/// - `BYTES` is the size of the buffer that bridges the time while the connection is busy.
/// - `FRAME` is the size of the largest frame. A single sample has to fit into one. Sending
///   takes this much from the stack, twice.
/// - `CHANNELS` is the largest number of channels.
/// - `M` protects it. The default suits interrupts and several executors.
///   `NoopRawMutex` does not work for sending, because it cannot be shared.
pub struct Link<
    const BYTES: usize,
    const FRAME: usize = 512,
    const CHANNELS: usize = 16,
    M: RawMutex = CriticalSectionRawMutex,
> {
    state: Mutex<M, RefCell<Buffers<BYTES, CHANNELS>>>,
    version: u32,
}

opaque!([const BYTES: usize, const FRAME: usize, const CHANNELS: usize, M: RawMutex] Link<BYTES, FRAME, CHANNELS, M> as "Link", version);

impl<const BYTES: usize, const FRAME: usize, const CHANNELS: usize, M: RawMutex>
    Link<BYTES, FRAME, CHANNELS, M>
{
    /// The largest frame before COBS adds its part.
    const PLAIN: usize = FRAME - FRAME / 254 - 2;
    /// The largest data of a record.
    const DATA: usize = Self::PLAIN - HEAD - RECORD_HEAD - CHECK;

    /// A link without channels. `version` is up to you and should change with the firmware.
    #[must_use]
    pub const fn new(version: u32) -> Self {
        const {
            assert!(FRAME >= 64, "a frame needs some room");
            assert!(FRAME <= 32_768, "a frame must be smaller than 32 KB");
            assert!(BYTES >= FRAME, "the buffer must fit a frame");
            assert!(CHANNELS < CONTROL as usize, "too many channels");
        };
        Self {
            state: Mutex::new(RefCell::new(Buffers {
                ring: Ring::new(),
                channels: heapless::Vec::new(),
                sender: WakerRegistration::new(),
                waiting: MultiWakerRegistration::new(),
                lost: 0,
                sequence: 0,
                inputs: heapless::Vec::new(),
                clients: heapless::Vec::new(),
                notes: heapless::Deque::new(),
                room: 0,
            })),
            version,
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut Buffers<BYTES, CHANNELS>) -> R) -> R {
        self.state.lock(|state| f(&mut state.borrow_mut()))
    }

    /// Opens a channel for samples of `T`. `definition` comes from
    /// [`messages!`](crate::messages), or is just a name.
    ///
    /// `T` needs `Serialize` from `serde` and `Schema` from `postcard-schema`, both of which can
    /// be derived. `Schema` does not know `usize`, so use a `u32` in your types.
    ///
    /// # Panics
    ///
    /// If there are more channels than `CHANNELS`, if there is another one with this name, or if
    /// the description of the type does not fit into a frame.
    pub fn tx<T: Serialize + Schema>(&self, definition: impl Into<def::Stream<T>>) -> LinkTx<'_, T>
    where
        M: Sync,
    {
        let channel = self.open(Announcement {
            name: definition.into().name(),
            schema: T::SCHEMA,
            state: None,
        });
        LinkTx {
            link: self,
            channel,
            codec: Plain,
            item: PhantomData,
        }
    }

    /// Opens a channel for a value that holds until it changes. See [`State`]. `definition`
    /// comes from [`messages!`](crate::messages), or is just a name.
    ///
    /// # Panics
    ///
    /// For the same reasons as [`tx`](Self::tx), or if the value does not fit into a frame.
    pub fn show<T: Clone + Serialize + Schema + Send>(
        &'static self,
        definition: impl Into<def::State<T>>,
        state: &'static State<T, M>,
    ) -> &'static State<T, M>
    where
        M: Sync,
    {
        let channel = self.open(Announcement {
            name: definition.into().name(),
            schema: T::SCHEMA,
            state: Some(state),
        });
        assert!(
            state
                .repeat(channel, &mut [0; FRAME][..Self::DATA])
                .is_some(),
            "the value does not fit into a frame"
        );
        state.connect(self, channel);
        state
    }

    fn open(&self, announcement: Announcement) -> u8 {
        let Announcement { name, schema, .. } = announcement;
        let channel = self.with(|state| {
            let known = state.channels.iter().any(|c| c.name == name);
            assert!(!known, "two channels have the same name");
            let channel = narrow::to_u8(state.channels.len());
            let added = state.channels.push(announcement);
            added.is_ok().then_some(channel)
        });
        #[expect(
            clippy::expect_used,
            reason = "a documented panic while the program starts"
        )]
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
        channel
    }

    /// Opens an input, so that a computer can send messages to `inbox`. Gives it back as the
    /// source for a rider. `definition` comes from [`messages!`](crate::messages), or is just a
    /// name.
    ///
    /// The names of inputs and channels do not get into each other's way, so a setting and
    /// a channel that shows it can have the same name. [`listen`](Self::listen) has to run.
    ///
    /// # Panics
    ///
    /// If there are more inputs than `CHANNELS`, if there is another one with this name, if the
    /// description of a type does not fit into a frame, or if the default of a setting does not
    /// fit or does not pass its own check.
    pub fn rx<I: Defined>(
        &self,
        definition: impl Into<I::Definition>,
        inbox: &'static I,
    ) -> &'static I {
        let name = definition.into().describe().name;
        let input = self.with(|state| {
            let known = state.inputs.iter().any(|input| input.name == name);
            assert!(!known, "two inputs have the same name");
            let input = narrow::to_u8(state.inputs.len());
            let added = state.inputs.push(Entrance { name, inbox });
            added.is_ok().then_some(input)
        });
        #[expect(
            clippy::expect_used,
            reason = "a documented panic while the program starts"
        )]
        let input = input.expect("more inputs than this `Link` has");
        let (a, b) = Self::invitation(input, name, inbox);
        for description in [a, b] {
            assert!(
                postcard::to_slice(&description, &mut [0; FRAME][..Self::DATA]).is_ok(),
                "the type is too complex to be described in one frame"
            );
        }
        inbox.verify(&mut [0; FRAME][..Self::DATA]);
        inbox
    }

    fn invitation<'a>(
        input: u8,
        name: &'a str,
        inbox: &'static dyn Inbox,
    ) -> (Control<'a>, Control<'a>) {
        let inbox::Description {
            kind,
            schema,
            answer,
        } = inbox.describe();
        let answers = Control::Answers {
            input,
            schema: answer,
        };
        let takes = Control::Input {
            input,
            name,
            kind,
            schema,
        };
        (answers, takes)
    }

    /// Talks to a computer in both directions until the connection ends, and says why it did.
    ///
    /// Call it again after reconnecting. Only one task may run it at a time.
    ///
    /// ```no_run
    /// # use embedded_io_async::{Read, Write};
    /// # use surf::link::Link;
    /// # static LINK: Link<8_192> = Link::new(7);
    /// # async fn stream(mut usb_tx: impl Write, mut usb_rx: impl Read) {
    /// loop {
    ///     // Wait here until somebody is connected, if your port can tell.
    ///     LINK.connect(&mut usb_tx, &mut usb_rx).await;
    /// }
    /// # }
    /// ```
    ///
    /// Messages can be as large as a frame, and this needs `FRAME` bytes of memory for them. To
    /// save memory, or if there are no inputs, use [`run`](Self::run) and [`listen`](Self::listen).
    pub async fn connect<W: Write, R: Read>(
        &self,
        to: W,
        from: R,
    ) -> Disconnected<W::Error, R::Error> {
        let mut buffer = [0; FRAME];
        match select(self.run(to), self.listen(from, &mut buffer)).await {
            Either::First(error) => Disconnected::Sending(error),
            Either::Second(Err(error)) => Disconnected::Receiving(error),
            Either::Second(Ok(())) => Disconnected::Closed,
        }
    }

    /// Receives messages for all inputs, until the connection ends or fails.
    ///
    /// Let it run next to [`run`](Self::run), which sends the answers, or use
    /// [`connect`](Self::connect) for both. `buffer` has to be as large as the largest message,
    /// plus 48 bytes.
    ///
    /// ```no_run
    /// # use embassy_futures::select::select;
    /// # use embedded_io_async::{Read, Write};
    /// # use surf::link::Link;
    /// # static LINK: Link<8_192> = Link::new(7);
    /// # async fn connect(mut usb_tx: impl Write, mut usb_rx: impl Read) {
    /// select(LINK.run(&mut usb_tx), LINK.listen(&mut usb_rx, &mut [0; 128])).await;
    /// # }
    /// ```
    ///
    /// # Errors
    ///
    /// The error of `from`, which usually means that the connection is gone.
    pub async fn listen<R: Read>(&self, mut from: R, buffer: &mut [u8]) -> Result<(), R::Error> {
        self.with(|state| state.room = narrow::to_u32(buffer.len()));
        let mut chunk = [0; 64];
        let (mut size, mut overlong) = (0, false);
        loop {
            let read = from.read(&mut chunk).await?;
            if read == 0 {
                return Ok(());
            }
            for &byte in &chunk[..read] {
                if byte == 0 {
                    if size > 0 && !overlong {
                        // Damaged frames are ignored, since the computer sends them again.
                        let _ = self.hear(&mut buffer[..size]);
                    }
                    (size, overlong) = (0, false);
                } else if let Some(to) = buffer.get_mut(size) {
                    *to = byte;
                    size += 1;
                } else {
                    overlong = true;
                }
            }
        }
    }

    /// Takes a frame apart. `None` if it is damaged.
    fn hear(&self, encoded: &mut [u8]) -> Option<()> {
        let size = cobs::decode_in_place(encoded).ok()?;
        let (frame, sum) = encoded.get(..size)?.split_last_chunk::<CHECK>()?;
        if CHECKSUM.checksum(frame) != u32::from_le_bytes(*sum) {
            return None;
        }
        let (&[format, _, _], mut records) = frame.split_first_chunk::<HEAD>()?;
        if format != FORMAT {
            return None;
        }
        while let Some((&[input, codec, a, b], rest)) = records.split_first_chunk::<RECORD_HEAD>() {
            let (data, rest) = rest.split_at_checked(u16::from_le_bytes([a, b]).into())?;
            records = rest;
            if codec != 0 {
                continue;
            }
            if input == CONTROL {
                if let Ok(Request::Join { client }) = postcard::from_bytes(data) {
                    self.join(client);
                }
            } else if let Ok((envelope, data)) = postcard::take_from_bytes(data) {
                self.deliver(input, &envelope, data);
            }
        }
        Some(())
    }

    fn join(&self, client: u32) {
        let heard = Instant::now();
        self.with(|state| {
            let known = state.clients.iter_mut().find(|c| c.id == client);
            let since = if let Some(known) = known {
                known.heard = heard;
                known.since
            } else {
                if state.clients.is_full() {
                    // Whoever was silent for longest can join again.
                    let clients = state.clients.iter().enumerate();
                    let oldest = clients.min_by_key(|(_, c)| c.heard).map(|(i, _)| i);
                    state.clients.swap_remove(oldest.unwrap_or(0));
                }
                let since = heard.as_ticks();
                // Cannot fail: there is room now.
                let _ = state.clients.push(Guest {
                    id: client,
                    since,
                    heard,
                });
                since
            };
            state.note(Note::Welcome { client, since });
        });
    }

    fn deliver(&self, input: u8, envelope: &Envelope, data: &[u8]) {
        let now = Instant::now();
        let (client, number) = (envelope.client, envelope.number);
        let known = |c: &&mut Guest| (c.id, c.since) == (client, envelope.since);
        let entrance = self.with(|state| {
            let known = state.clients.iter_mut().find(known)?;
            known.heard = now;
            Some(state.inputs.get(usize::from(input)).copied())
        });
        let outcome = match entrance {
            None => Some(Outcome::Unwelcome),
            Some(None) => Some(Outcome::Invalid),
            Some(Some(entrance)) => entrance.inbox.take(envelope, data, now),
        };
        if let Some(outcome) = outcome {
            let note = Note::Outcome {
                client,
                input,
                number,
                outcome,
            };
            self.with(|state| state.note(note));
        }
    }

    /// Sends what computers wait for.
    async fn reply<W: Write>(&self, out: &mut W) -> Result<(), W::Error> {
        while let Some((note, room)) = self.with(|s| Some((s.notes.pop_front()?, s.room))) {
            let message = match note {
                Note::Welcome { client, since } => Control::Welcome {
                    client,
                    since,
                    now: Instant::now().as_ticks(),
                    room,
                },
                Note::Outcome {
                    client,
                    input,
                    number,
                    outcome,
                } => Control::Answer {
                    client,
                    input,
                    number,
                    outcome,
                },
            };
            self.control(out, &message).await?;
        }
        for input in 0..CHANNELS {
            let Some(entrance) = self.with(|state| state.inputs.get(input).copied()) else {
                break;
            };
            let write = |to: &mut [u8]| entrance.inbox.answer(narrow::to_u8(input), to);
            while entrance.inbox.due(None) && self.control_with(out, write).await? {}
        }
        Ok(())
    }

    /// Whether a computer waits for something. If not, wakes `waker` when one does.
    fn reply_due(&self, waker: &Waker) -> bool {
        // All of them, so that each one knows whom to wake.
        let answers = (0..CHANNELS)
            .map_while(|i| self.with(|state| state.inputs.get(i).copied()))
            .fold(false, |due, entrance| entrance.inbox.due(Some(waker)) | due);
        answers | self.with(|state| !state.notes.is_empty())
    }

    /// Records that were dropped because the connection could not keep up, or because they did
    /// not fit into a frame.
    pub fn lost(&self) -> u32 {
        self.with(|state| state.lost)
    }

    /// Puts a record into the buffer.
    fn push(
        &self,
        channel: u8,
        codec: &dyn Codec,
        write: &mut dyn FnMut(&mut [u8]) -> Option<usize>,
    ) {
        // In the buffer, a record starts with its codec.
        let mut buffer = [0; FRAME];
        let Some(size) = write(&mut buffer[1..=Self::DATA]) else {
            self.with(|state| state.lose(1));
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
                [*a, *b] = narrow::to_u16(size).to_le_bytes();
                record = &packed[..3 + n];
            }
        }
        self.with(|state| {
            while state.ring.length + RING_FRAME + record.len() > BYTES {
                state.ring.drop_oldest();
                state.lose(1);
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
                if let Err(error) = self.reply(&mut out).await {
                    return error;
                }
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
                        let [a, b] = narrow::to_u16(length - 1).to_le_bytes();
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
                    self.with(|state| state.lose(records));
                    return error;
                }
            }
        }
    }

    async fn something_to_send(&self) {
        poll_fn(|cx| {
            self.with(|state| {
                state.sender.register(cx.waker());
            });
            if self.reply_due(cx.waker()) || self.with(|state| state.ring.length > 0) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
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
            let Some(Announcement { name, schema, .. }) =
                self.with(|state| state.channels.get(channel).copied())
            else {
                break;
            };
            let description = Control::Channel {
                channel: narrow::to_u8(channel),
                name,
                schema,
            };
            self.control(out, &description).await?;
        }
        for input in 0..CHANNELS {
            let Some(Entrance { name, inbox }) =
                self.with(|state| state.inputs.get(input).copied())
            else {
                break;
            };
            let (answers, takes) = Self::invitation(narrow::to_u8(input), name, inbox);
            self.control(out, &answers).await?;
            self.control(out, &takes).await?;
            let write = |to: &mut [u8]| inbox.report(narrow::to_u8(input), to);
            self.control_with(out, write).await?;
        }
        let described = self.with(|state| Control::Described {
            channels: narrow::to_u8(state.channels.len()),
            inputs: narrow::to_u8(state.inputs.len()),
        });
        self.control(out, &described).await?;
        self.repeat();
        Ok(())
    }

    /// Repeats every state. Not directly but through the buffer, so that nobody gets it before
    /// older values that still wait there.
    fn repeat(&self) {
        for channel in 0..CHANNELS {
            let Some(announcement) = self.with(|state| state.channels.get(channel).copied()) else {
                break;
            };
            if let Some(state) = announcement.state {
                let mut write = |to: &mut [u8]| state.repeat(narrow::to_u8(channel), to);
                self.push(CONTROL, &Plain, &mut write);
            }
        }
    }

    async fn control<W: Write>(&self, out: &mut W, message: &Control<'_>) -> Result<(), W::Error> {
        // `tx` and `rx` made sure that descriptions fit, and the others are small.
        let write = |to: &mut [u8]| postcard::to_slice(message, to).ok().map(|data| data.len());
        self.control_with(out, write).await.map(|_| ())
    }

    /// Sends the message that `message` writes. Returns `false` if there was none.
    async fn control_with<W: Write>(
        &self,
        out: &mut W,
        message: impl FnOnce(&mut [u8]) -> Option<usize>,
    ) -> Result<bool, W::Error> {
        let mut plain = [0; FRAME];
        let start = HEAD + RECORD_HEAD;
        let Some(size) = message(&mut plain[start..start + Self::DATA]) else {
            return Ok(false);
        };
        let [a, b] = narrow::to_u16(size).to_le_bytes();
        plain[HEAD..start].copy_from_slice(&[CONTROL, 0, a, b]);
        self.write(out, &mut plain, start + size).await?;
        Ok(true)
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

/// Why [`Link::connect`] has ended. `W` and `R` are the errors of the port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Disconnected<W, R> {
    /// Writing to the port failed.
    Sending(W),
    /// Reading from the port failed.
    Receiving(R),
    /// The other side has closed the connection.
    Closed,
}

/// What a [`LinkTx`] needs from its [`Link`], whatever the sizes of that are.
trait Outlet: Sync {
    /// Puts a record into the buffer. `write` puts the data into a slice and returns its size.
    fn record(
        &self,
        channel: u8,
        codec: &dyn Codec,
        write: &mut dyn FnMut(&mut [u8]) -> Option<usize>,
    );

    /// Ready if a record of any size fits and a quarter of the buffer is still left for others.
    fn poll_room(&self, cx: &mut Context<'_>) -> Poll<()>;

    fn lose(&self, records: u32);

    /// The largest data of a record.
    fn most(&self) -> usize;
}

impl<const BYTES: usize, const FRAME: usize, const CHANNELS: usize, M: RawMutex + Sync> Outlet
    for Link<BYTES, FRAME, CHANNELS, M>
{
    fn record(
        &self,
        channel: u8,
        codec: &dyn Codec,
        write: &mut dyn FnMut(&mut [u8]) -> Option<usize>,
    ) {
        self.push(channel, codec, write);
    }

    fn poll_room(&self, cx: &mut Context<'_>) -> Poll<()> {
        self.with(|state| {
            let full = state.ring.length + RING_FRAME + FRAME + BYTES / 4;
            if state.ring.length == 0 || full <= BYTES {
                Poll::Ready(())
            } else {
                state.waiting.register(cx.waker());
                Poll::Pending
            }
        })
    }

    fn lose(&self, records: u32) {
        self.with(|state| state.lose(records));
    }

    fn most(&self) -> usize {
        Self::DATA
    }
}

/// Sends samples through a [`Link`]. Made by [`Link::tx`].
///
/// It never waits, so it can stand next to a rider's real output. `C` is the codec.
pub struct LinkTx<'a, T, C = Plain> {
    // Not a `Link`, so that nobody has to repeat its sizes to keep one of these.
    link: &'a dyn Outlet,
    channel: u8,
    codec: C,
    // So that a channel for `Strip<'static>` also takes shorter ones.
    item: PhantomData<fn() -> T>,
}

opaque!([T, C] LinkTx<'_, T, C> as "LinkTx", channel);

impl<'a, T, C> LinkTx<'a, T, C> {
    /// Compresses this channel. Samples that would not get smaller are sent as they are.
    pub fn with<D: Codec>(self, codec: D) -> LinkTx<'a, T, D> {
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
        let mut write = |to: &mut [u8]| postcard::to_slice(sample, to).ok().map(|data| data.len());
        self.link.record(self.channel, &self.codec, &mut write);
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
        let room = poll_fn(|cx| self.link.poll_room(cx));
        let room = matches!(
            select(room, Timer::after(patience)).await,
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
    #[must_use]
    pub fn most(&self) -> usize {
        self.link.most()
    }
}

impl<T: Serialize, C: Codec> Sink<Sample<T>> for LinkTx<'_, T, C> {
    async fn put(&mut self, sample: Sample<T>) {
        self.send(&sample);
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {

    use super::*;

    #[test]
    fn the_quietest_computer_has_to_join_again() {
        let link = Link::<512>::new(1);
        let since = |client: u32| {
            link.with(|state| {
                let client = state.clients.iter().find(|c| c.id == client);
                client.map(|c| c.since)
            })
        };
        let step = || embassy_time::MockDriver::get().advance(Duration::from_millis(1));
        for client in 1..=4 {
            link.join(client);
            step();
        }
        // The first one is the oldest, but it still sends messages.
        let first = since(1);
        let envelope = Envelope {
            client: 1,
            since: first.unwrap(),
            number: 1,
            deadline: 0,
        };
        link.deliver(0, &envelope, &[]);
        step();
        link.join(5);
        assert_eq!(
            [1, 2, 3, 4, 5].map(|c| since(c).is_some()),
            [true, false, true, true, true]
        );
        // Joining twice changes nothing.
        link.join(1);
        assert_eq!(since(1), first);
    }
}
