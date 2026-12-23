//! Keep the last moments of raw data, and replay them exactly.
//!
//! When a device does something odd in the field, a [`BlackBox`] holds what its riders saw
//! just before. Load the recording on your computer and run the same logic on it.
//!
//! ```ignore
//! // On the device: 16 KB of RAM. The number is your firmware's version.
//! static BLACK_BOX: BlackBox<CriticalSectionRawMutex, 16_384> = BlackBox::new(7);
//!
//! launch!(spawner, filter = Rider::new(
//!     RAW.rx().unwrap(),
//!     BLACK_BOX.record(0, 100, my_filter()), // channel 0, a checkpoint every 100 items
//!     SMOOTH.tx(Overflow::DropOldest).unwrap(),
//! ));
//!
//! // When something happens:
//! HALT.tripped().await;
//! BLACK_BOX.freeze();
//! shelf.save(BLACK_BOX.image().unwrap()).await?; // see `flash`
//! ```
//!
//! ```ignore
//! // On your computer:
//! let recording = Recording::parse(&bytes)?;
//! let replayed = recording.replay::<Sample<f32>, _>(0, my_filter())?;
//! println!("{:?}", replayed.outputs);
//! ```
//!
//! # Why checkpoints
//!
//! Most logic remembers something: a filter its estimate, a window its samples. By the time
//! of the fault, the inputs that shaped this memory are long gone from the buffer. So the
//! memory itself is written down from time to time, and a replay starts at the oldest
//! checkpoint that is still there. From then on it gives exactly the outputs that the device
//! had.
//!
//! A checkpoint takes space, and the buffer must always hold at least one. Something between a
//! tenth and a third of the items that fit is a good distance.
//!
//! # When a replay is not exact
//!
//! - **Other arithmetic.** A computer may round differently from the chip. At every further
//!   checkpoint the replay compares its own memory with the device's, continues with the
//!   device's, and counts the differences in [`Replayed::mismatches`].
//! - **Other logic.** The logic must be the same as in the firmware, with the same settings.
//!   That is what [`Recording::version`] is for.
//! - **Logic that looks elsewhere.** If it reads a clock, a static or a sensor by itself, the
//!   recording does not know. Ordinary logic here cannot do that.
//!
//! # What it costs
//!
//! The buffer, about 13 bytes of it for each `Sample<f32>`, and the time to write each item
//! down. The memory is fixed, and no item can make it grow. The time is not measured yet on
//! real chips. Copying into the buffer happens in a critical section if `M` is one.

use core::cell::RefCell;

use crc::{CRC_32_ISO_HDLC, Crc, Digest, Table};
use embassy_sync::blocking_mutex::{Mutex, raw::RawMutex};
use embassy_time::TICK_HZ;
use serde::{Serialize, de::DeserializeOwned};

use crate::{Ride, Sink};

/// Writes an `Instant` as a number of ticks.
pub(crate) mod instant {
    use embassy_time::Instant;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    pub(crate) fn serialize<S: Serializer>(at: &Instant, to: S) -> Result<S::Ok, S::Error> {
        at.as_ticks().serialize(to)
    }

    pub(crate) fn deserialize<'de, D: Deserializer<'de>>(from: D) -> Result<Instant, D::Error> {
        u64::deserialize(from).map(Instant::from_ticks)
    }
}

/// Logic whose memory can be written down and restored.
///
/// All logic in this crate has it. For your own, `State` is everything that changes while it
/// runs. Leave out settings, since those come from your code. Logic without memory uses `()`.
///
/// Closures in [`ride_fn`](crate::ride_fn) are accepted only if they capture nothing, which
/// proves that they have no memory.
///
/// ```compile_fail
/// use embassy_sync::blocking_mutex::raw::NoopRawMutex;
/// use surf::{Ride, black_box::BlackBox, ride_fn};
///
/// let mut total = 0;
/// let sum = ride_fn(move |n: u32| {
///     total += n;
///     Some(total)
/// });
/// BlackBox::<NoopRawMutex, 1024>::new(0).record(0, 10, sum).ride(1);
/// ```
pub trait Memory {
    /// What it remembers.
    type State: Serialize + DeserializeOwned;

    /// Copies the memory.
    fn state(&self) -> Self::State;

    /// Replaces the memory.
    fn restore(&mut self, state: Self::State);
}

/// `SURF`, format, flags, version, clock rate, losses and length.
const HEADER: usize = 4 + 1 + 1 + 4 + 8 + 4 + 4;
const MAGIC: [u8; 4] = *b"SURF";
const FORMAT: u8 = 1;
/// Flag: nothing was overwritten yet.
const FROM_START: u8 = 1;
const CHECKSUM: Crc<u32, Table<1>> = Crc::<u32, Table<1>>::new(&CRC_32_ISO_HDLC);

/// Each record starts with its channel, and its length with the kind in the lowest bit.
const FRAME: usize = 3;
const CHECKPOINT: u16 = 1;

fn frame(channel: u8, kind: u16, length: usize) -> Option<[u8; FRAME]> {
    let length = u16::try_from(length).ok().filter(|l| *l < 1 << 15)?;
    let [a, b] = (length << 1 | kind).to_le_bytes();
    Some([channel, a, b])
}

/// The channel, kind and length that a frame states.
const fn unframe(frame: [u8; FRAME]) -> (u8, u16, usize) {
    let [channel, a, b] = frame;
    let word = u16::from_le_bytes([a, b]);
    (channel, word & 1, (word >> 1) as usize)
}

struct Ring<const BYTES: usize> {
    bytes: [u8; BYTES],
    start: usize,
    length: usize,
    lost: u32,
    from_start: bool,
    frozen: bool,
}

impl<const BYTES: usize> Ring<BYTES> {
    /// Copies out of the ring, starting `offset` bytes after the oldest one.
    fn read(&self, offset: usize, to: &mut [u8]) {
        let from = (self.start + offset) % BYTES;
        let first = to.len().min(BYTES - from);
        let (a, b) = to.split_at_mut(first);
        a.copy_from_slice(&self.bytes[from..from + first]);
        b.copy_from_slice(&self.bytes[..b.len()]);
    }

    fn append(&mut self, data: &[u8]) {
        let to = (self.start + self.length) % BYTES;
        let (a, b) = data.split_at(data.len().min(BYTES - to));
        self.bytes[to..to + a.len()].copy_from_slice(a);
        self.bytes[..b.len()].copy_from_slice(b);
        self.length += data.len();
    }

    fn push(&mut self, frame: [u8; FRAME], data: &[u8]) -> bool {
        let needed = FRAME + data.len();
        if self.frozen || needed > BYTES {
            return false;
        }
        // Whole records make room, so that the oldest byte always starts one.
        while BYTES - self.length < needed {
            let mut oldest = [0; FRAME];
            self.read(0, &mut oldest);
            let size = FRAME + unframe(oldest).2;
            self.start = (self.start + size) % BYTES;
            self.length -= size;
            self.from_start = false;
        }
        self.append(&frame);
        self.append(data);
        true
    }
}

/// A buffer of `BYTES` bytes that always holds the latest records. See the
/// [module docs](self).
///
/// `RECORD` is the size of the largest record. It is taken from the stack while recording.
/// Anything larger is left out and counted in [`lost`](Self::lost). Check in testing that
/// this stays zero once all windows have filled up.
pub struct BlackBox<M: RawMutex, const BYTES: usize, const RECORD: usize = 256> {
    ring: Mutex<M, RefCell<Ring<BYTES>>>,
    version: u32,
}

impl<M: RawMutex, const BYTES: usize, const RECORD: usize> BlackBox<M, BYTES, RECORD> {
    /// An empty recorder that runs. `version` is up to you and should change with the
    /// firmware.
    pub const fn new(version: u32) -> Self {
        const {
            assert!(
                BYTES >= RECORD + FRAME,
                "the buffer must fit the largest record"
            )
        };
        Self {
            ring: Mutex::new(RefCell::new(Ring {
                bytes: [0; BYTES],
                start: 0,
                length: 0,
                lost: 0,
                from_start: true,
                frozen: false,
            })),
            version,
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut Ring<BYTES>) -> R) -> R {
        self.ring.lock(|ring| f(&mut ring.borrow_mut()))
    }

    fn add(&self, channel: u8, kind: u16, value: &impl Serialize) -> bool {
        if self.is_frozen() {
            return false;
        }
        let mut buffer = [0; RECORD];
        let data = postcard::to_slice(value, &mut buffer).ok();
        let framed = data.and_then(|data| Some((frame(channel, kind, data.len())?, data)));
        self.with(|ring| {
            let written = framed.is_some_and(|(frame, data)| ring.push(frame, data));
            if !written && !ring.frozen {
                ring.lost = ring.lost.saturating_add(1);
            }
            written
        })
    }

    /// Writes down a single value, such as the cause of a fault. Returns whether it worked.
    pub fn note(&self, channel: u8, value: &impl Serialize) -> bool {
        self.add(channel, 0, value)
    }

    /// Wraps logic so that everything it receives is written down.
    ///
    /// Give each rider a channel of its own. A checkpoint is written every `every` items,
    /// starting with the first.
    ///
    /// # Panics
    ///
    /// If `every` is zero.
    pub fn record<L: Memory>(
        &self,
        channel: u8,
        every: u32,
        logic: L,
    ) -> Recorded<'_, L, M, BYTES, RECORD> {
        assert!(every > 0, "checkpoints need some distance");
        Recorded {
            black_box: self,
            channel,
            every,
            until_checkpoint: 0,
            logic,
        }
    }

    /// A sink that writes down everything it gets, for instance next to a rider's real
    /// output. Compare it with a replay to see if chip and computer agree.
    pub const fn tx(&self, channel: u8) -> BlackBoxTx<'_, M, BYTES, RECORD> {
        BlackBoxTx {
            black_box: self,
            channel,
        }
    }

    /// Stops recording, so that what is there stays. Works from interrupts.
    ///
    /// Wait a moment before if you want to keep what happened after the fault as well.
    pub fn freeze(&self) {
        self.with(|ring| ring.frozen = true);
    }

    /// Whether it was frozen.
    pub fn is_frozen(&self) -> bool {
        self.with(|ring| ring.frozen)
    }

    /// Forgets everything and starts again. Do this only after the recording is saved.
    pub fn restart(&self) {
        self.with(|ring| {
            (ring.start, ring.length, ring.lost) = (0, 0, 0);
            (ring.from_start, ring.frozen) = (true, false);
        });
    }

    /// Records that did not fit.
    pub fn lost(&self) -> u32 {
        self.with(|ring| ring.lost)
    }

    /// The recording as bytes to save or send, or `None` while it is still running.
    pub fn image(&self) -> Option<Image<'_, M, BYTES, RECORD>> {
        let (length, header) = self.with(|ring| {
            let mut header = [0; HEADER];
            let mut rest = &mut header[..];
            let mut put = |bytes: &[u8]| {
                let (now, later) = core::mem::take(&mut rest).split_at_mut(bytes.len());
                now.copy_from_slice(bytes);
                rest = later;
            };
            put(&MAGIC);
            put(&[FORMAT, if ring.from_start { FROM_START } else { 0 }]);
            put(&self.version.to_le_bytes());
            put(&TICK_HZ.to_le_bytes());
            put(&ring.lost.to_le_bytes());
            put(&(ring.length as u32).to_le_bytes());
            ring.frozen.then_some((ring.length, header))
        })?;
        Some(Image {
            black_box: self,
            header,
            length,
            done: 0,
            digest: CHECKSUM.digest(),
        })
    }
}

/// Logic that is being recorded. Made by [`BlackBox::record`].
pub struct Recorded<'a, L, M: RawMutex, const BYTES: usize, const RECORD: usize> {
    black_box: &'a BlackBox<M, BYTES, RECORD>,
    channel: u8,
    every: u32,
    until_checkpoint: u32,
    logic: L,
}

impl<In, L, M, const BYTES: usize, const RECORD: usize> Ride<In>
    for Recorded<'_, L, M, BYTES, RECORD>
where
    In: Serialize,
    L: Ride<In> + Memory,
    M: RawMutex,
{
    type Out = L::Out;

    fn ride(&mut self, input: In) -> Option<L::Out> {
        let Self {
            black_box, channel, ..
        } = *self;
        if !black_box.is_frozen() {
            let mut whole = true;
            if self.until_checkpoint == 0 {
                whole = black_box.add(channel, CHECKPOINT, &self.logic.state());
                self.until_checkpoint = self.every;
            }
            whole &= black_box.add(channel, 0, &input);
            self.until_checkpoint -= 1;
            if !whole {
                // Something is missing now, so what follows needs a fresh start.
                self.until_checkpoint = 0;
            }
        }
        self.logic.ride(input)
    }
}

/// Writes items into a [`BlackBox`]. Made by [`BlackBox::tx`].
pub struct BlackBoxTx<'a, M: RawMutex, const BYTES: usize, const RECORD: usize> {
    black_box: &'a BlackBox<M, BYTES, RECORD>,
    channel: u8,
}

impl<T: Serialize, M: RawMutex, const BYTES: usize, const RECORD: usize> Sink<T>
    for BlackBoxTx<'_, M, BYTES, RECORD>
{
    async fn put(&mut self, item: T) {
        self.black_box.note(self.channel, &item);
    }
}

/// A frozen recording, read piece by piece. Made by [`BlackBox::image`].
///
/// It ends with a checksum, so [`Recording::parse`] notices any damage.
pub struct Image<'a, M: RawMutex, const BYTES: usize, const RECORD: usize> {
    black_box: &'a BlackBox<M, BYTES, RECORD>,
    header: [u8; HEADER],
    length: usize,
    done: usize,
    digest: Digest<'static, u32, Table<1>>,
}

impl<M: RawMutex, const BYTES: usize, const RECORD: usize> Image<'_, M, BYTES, RECORD> {
    /// The size of the whole recording in bytes.
    pub const fn size(&self) -> usize {
        HEADER + self.length + 4
    }

    /// Copies the next bytes into `to` and returns how many. Zero means the end.
    pub fn read(&mut self, to: &mut [u8]) -> usize {
        let mut count = 0;
        while count < to.len() && self.done < self.size() {
            let to = &mut to[count..];
            let body = HEADER + self.length;
            let copied = if self.done < HEADER {
                let from = &self.header[self.done..];
                let n = from.len().min(to.len());
                to[..n].copy_from_slice(&from[..n]);
                n
            } else if self.done < body {
                let n = (body - self.done).min(to.len());
                let offset = self.done - HEADER;
                self.black_box.with(|ring| ring.read(offset, &mut to[..n]));
                n
            } else {
                let sum = self.digest.clone().finalize().to_le_bytes();
                let from = &sum[self.done - body..];
                let n = from.len().min(to.len());
                to[..n].copy_from_slice(&from[..n]);
                self.done += n;
                count += n;
                continue;
            };
            self.digest.update(&to[..copied]);
            self.done += copied;
            count += copied;
        }
        count
    }
}

/// Why bytes are not a usable recording.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ParseError {
    /// It does not start like a recording.
    NotARecording,
    /// It was written in a format that this version of the crate does not know.
    UnknownFormat(u8),
    /// It is cut off, or some bytes have changed.
    Damaged,
    /// The device's clock ticks at this rate, and this program's does not. Choose the same
    /// `tick-hz-..` feature of `embassy-time`.
    ClockRate(u64),
}

impl core::fmt::Display for ParseError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NotARecording => f.write_str("this is not a recording"),
            Self::UnknownFormat(format) => write!(f, "unknown recording format {format}"),
            Self::Damaged => f.write_str("the recording is damaged"),
            Self::ClockRate(hz) => {
                write!(
                    f,
                    "recorded with {hz} ticks per second, but this program uses {TICK_HZ}"
                )
            }
        }
    }
}

impl core::error::Error for ParseError {}

/// One entry of a recording.
#[derive(Clone, Copy, Debug)]
struct Record<'a> {
    channel: u8,
    checkpoint: bool,
    data: &'a [u8],
}

/// A recording to look at and replay.
#[derive(Clone, Copy, Debug)]
pub struct Recording<'a> {
    version: u32,
    lost: u32,
    from_start: bool,
    records: &'a [u8],
}

fn split<const N: usize>(bytes: &mut &[u8]) -> Option<[u8; N]> {
    let (first, rest) = bytes.split_first_chunk()?;
    *bytes = rest;
    Some(*first)
}

fn next_record<'a>(bytes: &mut &'a [u8]) -> Option<Record<'a>> {
    let (channel, kind, length) = unframe(split(bytes)?);
    let (data, rest) = bytes.split_at_checked(length)?;
    *bytes = rest;
    Some(Record {
        channel,
        checkpoint: kind == CHECKPOINT,
        data,
    })
}

impl<'a> Recording<'a> {
    /// Checks the bytes of an [`Image`]. Anything after its end is ignored.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, ParseError> {
        let mut rest = bytes;
        if split(&mut rest) != Some(MAGIC) {
            return Err(ParseError::NotARecording);
        }
        let [format, flags] = split(&mut rest).ok_or(ParseError::Damaged)?;
        if format != FORMAT {
            return Err(ParseError::UnknownFormat(format));
        }
        let mut header = || {
            let version = u32::from_le_bytes(split(&mut rest)?);
            let hz = u64::from_le_bytes(split(&mut rest)?);
            let lost = u32::from_le_bytes(split(&mut rest)?);
            let length = u32::from_le_bytes(split(&mut rest)?) as usize;
            let (records, mut rest) = rest.split_at_checked(length)?;
            let sum = u32::from_le_bytes(split(&mut rest)?);
            let intact = CHECKSUM.checksum(&bytes[..HEADER + length]) == sum;
            intact.then_some((version, hz, lost, records))
        };
        let (version, hz, lost, records) = header().ok_or(ParseError::Damaged)?;
        if hz != TICK_HZ {
            return Err(ParseError::ClockRate(hz));
        }
        let mut walk = records;
        while !walk.is_empty() {
            next_record(&mut walk).ok_or(ParseError::Damaged)?;
        }
        Ok(Self {
            version,
            lost,
            from_start: flags & FROM_START != 0,
            records,
        })
    }

    /// The number given to [`BlackBox::new`].
    pub const fn version(&self) -> u32 {
        self.version
    }

    /// Records that did not fit and are missing.
    pub const fn lost(&self) -> u32 {
        self.lost
    }

    /// Whether it goes back to when recording began, with nothing overwritten.
    pub const fn from_start(&self) -> bool {
        self.from_start
    }

    fn channel(&self, channel: u8) -> impl Iterator<Item = Record<'a>> + use<'a> {
        let mut rest = self.records;
        core::iter::from_fn(move || next_record(&mut rest)).filter(move |r| r.channel == channel)
    }

    /// Everything a channel received or noted, oldest first.
    ///
    /// Stops at the first item that is not a `T`, but a wrong type is not always noticed.
    pub fn items<T: DeserializeOwned>(&self, channel: u8) -> impl Iterator<Item = T> + use<'a, T> {
        let items = self.channel(channel).filter(|record| !record.checkpoint);
        items.map_while(|record| postcard::from_bytes(record.data).ok())
    }

    /// Runs `logic` on what a channel received, starting at the oldest checkpoint.
    ///
    /// Pass it the way it was built for the device. Its memory comes from the recording.
    #[cfg(feature = "std")]
    pub fn replay<In, L>(&self, channel: u8, mut logic: L) -> Result<Replayed<L::Out>, ReplayError>
    where
        In: DeserializeOwned,
        L: Ride<In> + Memory,
    {
        let mut replayed = Replayed {
            outputs: std::vec::Vec::new(),
            skipped: 0,
            mismatches: 0,
        };
        let mut started = false;
        for record in self.channel(channel) {
            if record.checkpoint {
                let state = exactly(record.data).ok_or(ReplayError::WrongType)?;
                let own = postcard::to_allocvec(&logic.state());
                if started && own.as_deref() != Ok(record.data) {
                    replayed.mismatches += 1;
                }
                logic.restore(state);
                started = true;
            } else if started {
                let item = exactly(record.data).ok_or(ReplayError::WrongType)?;
                replayed.outputs.extend(logic.ride(item));
            } else {
                replayed.skipped += 1;
            }
        }
        started.then_some(replayed).ok_or(ReplayError::NoCheckpoint)
    }
}

/// Decodes a value that has to use up all of the bytes.
#[cfg(feature = "std")]
fn exactly<T: DeserializeOwned>(data: &[u8]) -> Option<T> {
    match postcard::take_from_bytes(data) {
        Ok((value, [])) => Some(value),
        _ => None,
    }
}

/// The result of [`Recording::replay`].
#[cfg(feature = "std")]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Replayed<Out> {
    /// What the logic emitted.
    pub outputs: std::vec::Vec<Out>,
    /// Items before the first checkpoint, which could not be used.
    pub skipped: usize,
    /// Checkpoints at which the replay remembered something else than the device. Zero means
    /// that the replay was exact, at least up to the last checkpoint.
    pub mismatches: usize,
}

/// Why a channel cannot be replayed.
#[cfg(feature = "std")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayError {
    /// The channel has no checkpoint. Use a larger buffer or write them more often.
    NoCheckpoint,
    /// The logic or the item type is not the one that was recorded.
    WrongType,
}

#[cfg(feature = "std")]
impl core::fmt::Display for ReplayError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NoCheckpoint => "the channel has no checkpoint",
            Self::WrongType => "this is not the logic or the item type that was recorded",
        })
    }
}

#[cfg(feature = "std")]
impl core::error::Error for ReplayError {}
