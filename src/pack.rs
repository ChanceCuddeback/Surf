//! Put many readings into one, so that they can be compressed.
//!
//! ```no_run
//! # use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
//! # use embassy_time::Duration;
//! # use surf::{
//! #     Rider, Sample, launch, link::Link, pack::{Batch, Batcher}, wave::{Broadcast, Overflow},
//! # };
//! # static ACCELERATION: Broadcast<CriticalSectionRawMutex, Sample<[i16; 3]>, 64, 1> = Broadcast::new();
//! # static LINK: Link<CriticalSectionRawMutex, 8_192> = Link::new(1);
//! # fn start(spawner: embassy_executor::Spawner) {
//! // A motion sensor with 1000 readings per second, sent as 31 batches of 32.
//! launch!(spawner, pack = Rider::new(
//!     ACCELERATION.rx().unwrap(),
//!     Batcher::<_, 32>::new(Duration::from_millis(100)).with_scale(9.81 / 2048.0),
//!     LINK.tx("acceleration").with(Batch::<[i16; 3], 32>::CODEC),
//! ));
//! # }
//! ```
//!
//! - [`Batch`]: samples over time, with the exact timestamp of each. Filled by [`Batcher`].
//! - [`Block`]: numbers that belong together, such as a laser scan or lines of an image.
//!
//! Both hold integers, as sensors deliver them, and a scale that turns them into real
//! units. If you have floats, [`Quantize`] turns them into integers with an error that you
//! choose. That saves far more than any lossless compression of floats, whose last digits
//! are noise.
//!
//! Both are written with a fixed number of bytes per number, unlike other lists of integers.
//! [`Rice`] relies on that.

use core::marker::PhantomData;

use embassy_time::{Duration, Instant};
use heapless::Vec;
use num_traits::{Bounded, NumCast, float::FloatCore};
use postcard_schema::{
    Schema,
    schema::{DataModelType, NamedType, NamedValue},
};
use serde::{
    Deserialize, Deserializer, Serialize, Serializer,
    de::{Error, SeqAccess, Visitor},
    ser::{SerializeSeq, SerializeTuple},
};

use crate::{Ride, Sample, TimeError, codec::Rice, narrow};

mod sealed {
    pub trait Sealed {}
}

/// An integer that can be packed: `i8`, `u8`, `i16`, `u16`, `i32` or `u32`.
pub trait Number: sealed::Sealed + Copy + Default + Bounded + NumCast + 'static {
    /// Its size in bytes.
    const WIDTH: usize;

    /// Tells viewers what the bytes mean.
    #[doc(hidden)]
    const PACKED: &'static NamedType;

    #[doc(hidden)]
    fn bytes(self) -> [u8; 4];

    #[doc(hidden)]
    fn from_bytes(bytes: [u8; 4]) -> Self;
}

macro_rules! number {
    ($($t:ident $width:literal $name:literal),*) => {$(
        impl sealed::Sealed for $t {}

        impl Number for $t {
            const WIDTH: usize = $width;
            const PACKED: &'static NamedType = &NamedType {
                name: $name,
                ty: &DataModelType::ByteArray,
            };

            fn bytes(self) -> [u8; 4] {
                let mut bytes = [0; 4];
                bytes[..$width].copy_from_slice(&self.to_le_bytes());
                bytes
            }

            fn from_bytes(bytes: [u8; 4]) -> Self {
                let mut own = [0; $width];
                own.copy_from_slice(&bytes[..$width]);
                Self::from_le_bytes(own)
            }
        }
    )*};
}

number!(
    i8 1 "packed i8", u8 1 "packed u8",
    i16 2 "packed i16", u16 2 "packed u16",
    i32 4 "packed i32", u32 4 "packed u32"
);

/// What a sensor delivers at one moment: a number, or an array of up to 16.
pub trait Reading: sealed::Sealed + Copy {
    /// The type of the numbers.
    type Number: Number;

    /// How many there are.
    const COLUMNS: usize;

    #[doc(hidden)]
    fn numbers(&self) -> &[Self::Number];

    #[doc(hidden)]
    fn from_numbers(next: impl FnMut() -> Self::Number) -> Self;
}

macro_rules! single {
    ($($t:ident),*) => {$(
        impl Reading for $t {
            type Number = Self;
            const COLUMNS: usize = 1;

            fn numbers(&self) -> &[Self] {
                core::slice::from_ref(self)
            }

            fn from_numbers(mut next: impl FnMut() -> Self) -> Self {
                next()
            }
        }
    )*};
}

single!(i8, u8, i16, u16, i32, u32);

impl<T: Number, const C: usize> sealed::Sealed for [T; C] {}

impl<T: Number, const C: usize> Reading for [T; C] {
    type Number = T;
    const COLUMNS: usize = {
        assert!(C > 0 && C <= 16, "a reading has 1 to 16 numbers");
        C
    };

    fn numbers(&self) -> &[T] {
        self
    }

    fn from_numbers(mut next: impl FnMut() -> T) -> Self {
        core::array::from_fn(|_| next())
    }
}

/// Up to `N` readings over time, with a timestamp for each.
///
/// As a [`Sample`], its timestamp is that of the first reading.
#[derive(Clone, Debug, PartialEq)]
pub struct Batch<T, const N: usize> {
    scale: f32,
    /// Each with the ticks since the one before. Those of the first one mean nothing.
    rows: Vec<(u32, T), N>,
}

impl<T: Reading, const N: usize> Batch<T, N> {
    /// Timestamps are written with the same width as the numbers, so narrow ones take several.
    const TIME: usize = 4 / <T::Number as Number>::WIDTH;

    /// The right settings to compress it.
    #[expect(
        clippy::cast_possible_truncation,
        reason = "numbers have up to 4 bytes, and readings have up to 16 numbers"
    )]
    pub const CODEC: Rice = Rice::new(
        <T::Number as Number>::WIDTH as u8,
        (Self::TIME + T::COLUMNS) as u8,
    );

    /// An empty one. Multiplied by `scale`, the numbers have their real unit.
    #[must_use]
    pub const fn new(scale: f32) -> Self {
        Self {
            scale,
            rows: Vec::new(),
        }
    }

    /// Adds a reading that was taken `after` the one before. Returns `false` if it is full, or
    /// if the pause is longer than 32 bits can hold.
    pub fn push(&mut self, after: Duration, reading: T) -> bool {
        let Ok(after) = u32::try_from(after.as_ticks()) else {
            return false;
        };
        let added = self.rows.push((after, reading)).is_ok();
        if let [first, _] = &mut self.rows[..] {
            // The first one has nothing before it. A usual number there compresses best.
            first.0 = after;
        }
        added
    }

    /// Turns the numbers into their real unit.
    pub const fn scale(&self) -> f32 {
        self.scale
    }

    /// The readings with their timestamps, if the first one was taken at `start`.
    pub fn samples(&self, start: Instant) -> impl Iterator<Item = Sample<T>> {
        let mut at = start;
        self.rows.iter().enumerate().map(move |(i, (after, row))| {
            if i > 0 {
                at += Duration::from_ticks((*after).into());
            }
            Sample::new(at, *row)
        })
    }

    /// How many readings it holds.
    pub fn len(&self) -> usize {
        self.rows.len()
    }

    /// Whether it holds none.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// Numbers that belong together, in order: a laser scan, a spectrum or some lines of an image.
#[derive(Clone, Debug, PartialEq)]
pub struct Block<T, const N: usize> {
    /// Multiplied by this, the numbers have their real unit.
    pub scale: f32,
    /// The numbers, at most `N`.
    pub numbers: Vec<T, N>,
}

impl<T: Number, const N: usize> Block<T, N> {
    /// The right settings to compress it. For images, add
    /// [`with_line`](Rice::with_line).
    #[expect(
        clippy::cast_possible_truncation,
        reason = "numbers have up to 4 bytes"
    )]
    pub const CODEC: Rice = Rice::new(T::WIDTH as u8, 1);

    /// Copies the numbers, or returns `None` if there are more than `N`.
    pub fn new(scale: f32, numbers: &[T]) -> Option<Self> {
        let numbers = Vec::from_slice(numbers).ok()?;
        Some(Self { scale, numbers })
    }
}

/// Writes bytes the way `postcard` writes `&[u8]`, without collecting them first.
pub(crate) struct Bytes<I>(core::cell::Cell<Option<I>>, usize);

impl<I: Iterator<Item = u8>> Bytes<I> {
    /// `size` is how many `bytes` there are.
    pub(crate) const fn new(bytes: I, size: usize) -> Self {
        Self(core::cell::Cell::new(Some(bytes)), size)
    }
}

impl<I: Iterator<Item = u8>> Serialize for Bytes<I> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let mut to = to.serialize_seq(Some(self.1))?;
        for byte in self.0.take().into_iter().flatten() {
            to.serialize_element(&byte)?;
        }
        to.end()
    }
}

pub(crate) fn bytes<T: Number>(number: T) -> impl Iterator<Item = u8> {
    number.bytes().into_iter().take(T::WIDTH)
}

/// Reads bytes one after another.
pub(crate) struct Collect<'a, F>(pub(crate) &'a mut F);

impl<'de, F: FnMut(u8) -> bool> serde::de::DeserializeSeed<'de> for Collect<'_, F> {
    type Value = ();

    fn deserialize<D: Deserializer<'de>>(self, from: D) -> Result<(), D::Error> {
        struct Each<'a, F>(&'a mut F);

        impl<'de, F: FnMut(u8) -> bool> Visitor<'de> for Each<'_, F> {
            type Value = ();

            fn expecting(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str("packed numbers")
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut from: A) -> Result<(), A::Error> {
                while let Some(byte) = from.next_element()? {
                    if !(self.0)(byte) {
                        return Err(A::Error::custom("too many numbers"));
                    }
                }
                Ok(())
            }
        }

        from.deserialize_seq(Each(self.0))
    }
}

/// Puts bytes together to numbers.
pub(crate) struct Join<T> {
    bytes: [u8; 4],
    pub(crate) filled: usize,
    number: PhantomData<T>,
}

impl<T: Number> Join<T> {
    pub(crate) const fn new() -> Self {
        Self {
            bytes: [0; 4],
            filled: 0,
            number: PhantomData,
        }
    }

    pub(crate) fn add(&mut self, byte: u8) -> Option<T> {
        self.bytes[self.filled] = byte;
        self.filled += 1;
        (self.filled == T::WIDTH).then(|| {
            self.filled = 0;
            T::from_bytes(self.bytes)
        })
    }
}

impl<T: Reading, const N: usize> Serialize for Batch<T, N> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let rows = self.rows.iter().flat_map(|(after, reading)| {
            let numbers = reading.numbers().iter().flat_map(|n| bytes(*n));
            after.to_le_bytes().into_iter().chain(numbers)
        });
        let size = self.rows.len() * (4 + T::COLUMNS * <T::Number as Number>::WIDTH);
        let mut to = to.serialize_tuple(3)?;
        to.serialize_element(&self.scale)?;
        to.serialize_element(&narrow::to_u8(T::COLUMNS))?;
        to.serialize_element(&Bytes::new(rows, size))?;
        to.end()
    }
}

impl<'de, T: Reading, const N: usize> Deserialize<'de> for Batch<T, N> {
    fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        struct Read<T, const N: usize>(PhantomData<T>);

        impl<'de, T: Reading, const N: usize> Visitor<'de> for Read<T, N> {
            type Value = Batch<T, N>;

            fn expecting(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str("a batch")
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut from: A) -> Result<Self::Value, A::Error> {
                let short = || A::Error::custom("the batch is cut off");
                let scale = from.next_element()?.ok_or_else(short)?;
                let columns: u8 = from.next_element()?.ok_or_else(short)?;
                if columns as usize != T::COLUMNS {
                    return Err(A::Error::custom("the batch has other columns"));
                }
                let mut batch = Batch::new(scale);
                let (mut time, mut filled) = ([0; 4], 0);
                let mut join = Join::<T::Number>::new();
                let mut numbers = Vec::<T::Number, 16>::new();
                from.next_element_seed(Collect(&mut |byte| {
                    if filled < 4 {
                        time[filled] = byte;
                        filled += 1;
                        return true;
                    }
                    if let Some(number) = join.add(byte) {
                        // There are never more than 16 columns.
                        let _ = numbers.push(number);
                    }
                    if numbers.len() < T::COLUMNS {
                        return true;
                    }
                    let mut next = numbers.iter();
                    let reading = T::from_numbers(|| next.next().copied().unwrap_or_default());
                    let row = (u32::from_le_bytes(time), reading);
                    numbers.clear();
                    filled = 0;
                    batch.rows.push(row).is_ok()
                }))?
                .ok_or_else(short)?;
                let whole = filled == 0;
                whole.then_some(batch).ok_or_else(short)
            }
        }

        from.deserialize_tuple(3, Read(PhantomData))
    }
}

impl<T: Reading, const N: usize> Schema for Batch<T, N> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Batch",
        ty: &DataModelType::Struct(&[
            &NamedValue {
                name: "scale",
                ty: f32::SCHEMA,
            },
            &NamedValue {
                name: "columns",
                ty: u8::SCHEMA,
            },
            &NamedValue {
                name: "rows",
                ty: T::Number::PACKED,
            },
        ]),
    };
}

impl<T: Number, const N: usize> Serialize for Block<T, N> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let numbers = self.numbers.iter().flat_map(|n| bytes(*n));
        let size = self.numbers.len() * T::WIDTH;
        let mut to = to.serialize_tuple(2)?;
        to.serialize_element(&self.scale)?;
        to.serialize_element(&Bytes::new(numbers, size))?;
        to.end()
    }
}

impl<'de, T: Number, const N: usize> Deserialize<'de> for Block<T, N> {
    fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        struct Read<T, const N: usize>(PhantomData<T>);

        impl<'de, T: Number, const N: usize> Visitor<'de> for Read<T, N> {
            type Value = Block<T, N>;

            fn expecting(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str("a block")
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut from: A) -> Result<Self::Value, A::Error> {
                let short = || A::Error::custom("the block is cut off");
                let scale = from.next_element()?.ok_or_else(short)?;
                let mut numbers = Vec::new();
                let mut join = Join::<T>::new();
                from.next_element_seed(Collect(&mut |byte| {
                    join.add(byte).is_none_or(|n| numbers.push(n).is_ok())
                }))?
                .ok_or_else(short)?;
                let whole = join.filled == 0;
                whole.then_some(Block { scale, numbers }).ok_or_else(short)
            }
        }

        from.deserialize_tuple(2, Read(PhantomData))
    }
}

impl<T: Number, const N: usize> Schema for Block<T, N> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Block",
        ty: &DataModelType::Struct(&[
            &NamedValue {
                name: "scale",
                ty: f32::SCHEMA,
            },
            &NamedValue {
                name: "numbers",
                ty: T::PACKED,
            },
        ]),
    };
}

/// Logic that collects samples into a [`Batch`].
///
/// It emits a batch when it is full, or when a sample arrives that is more than `wait` younger
/// than the first one. If samples stop coming, the last few stay behind.
#[derive(Clone, Debug)]
pub struct Batcher<T, const N: usize> {
    wait: Duration,
    /// The time of the first and last sample, and the largest timing error.
    span: Option<(Instant, Instant, TimeError)>,
    batch: Batch<T, N>,
}

impl<T: Reading, const N: usize> Batcher<T, N> {
    /// `wait` limits how old data can get before it is sent.
    #[must_use]
    pub const fn new(wait: Duration) -> Self {
        const { assert!(N > 0, "a batch needs room for at least one reading") };
        Self {
            wait,
            span: None,
            batch: Batch::new(1.0),
        }
    }

    /// Multiplied by `scale`, the readings have their real unit. A viewer shows them like that.
    #[must_use]
    pub const fn with_scale(mut self, scale: f32) -> Self {
        self.batch.scale = scale;
        self
    }

    fn take(&mut self) -> Option<Sample<Batch<T, N>>> {
        let (start, _, timing) = self.span.take()?;
        let next = Batch::new(self.batch.scale);
        let batch = core::mem::replace(&mut self.batch, next);
        Some(Sample::new(start, batch).give_or_take(timing))
    }

    /// Adds a sample if it fits to the ones that are there.
    fn add(&mut self, sample: &Sample<T>) -> bool {
        let (start, last, timing) = self.span.unwrap_or((sample.at, sample.at, sample.timing));
        let Some(after) = sample.at.checked_duration_since(last) else {
            return false;
        };
        if sample.at - start > self.wait || !self.batch.push(after, sample.value) {
            return false;
        }
        self.span = Some((start, sample.at, timing.max(sample.timing)));
        true
    }
}

impl<T: Reading, const N: usize> Ride<Sample<T>> for Batcher<T, N> {
    type Out = Sample<Batch<T, N>>;

    fn ride(&mut self, input: Sample<T>) -> Option<Self::Out> {
        if self.add(&input) {
            return if self.batch.len() == N {
                self.take()
            } else {
                None
            };
        }
        let done = self.take();
        // Always fits into an empty one.
        self.add(&input);
        done
    }
}

impl<T: Reading, const N: usize> crate::black_box::Memory for Batcher<T, N> {
    /// First and last time in ticks, the timing error, and the readings so far.
    type State = (Option<(u64, u64, TimeError)>, Batch<T, N>);

    fn state(&self) -> Self::State {
        let ticks = |(a, b, error): (Instant, Instant, _)| (a.as_ticks(), b.as_ticks(), error);
        (self.span.map(ticks), self.batch.clone())
    }

    fn restore(&mut self, (span, batch): Self::State) {
        let time = Instant::from_ticks;
        self.span = span.map(|(start, last, error)| (time(start), time(last), error));
        self.batch = batch;
    }
}

/// Logic that turns floats into integers, with an error of at most half a `step`.
///
/// Choose the step from what the reading is worth: a quarter of its noise loses practically
/// nothing. Give the same number to [`Batcher::with_scale`].
///
/// Drops samples that do not fit into `T` and those that are not a number, since any integer
/// would be wrong.
#[derive(Clone, Copy, Debug)]
pub struct Quantize<T> {
    step: f32,
    number: PhantomData<fn() -> T>,
}

impl<T: Number> Quantize<T> {
    /// Rounds to multiples of `step`.
    ///
    /// # Panics
    ///
    /// If `step` is not positive.
    #[must_use]
    pub const fn new(step: f32) -> Self {
        assert!(step > 0.0, "a step has to be positive");
        Self {
            step,
            number: PhantomData,
        }
    }

    fn round(self, value: f32) -> Option<T> {
        T::from(FloatCore::round(value / self.step))
    }
}

impl<T: Number> Ride<Sample<f32>> for Quantize<T> {
    type Out = Sample<T>;

    fn ride(&mut self, input: Sample<f32>) -> Option<Sample<T>> {
        let number = self.round(input.value)?;
        Some(input.map(|_| number))
    }
}

impl<T: Number, const C: usize> Ride<Sample<[f32; C]>> for Quantize<T> {
    type Out = Sample<[T; C]>;

    fn ride(&mut self, input: Sample<[f32; C]>) -> Option<Self::Out> {
        let mut numbers = [T::default(); C];
        for (number, value) in numbers.iter_mut().zip(input.value) {
            *number = self.round(value)?;
        }
        Some(input.map(|_| numbers))
    }
}

impl<T> crate::black_box::Memory for Quantize<T> {
    type State = ();

    fn state(&self) {}

    fn restore(&mut self, (): ()) {}
}
