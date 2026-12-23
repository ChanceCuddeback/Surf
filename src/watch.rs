//! Checks on what a rider puts out, with a warning when something is out of bounds.
//!
//! Everything is off until you switch it on. [`Checks`] is a builder, and
//! [`Rider::watched`](crate::Rider::watched) attaches it to a rider of any kind:
//!
//! ```no_run
//! # use embassy_time::Duration;
//! # use surf::{
//! #     Pass, Rider, Sample, launch, time::{Sampler, Sensor}, watch::{Checks, Warning},
//! #     wave::{Broadcast, Overflow, Queue},
//! # };
//! # static RAW: Broadcast<Sample<f32>, 16, 1> = Broadcast::new(Overflow::DropOldest);
//! # struct Adc;
//! # impl Sensor for Adc {
//! #     type Value = f32;
//! #     async fn read(&mut self) -> f32 { 0.0 }
//! # }
//! # fn start(spawner: embassy_executor::Spawner, pressure: Sampler<Adc>) {
//! static WARNINGS: Queue<Sample<Warning>, 16> = Queue::new(Overflow::DropOldest);
//!
//! const PRESSURE: Checks<f32, 64> = Checks::new()
//!     .range(0.0, 10.0)        // possible values
//!     .jump(2.0)               // between two readings
//!     .window::<64>()          // the checks below need one
//!     .spread(0.01, 0.5)       // standard deviation: frozen or wild
//!     .shift(1.0)              // the median moved by this many noise levels
//!     .scale(2.5);             // the noise grew or shrank by this factor
//!
//! launch!(spawner, acquire[pressure: Sampler<Adc>] = Rider::new(pressure, Pass, RAW.tx())
//!     .watched("pressure", WARNINGS.tx(), PRESSURE));
//! # }
//! ```
//!
//! The values go on as they are, whether they are good or bad. A [`Warning`] is sent when a
//! check begins to fail and another one when it is fine again, not for every reading.
//!
//! # Acting on a warning
//!
//! Put a decision in front of a [`Halt`](crate::halt::Halt), and the halt next to the queue:
//!
//! ```no_run
//! # use surf::{
//! #     Pass, RideExt, Rider, Sample, halt::Halt, launch, ride_fn, time::{Sampler, Sensor},
//! #     watch::{Check, Checks, Warning}, wave::{Broadcast, Overflow, Queue},
//! # };
//! # static RAW: Broadcast<Sample<f32>, 16, 1> = Broadcast::new(Overflow::DropOldest);
//! # static WARNINGS: Queue<Sample<Warning>, 16> = Queue::new(Overflow::DropOldest);
//! # static HALT: Halt<Fault, 1> = Halt::new();
//! # #[derive(Clone)]
//! # enum Fault { Pressure }
//! # const PRESSURE: Checks<f32> = Checks::new().range(0.0, 10.0);
//! # struct Adc;
//! # impl Sensor for Adc {
//! #     type Value = f32;
//! #     async fn read(&mut self) -> f32 { 0.0 }
//! # }
//! # fn start(spawner: embassy_executor::Spawner, pressure: Sampler<Adc>) {
//! fn decide(warning: Sample<Warning>) -> Option<Fault> {
//!     let w = warning.value;
//!     (w.active && w.check == Check::Range).then_some(Fault::Pressure)
//! }
//! launch!(spawner, acquire[pressure: Sampler<Adc>] = Rider::new(pressure, Pass, RAW.tx())
//!     .watched("pressure", (ride_fn(decide).put_into(&HALT), WARNINGS.tx()), PRESSURE));
//! # }
//! ```
//!
//! This trips the halt before the bad reading goes anywhere. A rider that listens to the queue could
//! do the same, but later, and perhaps not at all: in a queue that drops, harmless warnings can push
//! out the one that matters.
//!
//! Warnings are samples, so any other rider can log or stream what is in the queue.
//!
//! # Which check finds what
//!
//! | Check | Finds | Needs |
//! |---|---|---|
//! | [`finite`](Checks::finite) | NaN and infinity | |
//! | [`range`](Checks::range) | impossible values, and NaN | |
//! | [`jump`](Checks::jump) | glitches, a loose contact | |
//! | [`interval`](Checks::interval) | too much time between two readings, after the fact | |
//! | [`clock`](Checks::clock) | a timestamp before the last one | |
//! | [`spread`](Checks::spread) | frozen, noisy, glitches | a window |
//! | [`shift`](Checks::shift) | steps and slow drift, not glitches | a window and a normal state |
//! | [`scale`](Checks::scale) | more or less noise, not glitches | a window and a normal state |
//!
//! A sensor that goes silent cannot be found by looking at its output. Use a
//! [`Timeout`](crate::time::Timeout) or [`trip_if_idle`](crate::halt::Guarded::trip_if_idle) for
//! that.
//!
//! # What is normal
//!
//! `shift` and `scale` compare the window with a normal state. There are three ways to get it:
//!
//! - **Learned** from the first four windows. This is the default, for signals that should
//!   hold steady. A sensor that is bad from the start teaches the wrong thing.
//! - **[`normal`](Checks::normal)** if you know it.
//! - **[`versus_previous`](Checks::versus_previous)** for signals that move. It finds sudden
//!   changes, but no slow drift.
//!
//! They use the median and the median distance from it, so single glitches hardly count.
//!
//! # Window size
//!
//! Any size from 8 up, set with [`window`](Checks::window). A larger one finds smaller problems but
//! takes longer: a step is noticed when it fills about half of the window.
//!
//! It also needs more memory, 4 bytes per reading and number for an `f32`, on top of about 250
//! bytes per rider. Four times per window it is sorted, which takes the size of the window as
//! stack for a moment.
//!
//! These are the smallest limits that raise less than one false warning in 10 000 judgements
//! of a steady signal with Gaussian noise:
//!
//! | Window | `shift`, learned | `shift`, previous | `scale`, learned | `scale`, previous |
//! |---|---|---|---|---|
//! | 8 | 3.4 | 12 | 15 | 22 |
//! | 16 | 1.8 | 3.6 | 5.0 | 6.4 |
//! | 32 | 1.1 | 1.7 | 2.9 | 3.4 |
//! | 64 | 0.8 | 1.1 | 2.0 | 2.4 |
//! | 128 | 0.55 | 0.7 | 1.6 | 1.8 |
//! | 256 | 0.4 | 0.5 | 1.4 | 1.5 |
//!
//! With a [`normal`](Checks::normal) state that you give, the limits for "learned" are safe too.
//!
//! Nothing here learns from slow signals such as a temperature that rises all day. Such a signal
//! leaves its normal state without any fault, so give it `range`, `jump` and `spread`.

use core::{fmt, ops::Deref};

use embassy_time::{Duration, Instant};
use num_traits::float::FloatCore;

use crate::opaque::opaque;
use crate::{Ride, Rider, Sample, Sink, Source, Uncertain, halt::SafeState};

/// Which checks to make. See the [module docs](self).
///
/// `N` is the size of the window, or 0 without one. The limits apply to every number of a
/// reading, such as all three axes of a `[f32; 3]`.
///
/// It can be a `const` that several riders share, and changed for one of them:
/// `PRESSURE.jump(1.0)`, or `PRESSURE.window::<128>()` for another size.
///
/// A check that needs a window does not compile without one:
///
/// ```compile_fail,E0080
/// let checks = surf::watch::Checks::<f32>::new().shift(1.0);
/// ```
///
/// ```
/// let checks = surf::watch::Checks::<f32>::new().window::<64>().shift(1.0);
/// ```
#[derive(Clone, Copy, Debug)]
#[must_use = "it does nothing until a rider is watched with it"]
pub struct Checks<T, const N: usize = 0> {
    finite: bool,
    range: Option<(T, T)>,
    jump: Option<T>,
    interval: Option<Duration>,
    clock: bool,
    calm: u16,
    spread: Option<(T, T)>,
    shift: Option<T>,
    scale: Option<T>,
    normal: Normal<T>,
    floor: Option<T>,
}

/// What a window is compared with.
#[derive(Clone, Copy, Debug)]
enum Normal<T> {
    Learned,
    /// Median and noise.
    Known(T, T),
    Previous,
}

impl<T: Copy> Checks<T> {
    /// No checks at all.
    pub const fn new() -> Self {
        Self {
            finite: false,
            range: None,
            jump: None,
            interval: None,
            clock: false,
            calm: 10,
            spread: None,
            shift: None,
            scale: None,
            normal: Normal::Learned,
            floor: None,
        }
    }
}

impl<T: Copy> Default for Checks<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy, const N: usize> Checks<T, N> {
    /// Compiles only if there is a window.
    const WINDOW: () = assert!(N > 0, "call `window` before this check");

    /// Keeps the last `SIZE` readings for the checks that need them. At least 8.
    ///
    /// Call it again to change the size. All other settings stay.
    pub const fn window<const SIZE: usize>(self) -> Checks<T, SIZE> {
        const { assert!(SIZE >= 8, "a window needs at least 8 readings") };
        Checks {
            finite: self.finite,
            range: self.range,
            jump: self.jump,
            interval: self.interval,
            clock: self.clock,
            calm: self.calm,
            spread: self.spread,
            shift: self.shift,
            scale: self.scale,
            normal: self.normal,
            floor: self.floor,
        }
    }

    /// Warns about NaN and infinity.
    pub const fn finite(mut self) -> Self {
        self.finite = true;
        self
    }

    /// Warns about readings outside of `low..=high`. NaN is in no range.
    pub const fn range(mut self, low: T, high: T) -> Self {
        self.range = Some((low, high));
        self
    }

    /// Warns if a reading differs by more than `most` from the one before.
    pub const fn jump(mut self, most: T) -> Self {
        self.jump = Some(most);
        self
    }

    /// Warns if the time between two readings is more than `longest`.
    ///
    /// It can only be noticed when the next reading arrives. To notice a sensor that has died, use
    /// [`Timeout`](crate::time::Timeout) or
    /// [`trip_if_idle`](crate::halt::Guarded::trip_if_idle).
    pub const fn interval(mut self, longest: Duration) -> Self {
        self.interval = Some(longest);
        self
    }

    /// Warns about a timestamp before that of the last reading.
    pub const fn clock(mut self) -> Self {
        self.clock = true;
        self
    }

    /// How many good readings in a row end a warning. The default is 10. Checks of a window
    /// end when a whole new window was fine.
    pub const fn calm(mut self, readings: u16) -> Self {
        self.calm = readings;
        self
    }

    /// Warns if the standard deviation in a window is outside of `low..=high`.
    ///
    /// Too low means frozen, and too high noisy or full of glitches. A signal that moves on
    /// purpose has a high one too. Use 0 for `low` if a signal may stand still.
    pub const fn spread(mut self, low: T, high: T) -> Self {
        let () = Self::WINDOW;
        self.spread = Some((low, high));
        self
    }

    /// Warns if the median has moved away from normal by more than `levels` times the normal
    /// noise.
    ///
    /// The noise level is an estimate of the standard deviation that ignores outliers. See the
    /// [table](self#window-size) for the smallest useful limits.
    pub const fn shift(mut self, levels: T) -> Self {
        let () = Self::WINDOW;
        self.shift = Some(levels);
        self
    }

    /// Warns if the noise is more than `factor` times the normal one, or less than the same
    /// fraction of it. Glitches do not count as noise.
    pub const fn scale(mut self, factor: T) -> Self {
        let () = Self::WINDOW;
        self.scale = Some(factor);
        self
    }

    /// States the normal median and noise, so that nothing has to be learned.
    pub const fn normal(mut self, median: T, noise: T) -> Self {
        let () = Self::WINDOW;
        self.normal = Normal::Known(median, noise);
        self
    }

    /// Compares each window with the one before, for signals that move.
    pub const fn versus_previous(mut self) -> Self {
        let () = Self::WINDOW;
        self.normal = Normal::Previous;
        self
    }

    /// Takes the noise to be at least this much.
    ///
    /// Needed if the steps of the sensor are larger than its noise. The readings then stand still
    /// most of the time, and every step would look enormous. Half a step is a good value.
    pub const fn noise_floor(mut self, noise: T) -> Self {
        let () = Self::WINDOW;
        self.floor = Some(noise);
        self
    }

    /// Panics if a limit makes no sense.
    fn verify(&self)
    where
        T: Float,
    {
        let (zero, one) = (T::zero(), T::one());
        let ordered = |pair: Option<(T, T)>| pair.is_none_or(|(low, high)| low <= high);
        assert!(ordered(self.range), "the range is empty");
        assert!(ordered(self.spread), "the limits of the spread are swapped");
        assert!(
            self.jump.is_none_or(|most| most >= zero),
            "a jump has no sign"
        );
        assert!(
            self.shift.is_none_or(|most| most > zero),
            "a shift needs a positive limit"
        );
        assert!(
            self.scale.is_none_or(|f| f > one),
            "a scale needs a factor above 1"
        );
        assert!(
            self.floor.is_none_or(|noise| noise >= zero),
            "noise cannot be negative"
        );
        if let Normal::Known(median, noise) = self.normal {
            let valid = median.is_finite() && noise >= zero;
            assert!(valid, "this is not a normal state");
        }
    }
}

/// The kinds of checks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
#[non_exhaustive]
pub enum Check {
    /// See [`Checks::finite`]. The value is the reading.
    Finite,
    /// See [`Checks::range`]. The value is the reading.
    Range,
    /// See [`Checks::jump`]. The value is the difference to the reading before.
    Jump,
    /// See [`Checks::interval`]. The value is in seconds.
    Interval,
    /// See [`Checks::clock`]. The value is how far back it went, in seconds.
    Clock,
    /// See [`Checks::spread`]. The value is the standard deviation.
    Spread,
    /// See [`Checks::shift`]. The value is in noise levels, and negative if it went down.
    Shift,
    /// See [`Checks::scale`]. The value is the noise compared with the normal one.
    Scale,
}

/// Something is out of bounds, or no longer.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct Warning {
    /// Which rider, by the name given to [`Rider::watched`](crate::Rider::watched).
    pub source: Name,
    /// Which check.
    pub check: Check,
    /// Which number of the reading, such as the axis. 0 if there is only one.
    pub number: u8,
    /// `true` when it begins, and `false` when it is over.
    pub active: bool,
    /// What was measured. See [`Check`] for the meaning.
    pub value: f32,
    /// The limit that this is compared with.
    pub limit: f32,
}

impl fmt::Display for Warning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            source,
            check,
            number,
            value,
            limit,
            ..
        } = self;
        write!(f, "{source}")?;
        if *number > 0 {
            write!(f, "[{number}]")?;
        }
        if self.active {
            write!(f, ": {check:?} is {value:.3}, limit {limit:.3}")
        } else {
            write!(f, ": {check:?} is fine again")
        }
    }
}

/// The longest name of a watched rider.
const LONGEST: usize = 24;

/// The name of a watched rider. It behaves like a `&str`.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Name {
    bytes: [u8; LONGEST],
    size: u8,
}

impl Name {
    /// `None` if the name has more than 24 bytes.
    #[must_use]
    pub const fn new(name: &str) -> Option<Self> {
        let name = name.as_bytes();
        if name.len() > LONGEST {
            return None;
        }
        let mut bytes = [0; LONGEST];
        let (start, _) = bytes.split_at_mut(name.len());
        start.copy_from_slice(name);
        #[expect(
            clippy::cast_possible_truncation,
            reason = "`LONGEST` is far below 256"
        )]
        let size = name.len() as u8;
        Some(Self { bytes, size })
    }
}

impl Deref for Name {
    type Target = str;

    fn deref(&self) -> &str {
        core::str::from_utf8(&self.bytes[..usize::from(self.size)]).unwrap_or("?")
    }
}

impl fmt::Display for Name {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self)
    }
}

impl fmt::Debug for Name {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&**self, f)
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Name {
    fn format(&self, f: defmt::Formatter<'_>) {
        defmt::write!(f, "{=str}", self);
    }
}

#[cfg(feature = "black-box")]
impl serde::Serialize for Name {
    fn serialize<S: serde::Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        to.serialize_str(self)
    }
}

#[cfg(feature = "black-box")]
impl<'de> serde::Deserialize<'de> for Name {
    fn deserialize<D: serde::Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        let name = <&str>::deserialize(from)?;
        Self::new(name).ok_or_else(|| serde::de::Error::custom("the name is too long"))
    }
}

#[cfg(feature = "stream")]
impl postcard_schema::Schema for Name {
    const SCHEMA: &'static postcard_schema::schema::NamedType =
        &postcard_schema::schema::NamedType {
            name: "Name",
            ty: &postcard_schema::schema::DataModelType::String,
        };
}

mod sealed {
    pub trait Sealed {}
    impl Sealed for f32 {}
    impl Sealed for f64 {}
    impl<T, const C: usize> Sealed for [T; C] {}
}

/// `f32` or `f64`.
pub trait Float: sealed::Sealed + FloatCore + fmt::Debug {
    #[doc(hidden)]
    fn from_f64(value: f64) -> Self;
    #[doc(hidden)]
    fn to_f32(self) -> f32;
}

impl Float for f32 {
    #[expect(
        clippy::cast_possible_truncation,
        reason = "fewer digits are what `f32` means"
    )]
    fn from_f64(value: f64) -> Self {
        value as Self
    }

    fn to_f32(self) -> f32 {
        self
    }
}

impl Float for f64 {
    fn from_f64(value: f64) -> Self {
        value
    }

    #[expect(
        clippy::cast_possible_truncation,
        reason = "warnings carry `f32` on purpose"
    )]
    fn to_f32(self) -> f32 {
        self as f32
    }
}

/// The numbers of a reading: an array of `f32` or `f64`.
pub trait Numbers: sealed::Sealed {
    #[doc(hidden)]
    type Number: Float;
    #[doc(hidden)]
    type Each<S>: AsMut<[S]>;
    #[doc(hidden)]
    fn each<S>(make: impl FnMut() -> S) -> Self::Each<S>;
    #[doc(hidden)]
    fn list(&self) -> &[Self::Number];
}

impl<T: Float, const C: usize> Numbers for [T; C] {
    type Number = T;
    type Each<S> = [S; C];

    fn each<S>(mut make: impl FnMut() -> S) -> [S; C] {
        const { assert!(C <= 256, "too many numbers to be watched") };
        core::array::from_fn(|_| make())
    }

    fn list(&self) -> &[T] {
        self
    }
}

/// Something that can be watched.
///
/// Numbers, arrays of them, [`Uncertain`] numbers and `nalgebra` vectors can be. For your own
/// types, say which numbers matter:
///
/// ```
/// use surf::watch::Readings;
///
/// struct Motion {
///     acceleration: [f32; 3],
///     temperature: i16,
/// }
///
/// impl Readings for Motion {
///     type Numbers = [f32; 4];
///
///     fn numbers(&self) -> [f32; 4] {
///         let [x, y, z] = self.acceleration;
///         [x, y, z, self.temperature.into()]
///     }
/// }
/// ```
pub trait Readings {
    /// `[f32; C]` or `[f64; C]`.
    type Numbers: Numbers;

    /// The numbers to be watched, always in the same order.
    fn numbers(&self) -> Self::Numbers;
}

/// The type of the limits for a reading.
type NumberOf<V> = <<V as Readings>::Numbers as Numbers>::Number;

macro_rules! readings {
    ($number:ty: $($type:ty)+) => {
        $(
            impl Readings for $type {
                type Numbers = [$number; 1];

                fn numbers(&self) -> [$number; 1] {
                    [(*self).into()]
                }
            }

            impl<const C: usize> Readings for [$type; C] {
                type Numbers = [$number; C];

                fn numbers(&self) -> [$number; C] {
                    self.map(Into::into)
                }
            }
        )+
    };
}

readings!(f32: f32 i8 u8 i16 u16);
readings!(f64: f64 i32 u32);

/// Watches the value. For the uncertainty, watch a type of your own.
impl<T: Readings> Readings for Uncertain<T> {
    type Numbers = T::Numbers;

    fn numbers(&self) -> T::Numbers {
        self.value.numbers()
    }
}

#[cfg(feature = "nalgebra")]
impl<T: Float + nalgebra::Scalar, const C: usize> Readings for nalgebra::SVector<T, C> {
    type Numbers = [T; C];

    fn numbers(&self) -> [T; C] {
        (*self).into()
    }
}

/// Whether a check fails right now.
#[derive(Clone, Copy, Default)]
struct Alarm {
    active: bool,
    /// Good ones in a row.
    good: u16,
}

impl Alarm {
    /// Returns `Some` if it begins or ends.
    fn update(&mut self, bad: bool, needed: u16) -> Option<bool> {
        if bad {
            self.good = 0;
            return (!core::mem::replace(&mut self.active, true)).then_some(true);
        }
        self.good = self.good.saturating_add(1);
        (self.active && self.good >= needed).then(|| {
            self.active = false;
            false
        })
    }
}

/// A warning without the parts that are the same for all.
#[derive(Clone, Copy)]
struct Change {
    check: Check,
    active: bool,
    value: f32,
    limit: f32,
}

/// Judgements per window.
const HOPS: usize = 4;

/// Everything about one of the numbers.
struct Axis<T, const N: usize> {
    window: [T; N],
    /// Where the next reading goes, and how many there are.
    next: usize,
    filled: usize,
    /// Readings since the last judgement.
    fresh: usize,
    /// How many judgements there were, as far as that matters.
    judged: usize,
    last: Option<T>,
    /// Median and noise of some windows before.
    past: [(T, T); HOPS],
    /// The normal median and noise, once they are known.
    normal: Option<(T, T)>,
    alarms: [Alarm; 6],
}

/// Median and noise of values that are all finite. It changes their order.
fn median_and_noise<T: Float>(values: &mut [T]) -> (T, T) {
    fn median<T: Float>(values: &mut [T]) -> T {
        // They can all be compared, since they are finite.
        values.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
        let half = values.len() / 2;
        if values.len() % 2 == 1 {
            values[half]
        } else {
            // Not the sum, which could overflow.
            values[half - 1] + (values[half] - values[half - 1]) / T::from_f64(2.0)
        }
    }

    let center = median(values);
    for value in &mut *values {
        *value = (*value - center).abs();
    }
    // The factors turn both into the standard deviation if the noise is Gaussian.
    let noise = median(values) * T::from_f64(1.4826);
    if noise > T::zero() {
        return (center, noise);
    }
    // More than half of the readings are the same. The average distance still says something.
    let sum = values.iter().fold(T::zero(), |sum, value| sum + *value);
    let count = T::from_f64(values.len() as f64);
    (center, sum / count * T::from_f64(1.2533))
}

fn variance<T: Float>(values: &[T]) -> T {
    let count = T::from_f64(values.len() as f64);
    let mean = values.iter().fold(T::zero(), |sum, v| sum + *v / count);
    let square = |v: &T| (*v - mean) * (*v - mean);
    values.iter().fold(T::zero(), |sum, v| sum + square(v)) / (count - T::one())
}

/// Newton's method. Only used for what a warning says, so it does not have to be fast.
fn sqrt<T: Float>(value: T) -> T {
    if !value.is_finite() || value <= T::zero() {
        return value.max(T::zero());
    }
    let mut root = value.max(T::one());
    loop {
        let next = (root + value / root) / T::from_f64(2.0);
        if next >= root {
            return root;
        }
        root = next;
    }
}

impl<T: Float, const N: usize> Axis<T, N> {
    const HOP: usize = N.div_ceil(HOPS);

    fn new() -> Self {
        Self {
            window: [T::zero(); N],
            next: 0,
            filled: 0,
            fresh: 0,
            judged: 0,
            last: None,
            past: [(T::zero(), T::zero()); HOPS],
            normal: None,
            alarms: [Alarm::default(); 6],
        }
    }

    /// Takes a reading, and returns the warnings that begin or end.
    fn check(&mut self, checks: &Checks<T, N>, value: T) -> [Option<Change>; 6] {
        let mut changes = [None; 6];
        let finite = value.is_finite();
        let mut say = |i: usize, check, bad, needed, value: T, limit: T| {
            let change = self.alarms[i].update(bad, needed);
            changes[i] = change.map(|active| Change {
                check,
                active,
                value: value.to_f32(),
                limit: limit.to_f32(),
            });
        };

        if checks.finite {
            let limit = T::max_value();
            say(0, Check::Finite, !finite, checks.calm, value, limit);
        }
        if let Some((low, high)) = checks.range {
            let inside = low <= value && value <= high;
            let limit = if value < low { low } else { high };
            say(1, Check::Range, !inside, checks.calm, value, limit);
        }
        if !finite {
            // It would spoil everything that follows.
            return changes;
        }
        if let Some(most) = checks.jump
            && let Some(last) = self.last
        {
            let jump = value - last;
            say(2, Check::Jump, jump.abs() > most, checks.calm, jump, most);
        }
        self.last = Some(value);

        if N == 0 {
            return changes;
        }
        self.window[self.next] = value;
        self.next = (self.next + 1) % N;
        self.filled = (self.filled + 1).min(N);
        self.fresh += 1;
        if self.filled < N || (self.judged > 0 && self.fresh < Self::HOP) {
            return changes;
        }
        self.fresh = 0;
        let needed = u16::try_from(HOPS).unwrap_or(u16::MAX);

        if let Some((low, high)) = checks.spread {
            // Without square roots as long as everything is fine.
            let variance = variance(&self.window);
            let (frozen, wild) = (variance < low * low, variance > high * high);
            let limit = if frozen { low } else { high };
            let alarm = &mut self.alarms[3];
            if let Some(active) = alarm.update(frozen || wild, needed) {
                changes[3] = Some(Change {
                    check: Check::Spread,
                    active,
                    value: sqrt(variance).to_f32(),
                    limit: limit.to_f32(),
                });
            }
        }
        if checks.shift.is_none() && checks.scale.is_none() {
            self.judged = 1;
            return changes;
        }
        let (median, noise) = median_and_noise(&mut { self.window });
        let noise = noise.max(checks.floor.unwrap_or_else(T::zero));
        let normal = self.normal(checks, median, noise);
        let Some((center, usual)) = normal else {
            return changes;
        };
        let mut say = |i: usize, check, bad, value: T, limit: T| {
            let change = self.alarms[i].update(bad, needed);
            changes[i] = change.map(|active| Change {
                check,
                active,
                value: value.to_f32(),
                limit: limit.to_f32(),
            });
        };
        if let Some(levels) = checks.shift {
            let moved = median - center;
            // Zero noise makes every move infinitely large, but not standing still.
            let moved = if moved == T::zero() {
                moved
            } else {
                moved / usual
            };
            say(4, Check::Shift, moved.abs() > levels, moved, levels);
        }
        if let Some(factor) = checks.scale {
            let ratio = if noise == usual {
                T::one()
            } else {
                noise / usual
            };
            let (more, less) = (ratio > factor, ratio < factor.recip());
            let limit = if less { factor.recip() } else { factor };
            say(5, Check::Scale, more || less, ratio, limit);
        }
        changes
    }

    /// What to compare this window with. `None` until that is known.
    fn normal(&mut self, checks: &Checks<T, N>, median: T, noise: T) -> Option<(T, T)> {
        let count = self.judged;
        // Starting again from zero does no harm.
        self.judged = count.wrapping_add(1);
        match checks.normal {
            Normal::Known(center, usual) => {
                Some((center, usual.max(checks.floor.unwrap_or_else(T::zero))))
            }
            Normal::Previous => {
                // Four judgements ago, none of the readings of this window was there yet.
                let place = &mut self.past[count % HOPS];
                let before = core::mem::replace(place, (median, noise));
                (count >= HOPS).then_some(before)
            }
            Normal::Learned => {
                if self.normal.is_none() && count.is_multiple_of(HOPS) {
                    // Windows that do not overlap.
                    self.past[count / HOPS] = (median, noise);
                    if count / HOPS == HOPS - 1 {
                        // The middle of the four, so that a bad one does not matter.
                        let mut medians = self.past.map(|(median, _)| median);
                        let mut noises = self.past.map(|(_, noise)| noise);
                        let (center, _) = median_and_noise(&mut medians);
                        let (usual, _) = median_and_noise(&mut noises);
                        self.normal = Some((center, usual));
                    }
                    return None;
                }
                self.normal
            }
        }
    }
}

/// Makes the checks on one stream of readings.
///
/// [`Rider::watched`](crate::Rider::watched) uses it for you. Use it directly to check
/// something else, such as a recording.
pub struct Monitor<V: Readings, const N: usize = 0> {
    source: Name,
    checks: Checks<NumberOf<V>, N>,
    last: Option<Instant>,
    interval: Alarm,
    clock: Alarm,
    axes: <V::Numbers as Numbers>::Each<Axis<NumberOf<V>, N>>,
}

opaque!([V: Readings, const N: usize] Monitor<V, N> as "Monitor", source, checks);

impl<V: Readings, const N: usize> Monitor<V, N> {
    /// Nothing seen yet. `name` says in every warning where it comes from.
    ///
    /// # Panics
    ///
    /// If the name has more than 24 bytes, or if a limit makes no sense, such as a range that
    /// ends before it starts.
    pub fn new(name: &str, checks: Checks<NumberOf<V>, N>) -> Self {
        checks.verify();
        #[expect(
            clippy::expect_used,
            reason = "a documented panic while the program starts"
        )]
        let source = Name::new(name).expect("the name of a watched rider is too long");
        Self {
            source,
            checks,
            last: None,
            interval: Alarm::default(),
            clock: Alarm::default(),
            axes: V::Numbers::each(Axis::new),
        }
    }

    /// Takes a reading, and calls `warn` for everything that begins or ends with it.
    pub fn check(&mut self, reading: &Sample<V>, mut warn: impl FnMut(Sample<Warning>)) {
        let numbers = reading.value.numbers();
        for change in self.time(reading.at).into_iter().flatten() {
            warn(self.warning(reading, 0, change));
        }
        for (i, number) in numbers.list().iter().enumerate() {
            for change in self.axis(i, *number).into_iter().flatten() {
                warn(self.warning(reading, i, change));
            }
        }
    }

    fn warning(&self, reading: &Sample<V>, number: usize, change: Change) -> Sample<Warning> {
        let warning = Warning {
            source: self.source,
            check: change.check,
            number: u8::try_from(number).unwrap_or(u8::MAX),
            active: change.active,
            value: change.value,
            limit: change.limit,
        };
        Sample::new(reading.at, warning).give_or_take(reading.timing.as_duration())
    }

    fn time(&mut self, at: Instant) -> [Option<Change>; 2] {
        let mut changes = [None; 2];
        let Some(last) = self.last.replace(at) else {
            return changes;
        };
        let seconds = |time: Duration| time.as_micros() as f32 / 1e6;
        let calm = self.checks.calm;
        let (passed, back) = (
            at.saturating_duration_since(last),
            last.saturating_duration_since(at),
        );
        if let Some(longest) = self.checks.interval {
            let change = self.interval.update(passed > longest, calm);
            changes[0] = change.map(|active| Change {
                check: Check::Interval,
                active,
                value: seconds(passed),
                limit: seconds(longest),
            });
        }
        if self.checks.clock {
            let change = self.clock.update(back > Duration::MIN, calm);
            changes[1] = change.map(|active| Change {
                check: Check::Clock,
                active,
                value: seconds(back),
                limit: 0.0,
            });
        }
        changes
    }

    fn axis(&mut self, i: usize, value: NumberOf<V>) -> [Option<Change>; 6] {
        self.axes.as_mut()[i].check(&self.checks, value)
    }
}

/// An output whose readings are watched. Made by [`Rider::watched`](crate::Rider::watched).
pub struct Watching<O, W, V: Readings, const N: usize> {
    output: O,
    warnings: W,
    monitor: Monitor<V, N>,
}

opaque!([O, W, V: Readings, const N: usize] Watching<O, W, V, N> as "Watching", monitor);

impl<O, W, V, const N: usize> Sink<Sample<V>> for Watching<O, W, V, N>
where
    O: Sink<Sample<V>>,
    W: Sink<Sample<Warning>>,
    V: Readings,
{
    async fn put(&mut self, reading: Sample<V>) {
        // Like `Monitor::check`, but it can wait for room. It works on one number at a time, so
        // that few changes have to be kept meanwhile.
        for change in self.monitor.time(reading.at).into_iter().flatten() {
            let warning = self.monitor.warning(&reading, 0, change);
            self.warnings.put(warning).await;
        }
        let count = reading.value.numbers().list().len();
        for i in 0..count {
            let number = reading.value.numbers().list()[i];
            for change in self.monitor.axis(i, number).into_iter().flatten() {
                let warning = self.monitor.warning(&reading, i, change);
                self.warnings.put(warning).await;
            }
        }
        self.output.put(reading).await;
    }
}

impl<O: SafeState, W, V: Readings, const N: usize> SafeState for Watching<O, W, V, N> {
    async fn make_safe(&mut self) {
        self.output.make_safe().await;
    }
}

impl<I, R, O> Rider<I, R, O>
where
    I: Source,
    R: Ride<I::Item>,
    O: Sink<R::Out>,
{
    /// Checks everything that this rider puts out, and sends a [`Warning`] to `warnings` when
    /// something is out of bounds. See [`watch`](crate::watch).
    ///
    /// The readings go on as they are. Call this before
    /// [`guarded_by`](Self::guarded_by).
    ///
    /// If `warnings` can block, a full one holds up the rider, so choose
    /// [`Overflow::DropOldest`](crate::wave::Overflow::DropOldest).
    ///
    /// # Panics
    ///
    /// If `name` has more than 24 bytes, or if a limit makes no sense, such as a range that ends
    /// before it starts.
    pub fn watched<V, W, const N: usize>(
        self,
        name: &str,
        warnings: W,
        checks: Checks<NumberOf<V>, N>,
    ) -> Rider<I, R, Watching<O, W, V, N>>
    where
        V: Readings,
        R: Ride<I::Item, Out = Sample<V>>,
        W: Sink<Sample<Warning>>,
    {
        Rider {
            input: self.input,
            logic: self.logic,
            output: Watching {
                output: self.output,
                warnings,
                monitor: Monitor::new(name, checks),
            },
        }
    }
}
