//! Translate another clock's timestamps into local time, with an error bound.
//!
//! Many sensors, and every second chip, stamp data with their own counter. It
//! started at a different moment, it runs slightly fast or slow, and that rate
//! wanders with temperature. [`Synced`] turns such data into ordinary
//! [`Sample`]s that [`Align`](crate::align::Align) can use.
//!
//! ```
//! use embassy_time::{Duration, Instant};
//! use surf::{Ride, clock::{ClockSpec, Stamped, Synced}};
//!
//! let ms = Duration::from_millis;
//! // A 1 MHz, 32-bit counter. Both crystals together are within 100 ppm.
//! let spec = ClockSpec::new(1_000_000, 32, 100);
//! // Readings reach us 0 to 2 ms after they are stamped. Accept 1.5 ms of doubt.
//! let mut synced = Synced::new(spec, ms(0)..=ms(2), Duration::from_micros(1_500));
//!
//! let sample = synced.ride(Stamped {
//!     ticks: 77_000_000,
//!     received: Instant::from_millis(500),
//!     value: 21.5,
//! });
//! // It happened between 498 and 500 ms.
//! assert_eq!(sample.unwrap().at.as_millis(), 499);
//! ```
//!
//! # How it works
//!
//! Every [`Fix`] proves something: a reply cannot arrive before it was sent. So a
//! fix confines "local time when the counter showed `n`" to an interval. Between
//! fixes the interval widens at the rate the two crystals can disagree. Each new fix
//! is intersected with it, and pairs of distant fixes narrow down the rate as well.
//!
//! This gives a hard bound instead of an average. Averaging is the wrong tool here,
//! because delays only ever go one way: a late message shifts an average, but only
//! gives a looser interval, which changes nothing.
//!
//! # Which fixes to use
//!
//! | You have | Use | Error is about |
//! |---|---|---|
//! | a sync pulse or data-ready pin | [`Fix::one_way`] with the stamping latency | half the latency |
//! | a counter you can read, or a chip that replies | [`Fix::exchange`] | half the round trip |
//! | only stamped data | none, [`Synced`] uses the data itself | half the spread in delay, or better |
//!
//! # The bound is only as good as the numbers you give it
//!
//! It holds if the clock stays within its [`ClockSpec`] and the delays stay within
//! the range you state. If those are wrong the bound is wrong. Often that surfaces as
//! two fixes that cannot both be true, and then sync starts over rather than
//! continuing on bad data. Keep the delay range honest: a *minimum* that is too high
//! shifts every timestamp, and no amount of data can reveal it.
//!
//! The arithmetic uses `f64`, which is done in software on most microcontrollers.

#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    reason = "timestamps stay far below 2^63, and raw counters wrap around on purpose"
)]

use core::ops::RangeInclusive;

use embassy_time::{Duration, Instant, TICK_HZ};
use num_traits::float::FloatCore;

use crate::{Counter, Either, Ride, Sample, counter::Dropped};

/// What the datasheets promise about a remote clock, relative to the local one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClockSpec {
    /// Nominal length of a remote tick, in local ticks.
    tick: f64,
    /// Counter values before it rolls over, or `None` if it never does.
    rollover: Option<i64>,
    /// How much longer or shorter than nominal a tick can be at most, as a fraction.
    tolerance: f64,
    /// Fastest change of that, as a fraction per local tick, while the remote clock ticks at its
    /// nominal rate.
    wander: f64,
}

impl ClockSpec {
    /// A counter that ticks `hz` times per second and is `bits` wide.
    ///
    /// `tolerance_ppm` is how far off the frequency can be at most, as datasheets state it, between
    /// the two clocks. Add the figures for both, over the full temperature range. Crystals are
    /// typically tens of ppm each. Oscillators inside sensors can be off by several percent
    /// (10 000 ppm is 1%).
    ///
    /// # Panics
    ///
    /// If `hz` or `bits` is zero, or the tolerance is 100% or more.
    #[must_use]
    pub const fn new(hz: u32, bits: u32, tolerance_ppm: u32) -> Self {
        assert!(hz > 0 && bits > 0, "a clock needs a rate and a width");
        assert!(tolerance_ppm < 1_000_000, "tolerance must be below 100%");
        Self {
            tick: TICK_HZ as f64 / hz as f64,
            rollover: if bits < 62 { Some(1 << bits) } else { None },
            // A clock that is 5 % slow has ticks that are 5.26 % longer.
            tolerance: tolerance_ppm as f64 / (1_000_000 - tolerance_ppm) as f64,
            // Without a promise the rate may jump, so nothing can be learned about it.
            wander: 1e30,
        }
    }

    /// Promises that the rate changes by at most this much per second.
    ///
    /// This lets sync learn the actual rate, which keeps the error small when fixes
    /// are far apart. Estimate it as the crystal's worst ppb per °C times the fastest
    /// temperature change in °C per second, for both clocks together. If in doubt,
    /// leave it out: sync then assumes the full tolerance at all times.
    #[must_use]
    pub const fn with_wander(mut self, ppb_per_second: u32) -> Self {
        // This is stored per nominal tick of the remote clock, and for the length of its ticks. Both
        // make a difference if that clock is slow: its length is 1 / frequency, which changes by
        // the square of the length, and more time passes until it has ticked as often.
        let longest = 1.0 + self.tolerance;
        self.wander = ppb_per_second as f64 * 1e-9 / TICK_HZ as f64 * longest * longest * longest;
        self
    }

    /// The longest a remote tick can last, in local ticks.
    fn longest_tick(&self) -> f64 {
        self.tick * (1.0 + self.tolerance)
    }
}

/// Evidence that ties the remote counter to local time.
///
/// Counter values are raw, exactly as read. Rollover is handled for you.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
pub struct Fix {
    /// The counter showed `first`, at `not_before` or later.
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    not_before: Instant,
    first: u64,
    /// The counter showed `last`, at `not_after` or earlier. `last` follows `first`.
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    not_after: Instant,
    last: u64,
}

impl Fix {
    /// One event seen by both clocks: remotely at `ticks`, and here at `received`,
    /// which was later by somewhere between the two ends of `delay`.
    ///
    /// For a sync pulse the delay is your interrupt latency, or zero with hardware
    /// input capture. For a message it is the transfer time.
    #[must_use]
    pub const fn one_way(ticks: u64, received: Instant, delay: RangeInclusive<Duration>) -> Self {
        Self {
            not_before: received.saturating_sub(*delay.end()),
            first: ticks,
            not_after: received.saturating_sub(*delay.start()),
            last: ticks,
        }
    }

    /// A request and its reply, as in NTP.
    ///
    /// `sent` and `received` are local. `arrived` and `replied` are remote, for the
    /// request arriving and the reply leaving. When reading a counter register, pass
    /// its value for both. Needs no assumption about the delays at all.
    #[must_use]
    pub const fn exchange(sent: Instant, arrived: u64, replied: u64, received: Instant) -> Self {
        Self {
            not_before: sent,
            first: arrived,
            not_after: received,
            last: replied,
        }
    }
}

/// What a [`Fix`] did to a [`ClockSync`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum FixOutcome {
    /// It was the first one.
    Started,
    /// It agrees with what was known, and may have improved it.
    Agreed,
    /// It cannot be true together with the earlier fixes. The remote clock probably
    /// restarted, or it broke its [`ClockSpec`]. Everything learned is discarded and
    /// sync starts over from this fix.
    Restarted,
}

/// A remote timestamp in local time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LocalTime {
    /// The best estimate: the middle of the possible range.
    pub at: Instant,
    /// The true time is at most this far from `at`, in either direction.
    pub error: Duration,
}

/// A closed range.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
struct Span {
    lo: f64,
    hi: f64,
}

impl Span {
    fn width(self) -> f64 {
        self.hi - self.lo
    }

    fn and(self, other: Self) -> Option<Self> {
        let (lo, hi) = (self.lo.max(other.lo), self.hi.min(other.hi));
        (lo <= hi).then_some(Self { lo, hi })
    }

    fn shift(self, by: f64) -> Self {
        Self {
            lo: self.lo + by,
            hi: self.hi + by,
        }
    }
}

/// When the counter reached `ticks`, in local ticks relative to `base`.
///
/// Keeping `base` as an integer keeps the floats small, and so precise, however
/// long the system runs.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
struct Anchor {
    ticks: i64,
    base: i64,
    when: Span,
}

impl Anchor {
    /// `when`, relative to another base.
    fn relative_to(&self, base: i64) -> Span {
        self.when.shift((self.base - base) as f64)
    }
}

#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
struct State {
    now: Anchor,
    /// Rate error at `now`.
    skew: Span,
    /// An older anchor to measure the rate against.
    past: Anchor,
}

/// Tracks the relation between a remote clock and the local one.
///
/// This is the engine behind [`Synced`]. Use it directly when you need the error of
/// each timestamp, or want to translate something other than samples.
#[derive(Clone, Debug)]
pub struct ClockSync {
    spec: ClockSpec,
    state: Option<State>,
}

impl ClockSync {
    /// A clock nothing is known about yet, except its specification.
    #[must_use]
    pub const fn new(spec: ClockSpec) -> Self {
        Self { spec, state: None }
    }

    /// Takes a fix into account. Fixes may arrive somewhat out of order.
    pub fn observe(&mut self, fix: &Fix) -> FixOutcome {
        let known = self.state.is_some();
        let near = midpoint(fix.not_before, fix.not_after);
        let refined = self
            .unroll(fix.last, near)
            .and_then(|ticks| self.refine(self.anchor(fix, ticks)));
        let agreed = refined.is_some();
        self.state = refined.or_else(|| {
            let now = self.anchor(fix, fix.last as i64);
            Some(State {
                now,
                skew: self.full_skew(),
                past: now,
            })
        });
        match (known, agreed) {
            (false, _) => FixOutcome::Started,
            (true, true) => FixOutcome::Agreed,
            (true, false) => FixOutcome::Restarted,
        }
    }

    /// When the counter showed `ticks`, given that this was close to `near`.
    ///
    /// `near` only resolves rollover, so it may be off by almost half a rollover
    /// period. The time a reading was received is usually good enough.
    ///
    /// Returns `None` before the first fix, or if it has been so long since the last
    /// one that the rollover count is uncertain.
    #[must_use]
    pub fn local(&self, ticks: u64, near: Instant) -> Option<LocalTime> {
        let state = self.state.as_ref()?;
        let when = self.predict(state, self.unroll(ticks, near)?);
        // A tick lasts a while, and the event may be anywhere inside it.
        let hi = when.hi + self.spec.longest_tick();
        let middle = FloatCore::round(f64::midpoint(when.lo, hi));
        let error = FloatCore::ceil(f64::max(hi - middle, middle - when.lo));
        let at = u64::try_from(state.now.base + middle as i64).ok()?;
        Some(LocalTime {
            at: Instant::from_ticks(at),
            error: Duration::from_ticks(error as u64),
        })
    }

    /// The range the remote clock's rate error must lie in, in ppm. Positive means
    /// that it runs slow: its ticks last longer than nominal.
    #[must_use]
    pub fn skew_ppm(&self) -> Option<RangeInclusive<f64>> {
        let skew = self.state.as_ref()?.skew;
        Some(skew.lo * 1e6..=skew.hi * 1e6)
    }

    fn full_skew(&self) -> Span {
        Span {
            lo: -self.spec.tolerance,
            hi: self.spec.tolerance,
        }
    }

    /// Turns a fix into a range for the moment the counter reached `ticks`, which is
    /// the unrolled value of `fix.last`.
    fn anchor(&self, fix: &Fix, ticks: i64) -> Anchor {
        let base = fix.not_after.as_ticks() as i64;
        // The remote side was busy for this long between the two readings.
        let busy = match self.spec.rollover {
            Some(period) => (fix.last as i64)
                .wrapping_sub(fix.first as i64)
                .rem_euclid(period),
            None => fix.last.wrapping_sub(fix.first) as i64,
        } as f64
            * self.spec.tick;
        let not_before = (fix.not_before.as_ticks() as i64 - base) as f64;
        // Clocks truncate. A counter showing `n` reached it up to one tick ago, and a
        // local stamp of `t` means anything before `t + 1`. The last term covers rounding.
        let when = Span {
            lo: not_before + busy * (1.0 - self.spec.tolerance) - self.spec.longest_tick() - 1e-6,
            hi: 1.0 + 1e-6,
        };
        Anchor { ticks, base, when }
    }

    /// How far `span` can have moved after `elapsed` nominal local ticks (>= 0).
    fn advance(&self, span: Span, skew: Span, elapsed: f64) -> Span {
        let ClockSpec {
            tolerance, wander, ..
        } = self.spec;
        // The rate drifts away linearly at worst, so its effect grows as the square.
        let drift = wander * elapsed * elapsed / 2.0;
        let slowest = (elapsed * skew.lo - drift).max(-elapsed * tolerance);
        let fastest = (elapsed * skew.hi + drift).min(elapsed * tolerance);
        Span {
            lo: span.lo + elapsed + slowest,
            hi: span.hi + elapsed + fastest,
        }
    }

    /// When the counter showed `ticks`, relative to `state.now.base`.
    fn predict(&self, state: &State, ticks: i64) -> Span {
        let elapsed = (ticks - state.now.ticks) as f64 * self.spec.tick;
        if elapsed >= 0.0 {
            return self.advance(state.now.when, state.skew, elapsed);
        }
        // Going back is going forward with the ends swapped.
        let moved = self.advance(Span { lo: 0.0, hi: 0.0 }, state.skew, -elapsed);
        Span {
            lo: state.now.when.lo - moved.hi,
            hi: state.now.when.hi - moved.lo,
        }
    }

    /// Undoes rollover: of all values that look like `raw`, picks the one closest to
    /// what the counter should have shown at `near`.
    fn unroll(&self, raw: u64, near: Instant) -> Option<i64> {
        let state = self.state.as_ref()?;
        let Some(period) = self.spec.rollover else {
            return Some(raw as i64);
        };
        let elapsed = (near.as_ticks() as i64 - state.now.base) as f64 - state.now.when.hi;
        let doubt = state.now.when.width() + elapsed.abs() * self.spec.tolerance * 2.0;
        if doubt / self.spec.tick > period as f64 / 4.0 {
            return None;
        }
        let expected = state.now.ticks + (elapsed / self.spec.tick) as i64;
        let ahead = (raw as i64).wrapping_sub(expected).rem_euclid(period);
        let nearest = if ahead > period / 2 {
            ahead - period
        } else {
            ahead
        };
        Some(expected + nearest)
    }

    /// Combines a new anchor with the state, or `None` if they contradict.
    fn refine(&self, new: Anchor) -> Option<State> {
        let state = self.state.as_ref()?;
        let elapsed = (new.ticks - state.now.ticks) as f64 * self.spec.tick;

        if elapsed < 0.0 {
            // An old fix that arrived late. Bring it forward and keep the present.
            let when = self.advance(new.when, state.skew, -elapsed);
            let when = when.shift((new.base - state.now.base) as f64);
            let when = state.now.when.and(when)?;
            return Some(State {
                now: Anchor { when, ..state.now },
                ..*state
            });
        }

        let predicted = self.predict(state, new.ticks);
        let predicted = predicted.shift((state.now.base - new.base) as f64);
        let now = Anchor {
            when: new.when.and(predicted)?,
            ..new
        };

        // What was known about the rate, loosened by how much it may have changed.
        let change = self.spec.wander * elapsed;
        let aged = Span {
            lo: state.skew.lo - change,
            hi: state.skew.hi + change,
        };
        let mut skew = aged.and(self.full_skew())?;

        // The slope between two anchors is the average rate in between. The present
        // rate differs from it by at most half of the total possible change.
        let mut past = state.past;
        let baseline = (now.ticks - past.ticks) as f64 * self.spec.tick;
        if baseline > 0.0 {
            let then = past.relative_to(now.base);
            let change = self.spec.wander * baseline / 2.0;
            skew = skew.and(Span {
                lo: (now.when.lo - then.hi - baseline) / baseline - change,
                hi: (now.when.hi - then.lo - baseline) / baseline + change,
            })?;
            // Move the old anchor up once wander, not measurement, limits what it can
            // tell us, or when the present is known far better.
            let measurement = now.when.width() + past.when.width();
            if self.spec.wander * baseline * baseline > measurement
                || now.when.width() < past.when.width() / 2.0
            {
                past = now;
            }
        }
        Some(State { now, skew, past })
    }
}

fn midpoint(a: Instant, b: Instant) -> Instant {
    a + Duration::from_ticks(b.saturating_duration_since(a).as_ticks() / 2)
}

/// A value stamped by a remote clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
pub struct Stamped<T> {
    /// The remote counter when the value was measured, exactly as read.
    pub ticks: u64,
    /// Local time when the value was fully received. Read the clock *after* the
    /// transfer, so that it cannot be earlier than the measurement.
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    pub received: Instant,
    /// The value itself.
    pub value: T,
}

/// Logic that turns [`Stamped`] values into [`Sample`]s in local time.
///
/// Every value also serves as a [`Fix`], so this works with no other help. To do
/// better, merge in precise fixes: it accepts `Either<Fix, Stamped<T>>`, which is what
/// [`Merge`](crate::Merge) gives you for a wave of fixes and a wave of values.
///
/// The error of each timestamp goes into [`Sample::timing`], where the Kalman filter picks
/// it up.
///
/// Values whose timestamp is not known to within `max_error` are dropped, so expect
/// silence until sync has settled. Consecutive values more than twice `max_error`
/// apart always come out in order. Put a [`Timeout`](crate::time::Timeout)
/// downstream if losing sync matters.
#[derive(Clone, Debug)]
pub struct Synced {
    clock: ClockSync,
    delay: (Duration, Duration),
    max_error: Duration,
    dropped: Dropped,
}

impl Synced {
    /// `delay` is how long a value can take from being stamped to being received,
    /// including time spent in the sensor's FIFO.
    ///
    /// It is also how a restarted sensor is noticed: its timestamps suddenly claim a
    /// delay outside this range. The range must be shorter than half a rollover period.
    ///
    /// Choose `max_error` from the signal: a timing error of `e` costs `e` times the
    /// signal's rate of change.
    ///
    /// It must also be reachable, or nothing ever comes out. From the data alone, the
    /// error settles near half the slack in `delay`: how far the stated range extends
    /// beyond the delays that really occur, at both ends together. Half the whole range
    /// is reached at once. To get lower, state a tighter range or merge in fixes.
    ///
    /// # Panics
    ///
    /// If the delay can reach half a rollover period.
    #[must_use]
    pub fn new(spec: ClockSpec, delay: RangeInclusive<Duration>, max_error: Duration) -> Self {
        if let Some(period) = spec.rollover {
            let half = period as f64 * spec.tick * (1.0 - spec.tolerance) / 2.0;
            assert!(
                (delay.end().as_ticks() as f64) < half,
                "the counter rolls over too fast for this delay"
            );
        }
        Self {
            clock: ClockSync::new(spec),
            delay: (*delay.start(), *delay.end()),
            max_error,
            dropped: Dropped::NOWHERE,
        }
    }
}

impl Synced {
    /// Counts readings that are dropped, because their time is not known well
    /// enough, or not at all yet.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.dropped = Dropped(Some(counter));
        self
    }

    /// Translates a value's timestamp, or drops it.
    fn translate<T>(&mut self, input: Stamped<T>) -> Option<Sample<T>> {
        let (shortest, longest) = self.delay;
        let fix = Fix::one_way(input.ticks, input.received, shortest..=longest);
        self.clock.observe(&fix);
        let near = midpoint(fix.not_before, fix.not_after);
        let time = self.clock.local(input.ticks, near)?;
        (time.error <= self.max_error)
            .then_some(Sample::new(time.at, input.value).give_or_take(time.error))
    }
}

impl<T> Ride<Stamped<T>> for Synced {
    type Out = Sample<T>;

    fn ride(&mut self, input: Stamped<T>) -> Option<Sample<T>> {
        let output = self.translate(input);
        self.dropped.unless(output)
    }
}

impl<T> Ride<Either<Fix, Stamped<T>>> for Synced {
    type Out = Sample<T>;

    fn ride(&mut self, input: Either<Fix, Stamped<T>>) -> Option<Sample<T>> {
        match input {
            Either::First(fix) => {
                self.clock.observe(&fix);
                None
            }
            Either::Second(stamped) => self.ride(stamped),
        }
    }
}

/// What [`Synced`] remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct SyncState(Option<State>);

#[cfg(feature = "black-box")]
impl crate::black_box::Memory for Synced {
    type State = SyncState;

    fn state(&self) -> SyncState {
        SyncState(self.clock.state)
    }

    fn restore(&mut self, state: SyncState) {
        self.clock.state = state.0;
    }
}
