//! Put sensors with different rates, phases and jitter on one timeline.
//!
//! ```
//! # #[cfg(feature = "std")] {
//! use embassy_time::{Duration, Instant};
//! use surf::{Angle, Rider, Pass, Sample, align::{Align, Averaged, Point}};
//! use surf::replay::{Collect, Replay, run_until_stalled};
//!
//! let ms = Duration::from_millis;
//! let at = Instant::from_millis;
//! // A gyro every 5 ms and a compass every 40 ms, 7 ms out of step.
//! let gyro = (0..40).map(|i| Sample::new(at(i * 5), 0.5_f32));
//! let compass = (0..5).map(|i| Sample::new(at(7 + i * 40), Angle(0.1 * i as f32)));
//!
//! let mut rows: Vec<Sample<(f32, Angle<f32>)>> = Vec::new();
//! let align = Align::every(ms(20), (
//!     Averaged::new(Replay::new(gyro), ms(10)),
//!     Point::new(Replay::new(compass), ms(80)),
//! ));
//! let rider = Rider::new(align, Pass, Collect(&mut rows));
//! let _ = run_until_stalled(std::pin::pin!(rider.run()));
//!
//! assert_eq!(rows[0].at, at(20));
//! assert_eq!(rows[1].at, at(40));
//! # }
//! ```
//!
//! # What makes it valid
//!
//! - **It never extrapolates.** A row at time `t` waits until every sensor has
//!   reported past `t`. Rows are therefore late by about one period of the slowest
//!   sensor, and they never change afterwards.
//! - **It never bridges a dropout.** You state the longest gap each sensor may be
//!   interpolated across. Times inside a longer gap produce no row at all, which
//!   shows up as a jump in the output timestamps.
//! - **The type decides the math.** See [`Interpolate`].
//! - **Downsampling averages.** Picking points from a fast signal folds vibration
//!   into false slow trends. [`Averaged`] prevents most of that.
//!
//! Rows are for logic that compares sensors at one instant. To estimate a state from
//! noisy sensors, give the `kalman` module the raw readings instead.
//!
//! # What it needs from you
//!
//! - **One clock.** Every timestamp must come from the same clock. If a sensor or a
//!   second chip stamps its own data, translate it first with
//!   [`Synced`](crate::clock::Synced).
//! - **Honest timestamps.** Remove known delays with
//!   [`Latency`](crate::ops::Latency) and stamp as close to the measurement as you
//!   can. Jitter of `j` in a timestamp costs `j` times the rate of change.
//! - **Fast enough sampling.** For a signal with peak curvature `c`, a straight line
//!   across a gap `g` is off by at most `c * g * g / 8`. For a sine of amplitude `A`
//!   and frequency `f`, that is `A * (2πfg)² / 8`. Choose `max_gap` from the error
//!   you can accept.
//! - **Deep enough waves.** While the slowest sensor catches up, samples from the
//!   others wait in their waves. Allow at least one slow period of fast samples.

use core::{
    future::{pending, poll_fn},
    pin::pin,
    task::Poll,
};

use embassy_time::{Duration, Instant};

use crate::{Counter, Fraction, Interpolate, Linear, Sample, Source, TimeError, counter::Dropped};

/// One output time, and the period around it.
///
/// Cells tile time exactly: each one ends where the next begins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cell {
    /// Start of the period.
    pub start: Instant,
    /// The output time, in the middle.
    pub at: Instant,
    /// End of the period.
    pub end: Instant,
}

/// Whether a track can answer for a [`Cell`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Readiness {
    /// Newer samples are needed first.
    Waiting,
    /// The value is known.
    Ready,
    /// There will never be a valid value for a cell before this time.
    SkipTo(Instant),
}

/// One sensor's contribution to a row: [`Point`] or [`Averaged`].
///
/// Tuples of up to six tracks are tracks too, which is how rows are formed.
pub trait Track {
    /// What this track contributes.
    type Value;

    /// Whether `cell` can be answered with the samples received so far.
    fn status(&self, cell: &Cell) -> Readiness;

    /// Waits for more data. Called only while [`Readiness::Waiting`]. Cancel safe.
    async fn pull(&mut self, cell: &Cell);

    /// The value for `cell`, and the largest timing error of the samples behind it. Called
    /// only when [`Readiness::Ready`]. `None` means the samples do not determine a value,
    /// and the row is skipped.
    fn value(&self, cell: &Cell) -> Option<(Self::Value, TimeError)>;
}

/// The two samples around the time of interest. This is all the history needed,
/// because samples that are not needed yet stay in the wave.
#[derive(Debug)]
struct Bracket<S, T> {
    source: S,
    max_gap: Duration,
    before: Option<Sample<T>>,
    after: Option<Sample<T>>,
    dropped: Dropped,
}

impl<S, T> Bracket<S, T> {
    const fn new(source: S, max_gap: Duration) -> Self {
        Self {
            source,
            max_gap,
            before: None,
            after: None,
            dropped: Dropped::NOWHERE,
        }
    }

    /// Both samples, if they are close enough to interpolate between.
    fn segment(&self) -> Option<(&Sample<T>, &Sample<T>)> {
        let (before, after) = (self.before.as_ref()?, self.after.as_ref()?);
        (after.at.saturating_duration_since(before.at) <= self.max_gap).then_some((before, after))
    }
}

impl<T, S: Source<Item = Sample<T>>> Bracket<S, T> {
    /// Waits for a sample newer than the last. Late or repeated ones are ignored,
    /// because a segment that runs backwards in time has no meaning.
    async fn newer(&mut self) -> Sample<T> {
        loop {
            let sample = self.source.next().await;
            if self.after.as_ref().is_none_or(|a| sample.at > a.at) {
                return sample;
            }
            self.dropped.count();
        }
    }

    fn shift(&mut self, sample: Sample<T>) {
        self.before = self.after.replace(sample);
    }
}

/// The value at the instant of each row.
///
/// Use it when the sensor is slower than the rows, or when the signal is already
/// smooth. If the sensor is faster, prefer [`Averaged`].
#[derive(Debug)]
pub struct Point<S, T>(Bracket<S, T>);

impl<T: Interpolate, S: Source<Item = Sample<T>>> Point<S, T> {
    /// Interpolates `source`, but never across more than `max_gap`.
    ///
    /// The source must be cancel safe. See [`Source`].
    pub const fn new(source: S, max_gap: Duration) -> Self {
        Self(Bracket::new(source, max_gap))
    }

    /// Counts readings that are dropped, because they are not newer than the one
    /// before. A segment that runs backwards in time has no meaning.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.0.dropped = Dropped(Some(counter));
        self
    }
}

impl<T: Interpolate, S: Source<Item = Sample<T>>> Track for Point<S, T> {
    type Value = T;

    fn status(&self, cell: &Cell) -> Readiness {
        match &self.0.after {
            None => Readiness::Waiting,
            Some(after) if after.at < cell.at => Readiness::Waiting,
            Some(after) if after.at == cell.at || self.0.segment().is_some() => Readiness::Ready,
            Some(after) => Readiness::SkipTo(after.at),
        }
    }

    async fn pull(&mut self, _cell: &Cell) {
        let sample = self.0.newer().await;
        self.0.shift(sample);
    }

    fn value(&self, cell: &Cell) -> Option<(T, TimeError)> {
        let after = self.0.after.as_ref()?;
        let before = self.0.before.as_ref().filter(|_| after.at > cell.at);
        let before = before.unwrap_or(after);
        let value = Sample::between(before, after, cell.at)?;
        Some((value, before.timing.max(after.timing)))
    }
}

/// The mean over the whole period around each row.
///
/// This is the time integral of the signal divided by the period, so irregular
/// sampling is weighted correctly and totals are conserved: row value times period,
/// summed over rows, equals the integral of the input. It adds no lag, because the
/// period is centered on the row.
///
/// It is also a simple anti-alias filter. It cancels vibration at exact multiples
/// of the row rate and leaves at most 22% of the amplitude in between them. It is
/// weak below the row rate: 64% remains at half of it. Add a real low-pass if there
/// is strong content near there. It cannot undo aliasing that already happened
/// because the sensor itself was read too slowly.
///
/// Only [`Linear`] quantities can be averaged:
///
/// ```compile_fail
/// use surf::{Angle, align::Averaged, replay::Replay};
/// use surf::Sample;
/// let headings: [Sample<Angle<f32>>; 0] = [];
/// Averaged::new(Replay::new(headings), embassy_time::Duration::from_millis(1));
/// ```
#[derive(Debug)]
pub struct Averaged<S, T> {
    bracket: Bracket<S, T>,
    /// What has been averaged so far, and the cell it belongs to.
    partial: Option<(Partial<T>, Instant)>,
}

/// The mean over a part of a cell.
#[derive(Clone, Debug)]
struct Partial<T> {
    mean: T,
    time: Duration,
    timing: TimeError,
}

impl<T: Linear, S: Source<Item = Sample<T>>> Averaged<S, T> {
    /// Averages `source`, but never across a gap of more than `max_gap`.
    ///
    /// The source must be cancel safe. See [`Source`].
    pub const fn new(source: S, max_gap: Duration) -> Self {
        Self {
            bracket: Bracket::new(source, max_gap),
            partial: None,
        }
    }

    /// Counts readings that are dropped, because they are not newer than the one
    /// before. A segment that runs backwards in time has no meaning.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.bracket.dropped = Dropped(Some(counter));
        self
    }

    /// The mean of `cell` up to the newest sample.
    fn covered(&self, cell: &Cell) -> Option<Partial<T>> {
        let earlier = self.partial.as_ref().filter(|(_, at)| *at == cell.at);
        let earlier = earlier.map(|(partial, _)| partial.clone());

        let Some((before, after)) = self.bracket.segment() else {
            return earlier;
        };
        let (from, to) = (before.at.max(cell.start), after.at.min(cell.end));
        if from >= to {
            return earlier;
        }
        // The mean of a straight line is the mean of its ends.
        let time = to - from;
        let half = Fraction::new(Duration::from_ticks(1), Duration::from_ticks(2));
        let mean = Sample::between(before, after, from)?
            .interpolate(&Sample::between(before, after, to)?, half)?;
        let timing = before.timing.max(after.timing);

        let Some(earlier) = earlier else {
            return Some(Partial { mean, time, timing });
        };
        let total = earlier.time + time;
        Some(Partial {
            mean: earlier
                .mean
                .interpolate(&mean, Fraction::new(time, total))?,
            time: total,
            timing: timing.max(earlier.timing),
        })
    }
}

impl<T: Linear, S: Source<Item = Sample<T>>> Track for Averaged<S, T> {
    type Value = T;

    fn status(&self, cell: &Cell) -> Readiness {
        let Some(after) = &self.bracket.after else {
            return Readiness::Waiting;
        };
        if after.at <= cell.start {
            return Readiness::Waiting;
        }
        // The newest segment reaches into this cell, so it has to be usable.
        if self.bracket.segment().is_none() {
            // The next possible cell starts at `after`, so its middle is half a cell later.
            return Readiness::SkipTo(after.at + (cell.at - cell.start));
        }
        if after.at < cell.end {
            Readiness::Waiting
        } else {
            Readiness::Ready
        }
    }

    async fn pull(&mut self, cell: &Cell) {
        let sample = self.bracket.newer().await;
        // Bank the segment that is about to be forgotten.
        self.partial = self.covered(cell).map(|partial| (partial, cell.at));
        self.bracket.shift(sample);
    }

    fn value(&self, cell: &Cell) -> Option<(T, TimeError)> {
        let all = self.covered(cell)?;
        (all.time == cell.end - cell.start).then_some((all.mean, all.timing))
    }
}

macro_rules! tuple {
    ($($track:ident $i:tt),+) => {
        impl<$($track: Track),+> Track for ($($track,)+) {
            type Value = ($($track::Value,)+);

            fn status(&self, cell: &Cell) -> Readiness {
                let mut all = Readiness::Ready;
                $(all = all.and(self.$i.status(cell));)+
                all
            }

            // Pulls only the tracks that are behind. The rest leave their samples in
            // their waves, where the overflow policy applies and losses are counted.
            #[expect(non_snake_case, reason = "the type parameters also name the variables")]
            async fn pull(&mut self, cell: &Cell) {
                $(let mut $track = pin!(async {
                    if self.$i.status(cell) == Readiness::Waiting {
                        self.$i.pull(cell).await
                    } else {
                        pending().await
                    }
                });)+
                // Poll every track each time, so a busy one cannot starve the others.
                poll_fn(|cx| {
                    let mut any = false;
                    $(any |= $track.as_mut().poll(cx).is_ready();)+
                    if any { Poll::Ready(()) } else { Poll::Pending }
                })
                .await
            }

            fn value(&self, cell: &Cell) -> Option<(Self::Value, TimeError)> {
                let mut worst = TimeError::NONE;
                let row = ($({
                    let (value, timing) = self.$i.value(cell)?;
                    worst = worst.max(timing);
                    value
                },)+);
                Some((row, worst))
            }
        }
    };
}

tuple!(A 0);
tuple!(A 0, B 1);
tuple!(A 0, B 1, C 2);
tuple!(A 0, B 1, C 2, D 3);
tuple!(A 0, B 1, C 2, D 3, E 4);
tuple!(A 0, B 1, C 2, D 3, E 4, F 5);

impl Readiness {
    /// Combines two tracks. Skipping wins, since waiting cannot rescue the cell.
    fn and(self, other: Self) -> Self {
        match (self, other) {
            (Self::SkipTo(a), Self::SkipTo(b)) => Self::SkipTo(a.max(b)),
            (skip @ Self::SkipTo(_), _) | (_, skip @ Self::SkipTo(_)) => skip,
            (Self::Waiting, _) | (_, Self::Waiting) => Self::Waiting,
            (Self::Ready, Self::Ready) => Self::Ready,
        }
    }
}

/// A source of rows: one value per track, all for the same instant.
///
/// Rows fall on whole multiples of the period since the clock started, so separate
/// aligners with the same period agree on their timestamps. See the
/// [module docs](self) for what the numbers mean.
///
/// A row's [`timing`](Sample::timing) is that of its least certain sample. The values were
/// taken at the row's time, give or take that much.
///
/// Cancel safe, so it can go inside [`Merge`](crate::Merge) or a
/// [`Timeout`](crate::time::Timeout). Use one if a dead sensor matters:
/// without data from every track there are no rows.
#[derive(Debug)]
pub struct Align<T> {
    tracks: T,
    period: Duration,
    /// Which multiple of the period comes next.
    index: u64,
}

impl<T: Track> Align<T> {
    /// Emits one row per `period`.
    ///
    /// # Panics
    ///
    /// If `period` is zero.
    pub const fn every(period: Duration, tracks: T) -> Self {
        assert!(period.as_ticks() > 0, "the period must not be zero");
        Self {
            tracks,
            period,
            index: 1,
        }
    }

    const fn cell(&self) -> Cell {
        let period = self.period.as_ticks();
        let at = self.index * period;
        let start = at - period / 2;
        Cell {
            start: Instant::from_ticks(start),
            at: Instant::from_ticks(at),
            end: Instant::from_ticks(start + period),
        }
    }
}

impl<T: Track> Source for Align<T> {
    type Item = Sample<T::Value>;

    async fn next(&mut self) -> Self::Item {
        loop {
            let cell = self.cell();
            match self.tracks.status(&cell) {
                Readiness::Waiting => self.tracks.pull(&cell).await,
                Readiness::Ready => {
                    self.index += 1;
                    if let Some((value, timing)) = self.tracks.value(&cell) {
                        return Sample::new(cell.at, value).give_or_take(timing);
                    }
                }
                // Jump over the gap in one go, however long it was.
                Readiness::SkipTo(at) => {
                    let first = at.as_ticks().div_ceil(self.period.as_ticks());
                    self.index = first.max(self.index + 1);
                }
            }
        }
    }
}
