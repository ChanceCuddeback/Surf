//! Find out how much trouble a pipeline can take before it decides differently.
//!
//! Run a recording through your riders once as it is. Then disturb it more and more and
//! see when the decisions change. [`margin`] does the searching, and the other functions
//! here do the disturbing. Host only.
//!
//! ```
//! use embassy_time::{Duration, Instant};
//! use surf::{Ride, RideExt, Sample, ops::{Crossing, LowPass, Threshold}, stress};
//!
//! // The logic under test. Whole lineups work too, with `replay`.
//! fn decide(recording: &[Sample<f32>]) -> Vec<Sample<Crossing>> {
//!     let mut logic = LowPass::new(Duration::from_millis(100)).then(Threshold::new(24.0, 26.0));
//!     recording.iter().filter_map(|s| logic.ride(*s)).collect()
//! }
//!
//! // A room that warms up from 20 to 30 degrees in 10 seconds.
//! let sample = |i: u16| {
//!     Sample::new(Instant::from_millis(u64::from(i) * 10), 20.0 + f32::from(i) / 100.0)
//! };
//! let recording: Vec<_> = (0..1000).map(sample).collect();
//!
//! let report = stress::margin(
//!     &decide(&recording),
//!     (0..=100).step_by(10), // percent of samples lost
//!     20,                    // tries at each level
//!     |percent, rng| {
//!         let mut disturbed = recording.clone();
//!         stress::drop_some(&mut disturbed, f64::from(*percent) / 100.0, rng);
//!         decide(&disturbed)
//!     },
//!     |a, b| stress::same_events(a, b, Duration::from_millis(200)),
//! );
//! // In a test, this makes CI fail if a change makes the pipeline more fragile.
//! assert!(report.safe_up_to() >= Some(&70), "{report}");
//! ```
//!
//! # What a margin means
//!
//! It says what happened in the runs that were made: this recording, these levels, these
//! random draws. It is evidence and not a guarantee. The report shows every level, because
//! a pipeline can fail at one level and pass at a higher one by luck.
//!
//! Failures can be repeated. The report names the seed of the first failing try at each
//! level, and `Rng::new(seed)` recreates it.
//!
//! # What is not covered
//!
//! The disturbances change the data and its order, not the moment at which it reaches your
//! riders. For logic that depends on the clock itself, such as a
//! [`Timeout`](crate::time::Timeout) or a [time limit](crate::halt::Guarded::trip_if_idle), play
//! the disturbed recording with [`OnTime`](crate::replay::OnTime) on a mock clock.
//!
//! The pipeline is not told that anything is wrong: timing errors stated in the samples
//! stay as they were.

#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "disturbances are small and rounded, and `as` limits the rest"
)]

use core::fmt;
use std::vec::Vec;

use embassy_time::{Duration, Instant};
use num_traits::float::FloatCore;

use crate::Sample;

/// A small random number generator. The same seed always gives the same numbers.
///
/// Not for cryptography.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    /// Starts a sequence.
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self(seed)
    }

    /// 64 random bits (the `SplitMix64` algorithm).
    pub const fn bits(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Evenly distributed from 0 up to but not including 1.
    pub const fn uniform(&mut self) -> f64 {
        (self.bits() >> 11) as f64 / (1_u64 << 53) as f64
    }

    /// Normally distributed with mean 0 and standard deviation 1.
    pub fn normal(&mut self) -> f64 {
        let radius = (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        radius * (core::f64::consts::TAU * self.uniform()).cos()
    }

    /// Evenly distributed from `-max` to `max`, in ticks.
    fn either_way(&mut self, max: Duration) -> i64 {
        ((2.0 * self.uniform() - 1.0) * max.as_ticks() as f64).round() as i64
    }

    /// Evenly distributed from zero to `max`.
    fn up_to(&mut self, max: Duration) -> Duration {
        Duration::from_ticks((self.uniform() * max.as_ticks() as f64).round() as u64)
    }
}

/// A recording to disturb.
type Recording<T> = Vec<Sample<T>>;

const fn shift(at: Instant, ticks: i64) -> Instant {
    Instant::from_ticks(at.as_ticks().saturating_add_signed(ticks))
}

/// Puts each timestamp off by up to `max`, earlier or later. The order stays the same.
pub fn jitter<T>(recording: &mut Recording<T>, max: Duration, rng: &mut Rng) {
    for sample in recording {
        sample.at = shift(sample.at, rng.either_way(max));
    }
}

/// Makes every timestamp late by `delay`, like a latency that nobody corrected.
pub fn late<T>(recording: &mut Recording<T>, delay: Duration) {
    for sample in recording {
        sample.at += delay;
    }
}

/// Makes the clock behind the timestamps run fast by `ppm`, or slow if negative. It is
/// right at the first sample.
pub fn drift<T>(recording: &mut Recording<T>, ppm: f64) {
    let Some(start) = recording.first().map(|s| s.at) else {
        return;
    };
    for sample in recording {
        let elapsed = sample.at.saturating_duration_since(start).as_ticks() as f64;
        sample.at = shift(sample.at, (elapsed * ppm * 1e-6).round() as i64);
    }
}

/// Lets samples overtake each other, as if each took up to `max` to arrive. The timestamps
/// stay correct.
pub fn reorder<T>(recording: &mut Recording<T>, max: Duration, rng: &mut Rng) {
    let mut arrivals: Vec<_> = recording
        .drain(..)
        .map(|sample| (sample.at + rng.up_to(max), sample))
        .collect();
    arrivals.sort_by_key(|(arrival, _)| *arrival);
    recording.extend(arrivals.into_iter().map(|(_, sample)| sample));
}

/// Loses each sample with a probability of `chance`, from 0 to 1.
pub fn drop_some<T>(recording: &mut Recording<T>, chance: f64, rng: &mut Rng) {
    recording.retain(|_| rng.uniform() >= chance);
}

/// A random period of `length` that starts somewhere in the recording.
fn period<T>(recording: &[Sample<T>], length: Duration, rng: &mut Rng) -> (Instant, Instant) {
    let ends = recording.first().zip(recording.last());
    let zero = Instant::from_ticks(0);
    let (first, last) = ends.map_or((zero, zero), |(a, b)| (a.at, b.at));
    let start = first + rng.up_to(last.saturating_duration_since(first));
    (start, start + length)
}

/// Loses everything during one period of `length` at a random moment.
pub fn gap<T>(recording: &mut Recording<T>, length: Duration, rng: &mut Rng) {
    let (start, end) = period(recording, length, rng);
    recording.retain(|s| s.at < start || s.at >= end);
}

/// Freezes the value during one period of `length` at a random moment. It repeats the last
/// value from before.
pub fn stick<T: Clone>(recording: &mut Recording<T>, length: Duration, rng: &mut Rng) {
    let (start, end) = period(recording, length, rng);
    let mut frozen: Option<T> = None;
    for sample in recording {
        if sample.at < start || sample.at >= end {
            frozen = Some(sample.value.clone());
        } else {
            let value = frozen.get_or_insert_with(|| sample.value.clone());
            sample.value = value.clone();
        }
    }
}

fn float<T: FloatCore>(value: f64) -> T {
    T::from(value).unwrap_or_else(T::nan)
}

/// Adds normally distributed noise with a standard deviation of `sigma`.
pub fn noise<T: FloatCore>(recording: &mut Recording<T>, sigma: f64, rng: &mut Rng) {
    for sample in recording {
        sample.value = sample.value + float(sigma * rng.normal());
    }
}

/// Adds a constant to every value.
pub fn offset<T: FloatCore>(recording: &mut Recording<T>, by: f64) {
    for sample in recording {
        sample.value = sample.value + float(by);
    }
}

/// Hits each value with a probability of `chance`, from 0 to 1, and throws it off by `size`
/// in a random direction.
pub fn glitch<T: FloatCore>(recording: &mut Recording<T>, chance: f64, size: f64, rng: &mut Rng) {
    for sample in recording {
        let (hit, up) = (rng.uniform() < chance, rng.uniform() < 0.5);
        if hit {
            sample.value = sample.value + float(if up { size } else { -size });
        }
    }
}

/// Whether two runs led to the same events in the same order, each at the same time give or
/// take `tolerance`.
pub fn same_events<E: PartialEq>(a: &[Sample<E>], b: &[Sample<E>], tolerance: Duration) -> bool {
    let matches = |(a, b): (&Sample<E>, &Sample<E>)| {
        let apart = a.at.as_ticks().abs_diff(b.at.as_ticks());
        a.value == b.value && apart <= tolerance.as_ticks()
    };
    a.len() == b.len() && a.iter().zip(b).all(matches)
}

/// How one level of disturbance went.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Row<L> {
    /// The level.
    pub level: L,
    /// How many tries were made.
    pub tries: u64,
    /// How many of them ended differently from the undisturbed run.
    pub failures: u64,
    /// The seed of the first one that did.
    pub first_failure: Option<u64>,
}

/// The result of [`margin`]. Print it to see every level.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Report<L> {
    /// One row per level, in the order they were tried.
    pub rows: Vec<Row<L>>,
}

impl<L> Report<L> {
    /// The last level before the first failure, or `None` if the first one failed already.
    ///
    /// Levels above it may have passed as well, but do not rely on them.
    #[must_use]
    pub fn safe_up_to(&self) -> Option<&L> {
        let safe = self.rows.iter().take_while(|row| row.failures == 0);
        safe.last().map(|row| &row.level)
    }
}

impl<L: fmt::Display> fmt::Display for Report<L> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.safe_up_to() {
            Some(level) => writeln!(f, "safe up to {level}")?,
            None => writeln!(f, "not safe at any level")?,
        }
        for row in &self.rows {
            let Row {
                level,
                tries,
                failures,
                first_failure,
            } = row;
            write!(f, "{level:>10}: {failures} of {tries} failed")?;
            if let Some(seed) = first_failure {
                writeln!(f, ", first with seed {seed}")?;
            } else {
                // With no failures in n tries, a true rate above this would have shown up
                // with 95% probability.
                let rate = 100.0 * (1.0 - 0.05_f64.powf(1.0 / *tries as f64));
                writeln!(f, ", so the true rate is likely below {rate:.1}%")?;
            }
        }
        Ok(())
    }
}

/// Runs a pipeline at each level of a disturbance and counts how often it ends differently.
///
/// - `expected`: what the undisturbed run gave.
/// - `levels`: how strong to disturb, from weak to strong, in any unit.
/// - `tries`: runs per level. With 20, a failure that hits 1 run in 7 is found with 95%
///   probability. For 1 in 100 you need 300. One is enough if nothing is random.
/// - `run`: disturbs a copy of the recording and runs the pipeline on it.
/// - `same`: whether a result is as good as the expected one. See [`same_events`].
///
/// Try number `n` gets the same random numbers at every level, so that levels differ in
/// strength and not in luck.
///
/// # Panics
///
/// If `tries` is zero.
pub fn margin<L, O>(
    expected: &O,
    levels: impl IntoIterator<Item = L>,
    tries: u64,
    mut run: impl FnMut(&L, &mut Rng) -> O,
    mut same: impl FnMut(&O, &O) -> bool,
) -> Report<L> {
    assert!(tries > 0, "each level needs at least one try");
    let mut test = |level: L| {
        let failed = |seed: &u64| !same(expected, &run(&level, &mut Rng::new(*seed)));
        let failed: Vec<u64> = (0..tries).filter(failed).collect();
        Row {
            level,
            tries,
            failures: failed.len() as u64,
            first_failure: failed.first().copied(),
        }
    };
    Report {
        rows: levels.into_iter().map(&mut test).collect(),
    }
}
