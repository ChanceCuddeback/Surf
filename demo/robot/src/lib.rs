//! What a robot does with its laser scanner: collect the distances, and correct them for its own motion.
//!
//! A scanner needs 100 ms or so for a turn. If the robot drives at 1 m/s meanwhile, the walls are bent by 10 cm.
//! [`positions`] straightens them, from the speed of the robot.
//!
//! ```
//! use embassy_time::Instant;
//! use robot::{Scanner, Twist, positions};
//! use surf::{Ride, Sample, lidar::Beam};
//!
//! let mut scanner = Scanner::<3>::new(0.001); // ranges in mm, 3 points in a sector
//! let mut scan = None;
//! for i in 0..3 {
//!     let beam = Beam { range: 2_000, angle: 0.0 };
//!     scan = scanner.ride(Sample::new(Instant::from_millis(i * 50), beam));
//! }
//! let scan = scan.expect("three points are a sector");
//!
//! // It sees the wall in front at 2 m each time, although it drives. So the wall must be moving away.
//! let motion = Twist { forward: 1.0, ..Twist::default() };
//! let wall: Vec<f32> = positions(&scan, scan.at, motion).map(|point| point.x).collect();
//! assert_eq!(wall, [2.0, 2.05, 2.1]);
//! ```
#![no_std]

use core::f32::consts::TAU;

use embassy_time::{Duration, Instant};
use num_traits::float::FloatCore;
use surf::{
    Ride, Sample, TimeError,
    black_box::Memory,
    lidar::{Beam, Cloud, Scan},
    nalgebra::{ComplexField, Isometry2, Point2, Point3, Vector2},
};

/// Angles are counted in this many parts of a full turn, as in a [`Scan`].
const PARTS: f32 = 65_536.0;

/// An angle in parts of a full turn.
fn parts(angle: f32) -> u16 {
    FloatCore::round(angle / TAU * PARTS) as i32 as u16
}

/// How a scanner moves while it measures: constant speed and turning, seen from itself.
///
/// Good for the duration of one turn. Get it from wheel sensors, a motion sensor or a filter.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Twist {
    /// Speed forward, in m/s.
    pub forward: f32,
    /// Speed to the left, in m/s.
    pub left: f32,
    /// Turning counterclockwise, in rad/s.
    pub turning: f32,
}

impl Twist {
    /// Where the scanner is after `time`, seen from where it was.
    #[must_use]
    pub fn after(&self, time: Duration) -> Isometry2<f32> {
        let time = time.as_micros() as f32 / 1e6;
        let angle = self.turning * time;
        // It drives along an arc. For small angles the formulas would divide by almost zero.
        let (along, aside) = if FloatCore::abs(angle) < 1e-2 {
            (1.0 - angle * angle / 6.0, angle / 2.0)
        } else {
            let (sin, cos) = ComplexField::sin_cos(angle);
            (sin / angle, (1.0 - cos) / angle)
        };
        let (x, y) = (self.forward * time, self.left * time);
        let moved = Vector2::new(along * x - aside * y, aside * x + along * y);
        Isometry2::new(moved, angle)
    }
}

/// Where the points of a sector are, seen from where the scanner was at `reference`.
///
/// `motion` says how the scanner moved. Take the start of the turn as `reference` for all sectors of a turn, and
/// they fit together. With `Twist::default()` it did not move.
pub fn positions<const N: usize>(
    scan: &Sample<Scan<N>>,
    reference: Instant,
    motion: Twist,
) -> impl Iterator<Item = Point2<f32>> {
    let start = scan.at;
    scan.value.echoes().map(move |(time, angle, range)| {
        let (sin, cos) = ComplexField::sin_cos(angle);
        let seen = Point2::new(range * cos, range * sin);
        let at = start + time;
        match at.checked_duration_since(reference) {
            Some(after) => motion.after(after) * seen,
            None => motion.after(reference - at).inverse() * seen,
        }
    })
}

/// Turns a sector into a cloud with the scanner's height as zero. See [`positions`] for the arguments. Points
/// that are too far away for the scale are left out.
#[must_use]
pub fn cloud<const N: usize>(
    scan: &Sample<Scan<N>>,
    reference: Instant,
    motion: Twist,
) -> Cloud<[i16; 3], N> {
    let mut cloud = Cloud::new(scan.value.scale(), scan.value.turn());
    for point in positions(scan, reference, motion) {
        cloud.push_at(Point3::new(point.x, point.y, 0.0));
    }
    cloud
}

/// Logic that collects beams into sectors.
///
/// It emits a [`Scan`] when it is full and when the scanner has completed a turn, in either
/// direction. A turn is counted from the first beam, not from a certain angle.
///
/// A sector also ends early when beams are missing, because its points have to be evenly
/// spaced in time. So pass on beams without an echo too, with a range of zero.
#[derive(Clone, Debug)]
pub struct Scanner<const N: usize> {
    /// The time of the first and last beam, and the largest timing error.
    span: Option<(Instant, Instant, TimeError)>,
    scan: Scan<N>,
    /// Multiplied by this, ranges are in meters.
    scale: f32,
    /// How far it has turned, in parts of a turn, and the last angle.
    turned: i32,
    angle: Option<u16>,
}

impl<const N: usize> Scanner<N> {
    /// Multiplied by `scale`, ranges are in meters.
    #[must_use]
    pub const fn new(scale: f32) -> Self {
        const { assert!(N > 1, "a sector needs at least two points") };
        Self {
            span: None,
            // Turn 0 is for scans that stand alone.
            scan: Scan::new(scale, 1),
            scale,
            turned: 0,
            angle: None,
        }
    }

    fn take(&mut self) -> Option<Sample<Scan<N>>> {
        let (start, last, timing) = self.span.take()?;
        let next = Scan::new(self.scale, self.scan.turn());
        let scan = core::mem::replace(&mut self.scan, next).with_duration(last - start);
        Some(Sample::new(start, scan).give_or_take(timing))
    }

    /// Whether a beam at this time does not continue the sector: beams got lost, or the clock
    /// was set back. The points of a sector have to be evenly spaced in time.
    fn breaks(&self, at: Instant) -> bool {
        let Some((start, last, _)) = self.span else {
            return false;
        };
        let Some(gap) = at.checked_duration_since(last) else {
            return true;
        };
        // More than 4 times the usual distance, and more than coarse ticks explain.
        let steps = self.scan.len() as u64 - 1;
        let usual = (last - start).as_ticks();
        steps > 0 && gap.as_ticks().saturating_mul(steps) > 4 * (usual + steps)
    }

    /// Follows the scanner, and returns whether it completes a turn with this beam.
    fn completes(&mut self, angle: f32) -> bool {
        if !FloatCore::is_finite(angle) {
            return false;
        }
        let angle = parts(angle);
        let last = self.angle.replace(angle).unwrap_or(angle);
        // The short way round, forwards or backwards.
        self.turned += i32::from(angle.wrapping_sub(last).cast_signed());
        let full = i32::from(u16::MAX) + 1;
        let complete = self.turned.abs() >= full;
        if complete {
            self.turned -= self.turned.signum() * full;
        }
        complete
    }
}

impl<const N: usize> Ride<Sample<Beam>> for Scanner<N> {
    type Out = Sample<Scan<N>>;

    fn ride(&mut self, input: Sample<Beam>) -> Option<Self::Out> {
        let mut done = None;
        if self.completes(input.value.angle) {
            done = self.take();
            // Nothing is in it yet.
            self.scan = Scan::new(self.scale, self.scan.turn().wrapping_add(1).max(1));
        } else if self.breaks(input.at) {
            done = self.take();
        }
        self.scan.push(input.value);
        let (start, _, timing) = self.span.unwrap_or((input.at, input.at, input.timing));
        self.span = Some((start, input.at, timing.max(input.timing)));
        // With room for two, it cannot be full right after a sector was taken out.
        if self.scan.len() == N {
            self.take()
        } else {
            done
        }
    }
}

impl<const N: usize> Memory for Scanner<N> {
    /// First and last time in ticks, the timing error, the points so far, and the direction.
    type State = (Option<(u64, u64, TimeError)>, Scan<N>, (i32, Option<u16>));

    fn state(&self) -> Self::State {
        let ticks = |(a, b, error): (Instant, Instant, _)| (a.as_ticks(), b.as_ticks(), error);
        (
            self.span.map(ticks),
            self.scan.clone(),
            (self.turned, self.angle),
        )
    }

    fn restore(&mut self, (span, scan, (turned, angle)): Self::State) {
        let time = Instant::from_ticks;
        self.span = span.map(|(start, last, error)| (time(start), time(last), error));
        self.scan = scan;
        self.turned = turned;
        self.angle = angle;
    }
}
