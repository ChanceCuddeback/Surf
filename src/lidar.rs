//! Laser scanners: points in space, with the time at which each was measured.
//!
//! A scanner that turns 10 times per second takes 100 ms for one picture. If it moves in the
//! meantime, the picture is bent: at 1 m/s, the last point is off by 10 cm. Here every point
//! keeps its time, so that this can be [corrected](Scan::positions).
//!
//! ```no_run
//! # use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
//! # use embassy_time::Instant;
//! # use surf::{
//! #     Rider, Sample, launch, lidar::{Beam, Pose, Scan, Scanner}, link::Link, nalgebra::Isometry2,
//! #     wave::Broadcast,
//! # };
//! # static BEAMS: Broadcast<CriticalSectionRawMutex, Sample<Beam>, 64, 1> = Broadcast::new();
//! # static LINK: Link<CriticalSectionRawMutex, 8_192> = Link::new(1);
//! # fn start(spawner: embassy_executor::Spawner, now: Instant, isometry: Isometry2<f32>) {
//! // The driver delivers beams. Collect them and send every sector as soon as it is full.
//! launch!(spawner, scan = Rider::new(
//!     BEAMS.rx().unwrap(),
//!     Scanner::<100>::new(0.001), // ranges in mm
//!     LINK.tx("robot/lidar").with(Scan::<100>::CODEC),
//! ));
//! // Where the robot is. The viewer moves everything below "robot/" along.
//! LINK.tx("robot").send(&Sample::new(now, Pose::from(isometry)));
//! # }
//! ```
//!
//! - [`Scan`]: a sector of a flat scan, as distances and angles.
//! - [`Cloud`]: points in 3D, with or without brightness.
//! - [`Pose`]: where something is and how it is turned.
//!
//! # Directions
//!
//! In meters and radians. `x` points forward, `y` to the left and `z` up, and angles grow
//! from `x` towards `y`, which is counterclockwise seen from above. Many scanners count the
//! other way round, so negate their angles.
//!
//! # Sectors
//!
//! A whole turn does not have to fit into memory. Send sectors of about 100 points, each with
//! the number of its [`turn`](Scan::turn), and the viewer puts them together. A point of a
//! scan takes 4 bytes, and one of a cloud 6 or 8. That has to fit into a frame of the
//! [`Link`](crate::link::Link) before compression, which has 512 bytes by default.

use core::{f32::consts::TAU, marker::PhantomData};

use embassy_time::{Duration, Instant};
use heapless::Vec;
use nalgebra::{Isometry2, Isometry3, Point2, Point3, Vector2};
use num_traits::float::FloatCore;
use postcard_schema::{
    Schema,
    schema::{DataModelType, NamedType, NamedValue},
};
use serde::{
    Deserialize, Deserializer, Serialize, Serializer,
    de::{Error, SeqAccess, Visitor},
    ser::SerializeTuple,
};

use crate::{
    Ride, Sample, TimeError,
    codec::Rice,
    narrow,
    pack::{Bytes, Collect, Join, Number, Reading, bytes},
};

/// Angles are kept in this many parts of a full turn. One part is 1 mm in 10 m distance.
const PARTS: f32 = 65_536.0;

/// One measurement of a scanner.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Serialize, Deserialize)]
pub struct Beam {
    /// The distance as the sensor gives it. Zero if nothing came back.
    pub range: u16,
    /// The direction in radians, counterclockwise.
    pub angle: f32,
}

#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "wraps around like the angle itself"
)]
fn parts(angle: f32) -> u16 {
    FloatCore::round(angle / TAU * PARTS) as i32 as u16
}

/// How a scanner moves while it measures: constant speed and turning, seen from itself.
///
/// Good for the duration of one turn. Get it from wheel sensors, a motion sensor or a filter.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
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
            let (sin, cos) = nalgebra::ComplexField::sin_cos(angle);
            (sin / angle, (1.0 - cos) / angle)
        };
        let (x, y) = (self.forward * time, self.left * time);
        let moved = Vector2::new(along * x - aside * y, aside * x + along * y);
        Isometry2::new(moved, angle)
    }
}

/// A sector of a flat scan with up to `N` points.
///
/// As a [`Sample`], its timestamp is that of the first point. The others follow at even
/// distances over its [`duration`](Self::duration).
#[derive(Clone, Debug, PartialEq)]
pub struct Scan<const N: usize> {
    scale: f32,
    turn: u32,
    /// Ticks from the first point to the last.
    duration: u32,
    /// Range, and the angle since the point before in parts of a turn. The first one's is
    /// counted from zero.
    points: Vec<(u16, u16), N>,
    /// The last angle, in parts of a turn.
    angle: u16,
}

impl<const N: usize> Scan<N> {
    /// The right settings to compress it.
    pub const CODEC: Rice = Rice::new(2, 2).with_before(28);

    /// An empty sector of turn number `turn`. Multiplied by `scale`, ranges are in meters.
    ///
    /// Sectors with the same number belong to one picture. Use 0 if this is all of it.
    #[must_use]
    pub const fn new(scale: f32, turn: u32) -> Self {
        Self {
            scale,
            turn,
            duration: 0,
            points: Vec::new(),
            angle: 0,
        }
    }

    /// Adds a point. Returns `false` if it is full.
    ///
    /// If the angle is not a number, the point is kept without an echo.
    pub fn push(&mut self, beam: Beam) -> bool {
        let (range, angle) = if FloatCore::is_finite(beam.angle) {
            (beam.range, parts(beam.angle))
        } else {
            (0, self.angle)
        };
        let added = self.points.push((range, angle.wrapping_sub(self.angle)));
        if added.is_ok() {
            self.angle = angle;
        }
        added.is_ok()
    }

    /// States the time from the first point to the last.
    #[must_use]
    pub fn with_duration(mut self, duration: Duration) -> Self {
        self.duration = u32::try_from(duration.as_ticks()).unwrap_or(u32::MAX);
        self
    }

    /// The time from the first point to the last.
    #[must_use]
    pub const fn duration(&self) -> Duration {
        Duration::from_ticks(self.duration as u64)
    }

    /// Which turn of the scanner it belongs to.
    #[must_use]
    pub const fn turn(&self) -> u32 {
        self.turn
    }

    /// How many points it has, including those without an echo.
    #[must_use]
    pub fn len(&self) -> usize {
        self.points.len()
    }

    /// Whether it has no points.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// Every point that has an echo: the time since the first one, the angle in radians, and
    /// the distance in meters.
    pub fn echoes(&self) -> impl Iterator<Item = (Duration, f32, f32)> {
        let steps = self.points.len().saturating_sub(1).max(1) as u64;
        let mut angle = 0_u16;
        let points = self.points.iter().enumerate();
        points.filter_map(move |(i, (range, turned))| {
            angle = angle.wrapping_add(*turned);
            let time = u64::from(self.duration) * i as u64 / steps;
            // From half a turn to the right to half a turn to the left.
            let radians = f32::from(angle.cast_signed()) / PARTS * TAU;
            let echo = (
                Duration::from_ticks(time),
                radians,
                f32::from(*range) * self.scale,
            );
            (*range != 0).then_some(echo)
        })
    }

    /// Where the points are, seen from where the scanner was at `reference`.
    ///
    /// `start` is the timestamp of this sector, and `motion` how the scanner moved. Take the
    /// start of the turn as `reference` for all sectors of a turn, and they fit together. With
    /// `Twist::default()` it did not move.
    pub fn positions(
        &self,
        start: Instant,
        reference: Instant,
        motion: Twist,
    ) -> impl Iterator<Item = Point2<f32>> {
        self.echoes().map(move |(time, angle, range)| {
            let (sin, cos) = nalgebra::ComplexField::sin_cos(angle);
            let seen = Point2::new(range * cos, range * sin);
            let at = start + time;
            match at.checked_duration_since(reference) {
                Some(after) => motion.after(after) * seen,
                None => motion.after(reference - at).inverse() * seen,
            }
        })
    }

    /// Turns it into a cloud with the scanner's height as zero. See
    /// [`positions`](Self::positions) for the arguments. Points that are too far away for the
    /// scale are left out.
    #[must_use]
    pub fn cloud(&self, start: Instant, reference: Instant, motion: Twist) -> Cloud<[i16; 3], N> {
        let mut cloud = Cloud::new(self.scale, self.turn);
        for point in self.positions(start, reference, motion) {
            cloud.push_at(Point3::new(point.x, point.y, 0.0));
        }
        cloud
    }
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
            turned: 0,
            angle: None,
        }
    }

    fn take(&mut self) -> Option<Sample<Scan<N>>> {
        let (start, last, timing) = self.span.take()?;
        let next = Scan::new(self.scan.scale, self.scan.turn);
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
            self.scan.turn = self.scan.turn.wrapping_add(1).max(1);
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

impl<const N: usize> crate::black_box::Memory for Scanner<N> {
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

mod sealed {
    pub trait Sealed {}
    impl Sealed for [i16; 3] {}
    impl Sealed for [i16; 4] {}
}

/// A point of a [`Cloud`]: `[x, y, z]`, or `[x, y, z, brightness]`.
pub trait Spot: sealed::Sealed + Reading<Number = i16> + PartialEq + core::fmt::Debug {}

impl Spot for [i16; 3] {}
impl Spot for [i16; 4] {}

/// Up to `N` points in 3D.
///
/// Scanners with several lasers deliver packets of a few hundred points. Make each a cloud and
/// send it right away, with the number of the turn it belongs to.
#[derive(Clone, Debug, PartialEq)]
pub struct Cloud<T, const N: usize> {
    scale: f32,
    turn: u32,
    points: Vec<T, N>,
}

impl<T: Spot, const N: usize> Cloud<T, N> {
    /// The right settings to compress it if neighbors in the list are neighbors in space.
    pub const CODEC: Rice = Self::codec(1);

    /// The right settings to compress points from several lasers that take turns. Each is
    /// then compared with the previous one of the same laser.
    ///
    /// # Panics
    ///
    /// If there are so many lasers that all their coordinates are more than 255.
    #[must_use]
    pub const fn codec(lasers: u8) -> Rice {
        let stride = lasers as usize * T::COLUMNS;
        assert!(stride <= 255, "too many lasers to compare with");
        #[expect(clippy::cast_possible_truncation, reason = "checked above")]
        let stride = stride as u8;
        Rice::new(2, stride)
    }

    /// An empty cloud. Multiplied by `scale`, positions are in meters. 0.001 reaches 32 m,
    /// and 0.005 reaches 163 m.
    ///
    /// Clouds with the same `turn` belong to one picture. Use 0 if this is all of it.
    #[must_use]
    pub const fn new(scale: f32, turn: u32) -> Self {
        Self {
            scale,
            turn,
            points: Vec::new(),
        }
    }

    /// Adds a point in units of the scale. Returns `false` if it is full.
    pub fn push(&mut self, point: T) -> bool {
        self.points.push(point).is_ok()
    }

    /// Which turn of the scanner it belongs to.
    pub const fn turn(&self) -> u32 {
        self.turn
    }

    /// The points in units of the scale.
    pub fn points(&self) -> &[T] {
        &self.points
    }

    /// Where the points are, in meters.
    pub fn positions(&self) -> impl Iterator<Item = Point3<f32>> {
        self.points.iter().map(|point| {
            let mut numbers = point.numbers().iter();
            let mut next = || f32::from(numbers.next().copied().unwrap_or(0)) * self.scale;
            Point3::new(next(), next(), next())
        })
    }

    /// The same points seen from somewhere else, for instance from the ground when `pose` says
    /// where the scanner is. `None` if one of them is too far away for the scale.
    pub fn moved(&self, pose: &Isometry3<f32>) -> Option<Self> {
        let mut moved = Self::new(self.scale, self.turn);
        for (point, position) in self.points.iter().zip(self.positions()) {
            let place = round(pose * position, self.scale)?;
            let mut place = place
                .into_iter()
                .chain(point.numbers()[3..].iter().copied());
            moved.push(T::from_numbers(|| place.next().unwrap_or_default()));
        }
        Some(moved)
    }
}

impl<const N: usize> Cloud<[i16; 3], N> {
    /// Adds a point in meters. Returns `false` if it is full, or if the point is too far away
    /// for the scale.
    pub fn push_at(&mut self, position: Point3<f32>) -> bool {
        round(position, self.scale).is_some_and(|point| self.push(point))
    }
}

fn round(position: Point3<f32>, scale: f32) -> Option<[i16; 3]> {
    let mut point = [0; 3];
    for (number, meters) in point.iter_mut().zip(position.iter()) {
        *number = num_traits::NumCast::from(FloatCore::round(*meters / scale))?;
    }
    Some(point)
}

/// Where something is and how it is turned, seen from what it belongs to.
///
/// Send it on a channel such as `robot`, and the viewer moves everything that is sent below it
/// along, such as `robot/lidar`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pose {
    /// In meters.
    pub position: [f32; 3],
    /// A unit quaternion in the order x, y, z, w.
    pub rotation: [f32; 4],
}

impl From<Isometry3<f32>> for Pose {
    fn from(pose: Isometry3<f32>) -> Self {
        Self {
            position: pose.translation.vector.into(),
            rotation: pose.rotation.coords.into(),
        }
    }
}

impl From<Isometry2<f32>> for Pose {
    /// On the ground.
    fn from(pose: Isometry2<f32>) -> Self {
        let turned = nalgebra::Vector3::z() * pose.rotation.angle();
        let moved = pose.translation.vector.push(0.0);
        Isometry3::new(moved, turned).into()
    }
}

const fn field(name: &'static str, ty: &'static NamedType) -> NamedValue {
    NamedValue { name, ty }
}

impl<const N: usize> Schema for Scan<N> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Scan",
        ty: &DataModelType::Struct(&[
            &field("scale", f32::SCHEMA),
            &field("turn", u32::SCHEMA),
            &field("duration", u32::SCHEMA),
            &field("points", u16::PACKED),
        ]),
    };
}

impl<T: Spot, const N: usize> Schema for Cloud<T, N> {
    const SCHEMA: &'static NamedType = &NamedType {
        name: "Cloud",
        ty: &DataModelType::Struct(&[
            &field("scale", f32::SCHEMA),
            &field("turn", u32::SCHEMA),
            &field("columns", u8::SCHEMA),
            &field("points", i16::PACKED),
        ]),
    };
}

impl<const N: usize> Serialize for Scan<N> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let points = self.points.iter().flat_map(|(a, b)| [*a, *b]);
        let mut to = to.serialize_tuple(4)?;
        to.serialize_element(&self.scale)?;
        to.serialize_element(&self.turn)?;
        to.serialize_element(&self.duration)?;
        to.serialize_element(&Bytes::new(points.flat_map(bytes), self.points.len() * 4))?;
        to.end()
    }
}

impl<T: Spot, const N: usize> Serialize for Cloud<T, N> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let numbers = self.points.iter().flat_map(|p| p.numbers().iter().copied());
        let size = self.points.len() * T::COLUMNS * 2;
        let mut to = to.serialize_tuple(4)?;
        to.serialize_element(&self.scale)?;
        to.serialize_element(&self.turn)?;
        to.serialize_element(&narrow::to_u8(T::COLUMNS))?;
        to.serialize_element(&Bytes::new(numbers.flat_map(bytes), size))?;
        to.end()
    }
}

/// Reads packed numbers in rows of `T`, at most `N`.
fn rows<'de, T: Reading, A: SeqAccess<'de>, const N: usize>(
    from: &mut A,
) -> Result<Vec<T, N>, A::Error> {
    let mut rows = Vec::new();
    let mut join = Join::<T::Number>::new();
    let mut numbers = Vec::<T::Number, 16>::new();
    from.next_element_seed(Collect(&mut |byte| {
        if let Some(number) = join.add(byte) {
            // There are never more than 16 columns.
            let _ = numbers.push(number);
        }
        if numbers.len() < T::COLUMNS {
            return true;
        }
        let mut next = numbers.iter();
        let row = T::from_numbers(|| next.next().copied().unwrap_or_default());
        numbers.clear();
        rows.push(row).is_ok()
    }))?;
    let whole = join.filled == 0 && numbers.is_empty();
    whole.then_some(rows).ok_or_else(cut_off)
}

fn cut_off<E: Error>() -> E {
    E::custom("the points are cut off")
}

impl<'de, const N: usize> Deserialize<'de> for Scan<N> {
    fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        struct Read<const N: usize>;

        impl<'de, const N: usize> Visitor<'de> for Read<N> {
            type Value = Scan<N>;

            fn expecting(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str("a scan")
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut from: A) -> Result<Self::Value, A::Error> {
                let scale = from.next_element()?.ok_or_else(cut_off)?;
                let turn = from.next_element()?.ok_or_else(cut_off)?;
                let duration = from.next_element()?.ok_or_else(cut_off)?;
                let rows: Vec<[u16; 2], N> = rows(&mut from)?;
                let points: Vec<_, N> = rows.iter().map(|[a, b]| (*a, *b)).collect();
                let angle = points.iter().fold(0_u16, |sum, p| sum.wrapping_add(p.1));
                Ok(Scan {
                    scale,
                    turn,
                    duration,
                    points,
                    angle,
                })
            }
        }

        from.deserialize_tuple(4, Read)
    }
}

impl<'de, T: Spot, const N: usize> Deserialize<'de> for Cloud<T, N> {
    fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        struct Read<T, const N: usize>(PhantomData<T>);

        impl<'de, T: Spot, const N: usize> Visitor<'de> for Read<T, N> {
            type Value = Cloud<T, N>;

            fn expecting(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str("a point cloud")
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut from: A) -> Result<Self::Value, A::Error> {
                let scale = from.next_element()?.ok_or_else(cut_off)?;
                let turn = from.next_element()?.ok_or_else(cut_off)?;
                let columns: u8 = from.next_element()?.ok_or_else(cut_off)?;
                if usize::from(columns) != T::COLUMNS {
                    return Err(A::Error::custom("the points have other columns"));
                }
                Ok(Cloud {
                    scale,
                    turn,
                    points: rows(&mut from)?,
                })
            }
        }

        from.deserialize_tuple(4, Read(PhantomData))
    }
}
