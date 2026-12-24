//! Calculations that have to give the same numbers on a chip and on a computer.
//!
//! If they did not, a recording from a chip could not be replayed exactly. Each function calculates
//! something and returns a checksum of all bits of all results. The program for the chip compares it
//! with the constants here, and so does a test on a computer.
#![no_std]

use embassy_time::Instant;
use motion::{
    attitude::{Attitude, AttitudeFilter, Noise},
    imu::{GRAVITY, Imu},
};
use skeg::kalman::{Estimate, Kalman, LinearMotion, ScalarSensor};
use surf::{
    Ride, RideExt, Sample,
    control::Timed,
    nalgebra::{Matrix2, RowVector2, UnitQuaternion, Vector2, Vector3},
    ops::{LowPass, RollingStats},
    watch::{Checks, Monitor},
};

/// What [`attitude`] returns.
pub const ATTITUDE: u32 = 0x3872_ccc0;
/// What [`kalman`] returns.
pub const KALMAN: u32 = 0x77fb_cf5a;
/// What [`checks`] returns.
pub const CHECKS: u32 = 0x697c_3aef;

/// Mixes all bits of all numbers. This is FNV-1a.
struct Checksum(u32);

impl Checksum {
    const fn new() -> Self {
        Self(0x811c_9dc5)
    }

    fn add(&mut self, bits: u32) {
        for byte in bits.to_le_bytes() {
            self.0 = (self.0 ^ u32::from(byte)).wrapping_mul(0x0100_0193);
        }
    }

    fn all<'a>(&mut self, numbers: impl IntoIterator<Item = &'a f32>) {
        for number in numbers {
            self.add(number.to_bits());
        }
    }
}

/// Noise that is the same everywhere, because it is made from integers.
#[derive(Debug)]
pub struct Rng(pub u64);

impl Rng {
    /// From -1 to 1.
    pub fn number(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        // 24 bits fit into an `f32` exactly.
        (self.0 >> 40) as f32 / 8_388_608.0 - 1.0
    }

    /// Three of them.
    pub fn vector(&mut self) -> Vector3<f32> {
        Vector3::from_fn(|_, _| self.number())
    }
}

/// How fast the board turns in [`imu`], in rad/s.
const TURN: f32 = 0.5;

/// How many readings [`imu`] gives per second.
const RATE: u16 = 200;

/// The `i`th reading of a board that turns around its x axis, with noise and an offset.
pub fn imu(i: u16, rng: &mut Rng) -> Sample<Imu<f32>> {
    let turned = UnitQuaternion::from_scaled_axis(Vector3::x() * roll(i));
    let up = turned.inverse_transform_vector(&Vector3::z());
    let value = Imu {
        gyro: Vector3::new(TURN + 0.02, -0.01, 0.0) + rng.vector() * 0.01,
        accel: up * GRAVITY as f32 + rng.vector() * 0.2,
    };
    let millis = 1_000 / u64::from(RATE) * u64::from(i);
    Sample::new(Instant::from_millis(1_000 + millis), value)
}

/// How far that board has really turned by then, in rad.
fn roll(i: u16) -> f32 {
    f32::from(i) * TURN / f32::from(RATE)
}

/// Finds the orientation of a turning board for five seconds.
///
/// # Panics
///
/// If the result is further off than it should be.
#[must_use]
pub fn attitude() -> u32 {
    let (mut rng, mut sum) = (Rng(1), Checksum::new());
    let mut filter = Timed::new(AttitudeFilter::<f32>::new(Noise::default()));
    for i in 0..5 * RATE {
        let Some(out) = filter.ride(imu(i, &mut rng)) else {
            panic!("reading {i} was dropped");
        };
        let Attitude {
            orientation,
            rate,
            bias,
            covariance,
            ..
        } = &out.value;
        let (w, v) = orientation.quaternion();
        sum.all(v.iter().chain([&w]).chain(rate).chain(bias));
        sum.all(covariance);
        let off = (out.value.roll() - roll(i)).abs();
        assert!(off < 0.1, "off by {off} rad at reading {i}");
    }
    sum.0
}

/// Follows something that moves, by its position.
#[must_use]
pub fn kalman() -> u32 {
    let (mut rng, mut sum) = (Rng(2), Checksum::new());
    let mut filter = position_filter();
    for i in 0..500_u16 {
        let position = f32::from(i) * 0.03 + rng.number();
        if let Some(out) = filter.ride(at(i, position)) {
            sum.all(&out.value.estimate.mean);
            sum.all(&out.value.estimate.covariance);
        }
    }
    sum.0
}

/// A filter for position and speed that gets positions.
#[must_use]
pub fn position_filter() -> Timed<Kalman<f32, 2, LinearMotion<f32, 2>, ScalarSensor<f32, 2>>> {
    let motion = LinearMotion::new(Matrix2::new(0.0, 1.0, 0.0, 0.0), Matrix2::identity());
    let start = Estimate::new(Vector2::zeros(), Matrix2::identity());
    let sensor = ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.5);
    Timed::new(Kalman::new(motion, sensor, start))
}

/// Looks for trouble in a signal that gets worse, and smooths it.
#[must_use]
pub fn checks() -> u32 {
    let (mut rng, mut sum) = (Rng(3), Checksum::new());
    let mut monitor = monitor();
    let mut smooth =
        RollingStats::<f32, 16>::new().then(surf::ops::map(|stats: surf::ops::Stats<f32>| {
            stats.mean + stats.variance
        }));
    let mut low = LowPass::new(embassy_time::Duration::from_millis(100));
    for i in 0..1_000_u16 {
        let step = if i > 600 { 2.0 } else { 0.0 };
        let sample = at(i, rng.number() + step);
        monitor.check(&sample, |warning| {
            sum.add(warning.value.check as u32);
            sum.add(warning.value.value.to_bits());
            sum.add(u32::from(i));
        });
        let smooth = smooth.ride(sample).map(|s| s.value);
        let low = low.ride(sample).map(|s: Sample<f32>| s.value);
        sum.all([smooth, low].iter().flatten());
    }
    sum.0
}

/// Checks with a window of 64 readings.
#[must_use]
pub fn monitor() -> Monitor<f32, 64> {
    let checks = Checks::new().range(-5.0, 5.0).window::<64>();
    Monitor::new("signal", checks.spread(0.1, 2.0).shift(1.0).scale(2.5))
}

/// A value at the `i`th instant, 10 ms apart.
#[must_use]
pub fn at(i: u16, value: f32) -> Sample<f32> {
    Sample::new(Instant::from_millis(1_000 + 10 * u64::from(i)), value)
}
