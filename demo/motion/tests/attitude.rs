//! The attitude filter, checked against simulated boards whose true orientation is known.

use std::f64::consts::{FRAC_PI_2, TAU};

use embassy_time::{Duration, Instant};
use motion::{
    attitude::{Attitude, AttitudeFilter, Brief, Noise},
    imu::{GRAVITY, Imu},
};
use surf::{
    Ride, Sample,
    control::Timed,
    nalgebra::{Matrix3, Vector3, Vector6},
};

struct Rng(u64);

impl Rng {
    const fn new(seed: u64) -> Self {
        // A seed of 0 would start with a number that is far from random.
        Self((seed + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    /// Uniform in (0, 1].
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) + 1) as f64 / (1_u64 << 53) as f64
    }

    /// Standard normal.
    fn normal(&mut self) -> f64 {
        (-2.0 * self.uniform().ln()).sqrt() * (TAU * self.uniform()).cos()
    }

    fn vector(&mut self, sigma: f64) -> Vector3<f64> {
        Vector3::new(self.normal(), self.normal(), self.normal()) * sigma
    }
}

/// The rotation matrix for a turn of `angle.norm()` around `angle`, by Rodrigues' formula. The
/// tests do not use quaternions, so that they cannot share a mistake with the filter.
fn rotation(angle: Vector3<f64>) -> Matrix3<f64> {
    let size = angle.norm();
    if size < 1e-12 {
        return Matrix3::identity();
    }
    let k = (angle / size).cross_matrix();
    Matrix3::identity() + k * size.sin() + k * k * (1.0 - size.cos())
}

/// The turn that a rotation matrix describes.
fn angle(r: &Matrix3<f64>) -> Vector3<f64> {
    let axis = Vector3::new(
        r[(2, 1)] - r[(1, 2)],
        r[(0, 2)] - r[(2, 0)],
        r[(1, 0)] - r[(0, 1)],
    ) / 2.0;
    let sine = axis.norm();
    if sine < 1e-12 {
        return axis;
    }
    axis * (sine.atan2((r.trace() - 1.0) / 2.0) / sine)
}

const fn at(micros: u64) -> Instant {
    Instant::from_micros(micros)
}

fn reading(gyro: [f64; 3], accel: [f64; 3]) -> Imu<f64> {
    Imu {
        gyro: gyro.into(),
        accel: accel.into(),
    }
}

/// A board that turns, with sensors that are as noisy as the filter believes.
struct World {
    rng: Rng,
    noise: Noise<f64>,
    /// From the board to the room.
    turned: Matrix3<f64>,
    bias: Vector3<f64>,
    micros: u64,
    /// What pushes besides gravity, as the board feels it. It lasts for 0.1 s and then changes, as
    /// the filter believes.
    jolt: Vector3<f64>,
    jolt_until: u64,
}

impl World {
    fn new(seed: u64, noise: Noise<f64>, bias_sigma: f64) -> Self {
        let mut rng = Rng::new(seed);
        Self {
            turned: Matrix3::identity(),
            bias: rng.vector(bias_sigma),
            rng,
            noise,
            micros: 0,
            jolt: Vector3::zeros(),
            jolt_until: 0,
        }
    }

    /// The reading `micros` later. The board turns with `rate`, which depends on the time in
    /// seconds, and speeds up with `push` as seen from the room.
    fn after(
        &mut self,
        micros: u64,
        rate: impl Fn(f64) -> Vector3<f64>,
        push: Vector3<f64>,
    ) -> Sample<Imu<f64>> {
        let (start, dt) = (self.micros as f64 * 1e-6, micros as f64 * 1e-6);
        let steps = 10;
        let step = dt / f64::from(steps);
        for i in 0..steps {
            let middle = start + (f64::from(i) + 0.5) * step;
            self.turned *= rotation(rate(middle) * step);
        }
        self.micros += micros;
        self.bias += self.rng.vector(self.noise.drift * dt.sqrt());
        let up = Vector3::new(0.0, 0.0, GRAVITY);
        // White noise scatters more, the shorter the time over which it is averaged. The first
        // reading may come at 0.
        let averaged = if micros == 0 { 0.01 } else { dt };
        let noise = self.rng.vector(self.noise.gyro / averaged.sqrt());
        let gyro = rate(start + dt) + self.bias + noise;
        if self.micros >= self.jolt_until {
            self.jolt = self.rng.vector(self.noise.accel);
            self.jolt_until += 100_000;
        }
        let accel = self.turned.transpose() * (up + push) + self.jolt;
        Sample::new(at(self.micros), Imu { gyro, accel })
    }

    /// The filter's error: angles around the board's axes, and the bias.
    fn error(&self, seen: &Attitude<f64>) -> Vector6<f64> {
        let seen_turned = seen.orientation.to_rotation_matrix().into_inner();
        let angle = angle(&(seen_turned.transpose() * self.turned));
        let bias = self.bias - seen.bias;
        Vector6::new(angle.x, angle.y, angle.z, bias.x, bias.y, bias.z)
    }

    /// The angle between the true and the seen direction of up.
    fn tilt_error(&self, seen: &Attitude<f64>) -> f64 {
        let up = self.turned.transpose() * Vector3::z();
        up.cross(&seen.up()).norm().atan2(up.dot(&seen.up()))
    }
}

/// A hand that turns the board in all directions, at up to about 3 rad/s.
fn waving(t: f64) -> Vector3<f64> {
    Vector3::new(
        1.5 * (0.9 * t).sin(),
        1.2 * (1.3 * t + 1.0).sin(),
        1.0 * (0.7 * t + 2.0).sin(),
    )
}

#[test]
fn the_first_reading_says_where_up_is() {
    // What is felt when lying still, and the roll and pitch that belong to it.
    let half = GRAVITY / 2.0_f64.sqrt();
    for (accel, roll, pitch) in [
        ([0.0, 0.0, GRAVITY], 0.0, 0.0),
        ([0.0, GRAVITY, 0.0], 90.0, 0.0),
        ([0.0, -GRAVITY, 0.0], -90.0, 0.0),
        ([0.0, half, half], 45.0, 0.0),
        ([0.0, half, -half], 135.0, 0.0),
        // x points down, then up.
        ([-half, 0.0, half], 0.0, 45.0),
        ([half, 0.0, half], 0.0, -45.0),
        ([-GRAVITY, 0.0, 0.0], 0.0, 90.0),
        // Upside down.
        ([0.0, 0.0, -GRAVITY], 180.0, 0.0),
    ] {
        let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
        let seen = filter.ride(Sample::new(at(0), reading([0.0; 3], accel)));
        let seen = seen.unwrap().value;
        let up = Vector3::from(accel) / GRAVITY;
        assert!((seen.up() - up).norm() < 1e-9, "{accel:?}: {}", seen.up());
        // At 90 degrees of pitch there is no roll.
        if pitch < 90.0 {
            let off = (seen.roll().to_degrees() - roll).rem_euclid(360.0);
            assert!(off.min(360.0 - off) < 1e-6, "{accel:?}: {}", seen.roll());
        }
        assert!((seen.pitch().to_degrees() - pitch).abs() < 1e-6);
    }
}

#[test]
fn it_turns_the_way_the_gyroscope_says() {
    // Without trust in the accelerometer, a quarter turn around each axis.
    let blind = Noise {
        accel: 1e6,
        ..Noise::default()
    };
    let quarter = |rate: [f64; 3]| {
        let mut filter = Timed::new(AttitudeFilter::new(blind).with_bias(Vector3::zeros(), 1e-9));
        let mut last = None;
        for i in 0..=100 {
            let sample = Sample::new(at(i * 10_000), reading(rate, [0.0, 0.0, GRAVITY]));
            last = filter.ride(sample);
        }
        last.unwrap().value
    };

    // Around x, y goes to where z was.
    let seen = quarter([FRAC_PI_2, 0.0, 0.0]);
    assert!((seen.up() - Vector3::y()).norm() < 1e-6, "{}", seen.up());
    assert!((seen.roll() - FRAC_PI_2).abs() < 1e-6);
    // Around y, x goes down.
    let seen = quarter([0.0, FRAC_PI_2, 0.0]);
    assert!((seen.up() + Vector3::x()).norm() < 1e-6, "{}", seen.up());
    assert!((seen.pitch() - FRAC_PI_2).abs() < 1e-6);
    // Around z, it stays level.
    let seen = quarter([0.0, 0.0, FRAC_PI_2]);
    assert!((seen.up() - Vector3::z()).norm() < 1e-6, "{}", seen.up());
    assert!((seen.yaw() - FRAC_PI_2).abs() < 1e-6);
}

#[test]
fn the_claimed_uncertainty_is_the_real_one() {
    let noise = Noise {
        gyro: 0.001,
        drift: 0.000_5,
        accel: 0.5,
        arm: 0.0,
    };
    let runs = 1000;
    // Still for 3 s, moving for 6 s, and still again.
    let moves = |t: f64| (3.0..9.0).contains(&t);
    let rate = |t: f64| {
        if moves(t) {
            waving(t)
        } else {
            Vector3::zeros()
        }
    };
    let times = [1.0, 2.9, 3.5, 6.0, 8.9, 9.3, 12.0];
    let mut sizes = [0.0; 7];
    let (mut tilt, mut yaw) = ([0.0; 7], [0.0; 7]);
    for seed in 0..runs {
        let mut world = World::new(seed, noise, 0.05);
        let mut filter = Timed::new(AttitudeFilter::new(noise).with_bias(Vector3::zeros(), 0.05));
        let mut next = 0;
        for i in 0..1250 {
            // Uneven steps, as in real life. The yaw is measured from the first reading, so the
            // board must not turn before it.
            let micros = if i == 0 {
                0
            } else {
                5_000 + (i * 7919) % 10_000
            };
            let t = world.micros as f64 * 1e-6;
            // How strongly a still board is pushed.
            world.noise.accel = if moves(t) { 0.5 } else { 0.1 };
            let sample = world.after(micros, rate, Vector3::zeros());
            let seen = filter.ride(sample).unwrap().value;
            if next == times.len() || t < times[next] {
                continue;
            }
            // The size of the error compared to what is claimed. It averages 6 for 6 numbers.
            let error = world.error(&seen);
            sizes[next] += error.dot(&(seen.covariance.try_inverse().unwrap() * error)) / 1000.0;
            let up = seen.up();
            let angle = error.fixed_rows::<3>(0).into_owned();
            let (aside, along) = (up.cross(&angle).norm(), up.dot(&angle));
            // Two horizontal axes.
            tilt[next] += (aside / seen.tilt_sigma()).powi(2) / 2000.0;
            yaw[next] += (along / seen.yaw_sigma()).powi(2) / 1000.0;
            next += 1;
        }
        assert_eq!(next, times.len());
    }
    // Below 6 it is more careful than necessary, because it takes uneven pushes for longer ones.
    for (i, t) in times.into_iter().enumerate() {
        assert!((4.4..6.5).contains(&sizes[i]), "all at {t} s: {}", sizes[i]);
        assert!((0.6..1.2).contains(&tilt[i]), "tilt at {t} s: {}", tilt[i]);
        assert!((0.8..1.2).contains(&yaw[i]), "yaw at {t} s: {}", yaw[i]);
    }
}

/// A gyroscope and an accelerometer as they are in cheap chips.
const fn real_chip() -> Noise<f64> {
    Noise {
        gyro: 0.015_f64.to_radians(),
        drift: 1e-5,
        accel: 0.03,
        arm: 0.0,
    }
}

const STILL: fn(f64) -> Vector3<f64> = |_| Vector3::new(0.0, 0.0, 0.0);

#[test]
fn it_learns_the_bias_it_can_see_and_admits_the_rest() {
    let mut world = World::new(5, real_chip(), 0.0);
    world.bias = Vector3::new(0.08, -0.05, 0.06);
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    let mut seen = None;
    for _ in 0..200 * 60 {
        seen = filter.ride(world.after(5_000, STILL, Vector3::zeros()));
    }
    let flat = seen.unwrap().value;
    // Lying flat, x and y are horizontal, and z is not.
    let sigma = |seen: &Attitude<f64>, i: usize| seen.covariance[(i + 3, i + 3)].sqrt();
    for i in 0..2 {
        assert!(
            (flat.bias[i] - world.bias[i]).abs() < 0.002,
            "{}",
            flat.bias
        );
        assert!(sigma(&flat, i) < 0.003, "{}", sigma(&flat, i));
    }
    assert!(flat.bias.z.abs() < 0.01, "{}", flat.bias);
    // It started out with 0.1, and no reading can have said more.
    assert!(sigma(&flat, 2) > 0.09, "{}", sigma(&flat, 2));
    // It does not notice that the yaw is wrong, but says that it does not know.
    let yaw_error = world.error(&flat).z.abs();
    assert!(yaw_error > 1.0 && flat.yaw_sigma() > 1.0);
    assert!(flat.tilt_sigma().to_degrees() < 1.0);

    // On its side, z is horizontal.
    let tip = |_| Vector3::new(FRAC_PI_2, 0.0, 0.0);
    for _ in 0..200 {
        filter.ride(world.after(5_000, tip, Vector3::zeros()));
    }
    for _ in 0..200 * 60 {
        seen = filter.ride(world.after(5_000, STILL, Vector3::zeros()));
    }
    let side = seen.unwrap().value;
    assert!((side.bias - world.bias).norm() < 0.004, "{}", side.bias);
    // The last reading said that it turned, but only because of the bias.
    assert!(side.rate.norm() < 0.02, "{}", side.rate);
}

/// Still for 3 seconds, and then `rate`.
fn after_a_moment(rate: impl Fn(f64) -> Vector3<f64>) -> impl Fn(f64) -> Vector3<f64> {
    move |t| if t < 3.0 { Vector3::zeros() } else { rate(t) }
}

/// The largest tilt error in degrees with the default settings, between 40 and 60 seconds. The board
/// is still for the first 3 seconds. The gyroscope is known to `sigma`, in rad/s.
fn worst(seed: u64, sigma: f64, push: impl Fn(f64) -> Vector3<f64>) -> f64 {
    let mut world = World::new(seed, real_chip(), sigma);
    let mut filter =
        Timed::new(AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), sigma));
    let mut worst = 0.0_f64;
    for i in 0..200 * 60 {
        let t = world.micros as f64 * 1e-6;
        let push = if t < 3.0 { Vector3::zeros() } else { push(t) };
        let sample = world.after(5_000, after_a_moment(waving), push);
        let seen = filter.ride(sample).unwrap().value;
        if i > 200 * 40 {
            worst = worst.max(world.tilt_error(&seen));
        }
    }
    worst.to_degrees()
}

#[test]
fn shaking_does_little_and_speeding_up_does_a_lot() {
    // Back and forth 3 times per second with 5 m/s², which is 27 degrees for the accelerometer
    // alone.
    let shake = |t: f64| Vector3::new(5.0 * (3.0 * TAU * t).sin(), 0.0, 0.0);
    for seed in 0..5 {
        // After a calibration.
        let calm = worst(seed, 0.01, |_| Vector3::zeros());
        let shaken = worst(seed, 0.01, shake);
        assert!(calm < 2.0 && shaken < 4.0, "{calm} {shaken}");
        // Without one, it never learns the offset of the axis that was vertical at the start.
        let calm = worst(seed, 0.05, |_| Vector3::zeros());
        let shaken = worst(seed, 0.05, shake);
        assert!(calm < 4.0 && shaken < 8.0, "{calm} {shaken}");
        // 1 m/s² all the time, as documented.
        let pushed = worst(seed, 0.01, |_| Vector3::x());
        assert!((4.0..8.0).contains(&pushed), "{pushed}");
    }
}

#[test]
fn a_push_from_nowhere_is_mostly_ignored() {
    // A car that speeds up. The accelerometer is off by 6 degrees all that time.
    let mut world = World::new(5, real_chip(), 0.01);
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    let mut errors = vec![];
    for i in 0..200 * 80 {
        let pushed = (200 * 60..200 * 70).contains(&i);
        let push = Vector3::x() * if pushed { 1.0 } else { 0.0 };
        let sample = world.after(5_000, STILL, push);
        let seen = filter.ride(sample).unwrap().value;
        errors.push(world.tilt_error(&seen).to_degrees());
    }
    for (after, most) in [(2, 0.4), (5, 1.2), (10, 3.0), (15, 0.5)] {
        let error = errors[200 * (60 + after)];
        assert!(error < most, "{after} s: {error}");
    }
}

#[test]
fn a_steady_turn_is_not_an_offset() {
    // On a turntable, both sensors read the same all the time.
    let mut world = World::new(6, real_chip(), 0.0);
    let mut filter =
        Timed::new(AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), 0.01));
    // Tilted, so that all axes turn.
    for _ in 0..200 {
        let tip = |_| Vector3::new(0.7, 0.0, 0.0);
        filter.ride(world.after(5_000, tip, Vector3::zeros()));
    }
    let mut last = None;
    for _ in 0..200 * 60 {
        let around = world.turned.transpose() * Vector3::z() * 0.2;
        last = filter.ride(world.after(5_000, |_| around, Vector3::zeros()));
    }
    let seen = last.unwrap().value;
    assert!((seen.bias - world.bias).amax() < 0.01, "{}", seen.bias);
    assert!(world.tilt_error(&seen).to_degrees() < 1.0);
}

#[test]
fn it_claims_the_same_at_any_sample_rate() {
    let claimed = |hz: u64| {
        let swing = Swing::irregular(3, Vector3::new(0.0, 0.0, -0.1), (2.0, 1e9));
        let mut filter =
            Timed::new(AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), 0.01));
        let mut last = None;
        let mut rng = Rng::new(1);
        for i in 0..hz * 30 {
            let (_, mut reading) = swing.at(i as f64 / hz as f64);
            // At a high rate, this looks like a rate that changes very fast.
            reading.gyro += rng.vector(real_chip().gyro * (hz as f64).sqrt());
            last = filter.ride(Sample::new(at(i * 1_000_000 / hz), reading));
        }
        last.unwrap().value.tilt_sigma()
    };
    let usual = claimed(200);
    for hz in [50, 100, 1000] {
        let ratio = claimed(hz) / usual;
        assert!((ratio - 1.0).abs() < 0.1, "{hz} Hz: {ratio}");
    }
}

/// A board that swings around a joint, as everything does that a person holds. Unlike a push from
/// outside, the acceleration belongs to the rotation, so it never averages out by itself.
struct Swing {
    /// From the joint to the board, in the board's axes and in m.
    arm: Vector3<f64>,
    /// Axis and size in rad, speed in rad/s, and where it starts.
    parts: Vec<(Vector3<f64>, f64, f64)>,
    /// When it begins and ends to move, in seconds.
    during: (f64, f64),
}

impl Swing {
    /// About 15 degrees around each axis, 0.3 to 1.5 times per second, never the same twice.
    fn irregular(seed: u64, arm: Vector3<f64>, during: (f64, f64)) -> Self {
        let mut rng = Rng::new(seed);
        let part = |i: usize| {
            let mut axis = Vector3::zeros();
            axis[i % 3] = 15.0_f64.to_radians() * rng.normal() / 3.0_f64.sqrt();
            (axis, TAU * (0.3 + 1.2 * rng.uniform()), TAU * rng.uniform())
        };
        let parts = (0..9).map(part).collect();
        Self { arm, parts, during }
    }

    fn turned(&self, t: f64) -> Matrix3<f64> {
        // It takes a second to get going, and one to stop.
        let ramp = |t: f64| {
            let t = t.clamp(0.0, 1.0);
            t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)
        };
        let size = ramp(t - self.during.0) * (1.0 - ramp(t - self.during.1));
        let sum =
            |(axis, speed, start): &(Vector3<f64>, f64, f64)| axis * (speed * t + start).sin();
        rotation(self.parts.iter().map(sum).sum::<Vector3<f64>>() * size)
    }

    /// The true up in the board's axes, and what perfect sensors read. The acceleration is the
    /// second derivative of the position, so nothing here knows a formula for swinging.
    fn at(&self, t: f64) -> (Vector3<f64>, Imu<f64>) {
        let h = 1e-4;
        let (before, now, after) = (self.turned(t - h), self.turned(t), self.turned(t + h));
        let push = (before + after - now * 2.0) * self.arm / (h * h);
        let up = now.transpose() * Vector3::z();
        let gyro = angle(&(before.transpose() * after)) / (2.0 * h);
        let accel = now.transpose() * push + up * GRAVITY;
        (up, Imu { gyro, accel })
    }
}

/// How the default filter did.
struct Score {
    /// Typical (rms) error of the tilt in degrees.
    error: f64,
    /// The mean of the squared error compared to what is claimed. Above 1, it claims too much.
    ratio: f64,
    /// The largest error of the bias at the end, in degrees per second.
    bias: f64,
}

/// Follows a board for 2 minutes and judges the second one.
fn follow(swing: &Swing, seed: u64) -> Score {
    let mut rng = Rng::new(seed + 1000);
    let bias = rng.vector(0.02);
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    let (mut square, mut ratio, mut last) = (0.0, 0.0, None);
    for i in 0..200 * 120_u64 {
        let (up, mut reading) = swing.at(i as f64 / 200.0);
        reading.gyro += bias + rng.vector(0.002);
        reading.accel += rng.vector(0.02);
        let seen = filter
            .ride(Sample::new(at(i * 5_000), reading))
            .unwrap()
            .value;
        if i >= 200 * 60 {
            let error = up.angle(&seen.up());
            square += error * error / 12_000.0;
            // Two horizontal axes.
            ratio += error * error / (2.0 * seen.tilt_sigma().powi(2)) / 12_000.0;
        }
        last = Some(seen);
    }
    Score {
        error: square.sqrt().to_degrees(),
        ratio,
        bias: (last.unwrap().bias - bias).amax().to_degrees(),
    }
}

#[test]
fn it_survives_a_swinging_arm() {
    // It hangs down, stands up, or points to the side.
    for (arm, most) in [
        (Vector3::zeros(), 0.5),
        (Vector3::new(0.0, 0.0, -0.1), 1.0),
        (Vector3::new(0.0, 0.0, -0.2), 2.0),
        (Vector3::new(0.0, 0.0, 0.2), 2.0),
        (Vector3::new(0.0, 0.2, 0.0), 2.5),
        (Vector3::new(0.0, 0.0, -0.35), 3.0),
    ] {
        let mut ratios = 0.0;
        for seed in 0..20 {
            let score = follow(&Swing::irregular(seed, arm, (5.0, 1e9)), seed);
            assert!(score.error < most, "{arm:?}, {seed}: {}°", score.error);
            // The filter starts out with 6 °/s, and may not know better about the vertical axis.
            assert!(score.bias < 6.0, "{arm:?}, {seed}: {} °/s", score.bias);
            ratios += score.ratio / 20.0;
        }
        assert!(ratios < 1.0, "{arm:?} claims too much: {ratios}");
    }
}

#[test]
fn it_never_loses_the_bias_even_without_a_still_moment() {
    for seed in 0..20 {
        let swing = Swing::irregular(seed, Vector3::new(0.0, 0.0, -0.2), (-9.0, 1e9));
        let score = follow(&swing, seed);
        assert!(score.error < 6.0, "{seed}: {}", score.error);
        assert!(score.bias < 6.0, "{seed}: {}", score.bias);
    }
}

#[test]
fn after_swinging_it_settles_on_the_table() {
    for seed in 0..10 {
        let swing = Swing::irregular(seed, Vector3::new(0.0, 0.0, -0.2), (5.0, 60.0));
        let score = follow(&swing, seed);
        // The second minute, with the last second of movement.
        assert!(score.error < 0.5, "{seed}: {}", score.error);
    }
}

#[test]
fn a_wrong_start_is_corrected_within_seconds() {
    // The first reading is taken while something pushes sideways, so it is 27 degrees off.
    let mut world = World::new(3, real_chip(), 0.0);
    let mut filter =
        Timed::new(AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), 0.001));
    let push = |i| if i < 20 { 5.0 } else { 0.0 } * Vector3::x();
    let mut errors = vec![];
    for i in 0..200 * 10 {
        let sample = world.after(5_000, STILL, push(i));
        let seen = filter.ride(sample).unwrap().value;
        errors.push(world.tilt_error(&seen).to_degrees());
    }
    assert!((errors[0] - 27.0).abs() < 1.0, "{}", errors[0]);
    assert!(errors[1000] < 1.0, "{}", errors[1000]);
}

#[test]
fn no_position_is_special() {
    // Loops around each axis pass through straight up, straight down and upside down.
    for axis in [Vector3::x(), Vector3::y(), Vector3::new(0.6, 0.8, 0.0)] {
        let mut world = World::new(9, real_chip(), 0.01);
        let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
        for i in 0..200 * 30 {
            let sample = world.after(5_000, after_a_moment(|_| axis * 2.0), Vector3::zeros());
            let seen = filter.ride(sample).unwrap().value;
            if i > 200 * 10 {
                let error = world.tilt_error(&seen).to_degrees();
                assert!(error < 0.5, "{error} at {}", world.micros);
            }
        }
    }
}

#[test]
fn being_upside_down_is_noticed() {
    // It believes to be upright with some certainty, but gravity comes from the other side.
    let mut filter =
        Timed::new(AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), 0.001));
    let mut ride = |i: u64, z| {
        let sample = Sample::new(at(i * 5_000), reading([0.0; 3], [0.0, 0.0, z]));
        filter.ride(sample).unwrap().value
    };
    ride(0, GRAVITY);
    let mut seen = None;
    for i in 1..200 * 60 {
        seen = Some(ride(i, -GRAVITY));
    }
    let up = seen.unwrap().up();
    assert!((up + Vector3::z()).norm() < 0.01, "{up}");
}

#[test]
fn it_finds_up_anew_after_a_gap() {
    let mut world = World::new(4, real_chip(), 0.03);
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    let mut last = None;
    for _ in 0..200 * 30 {
        last = filter.ride(world.after(5_000, waving, Vector3::zeros()));
    }
    let before = last.unwrap().value;
    // Within the limit, it trusts the gyroscope.
    let seen = filter.ride(world.after(200_000, waving, Vector3::zeros()));
    assert!(seen.unwrap().value.yaw_sigma() < 1.0);
    // Turned by about a quarter while nobody was looking.
    let tip = |_| Vector3::new(1.5, 0.0, 0.0);
    let seen = filter.ride(world.after(1_000_000, tip, Vector3::zeros()));
    let seen = seen.unwrap().value;
    assert!(world.tilt_error(&seen).to_degrees() < 1.0);
    assert!(seen.yaw_sigma().to_degrees() > 100.0);
    assert!((seen.bias - before.bias).norm() < 0.01);
    assert_eq!(seen.verdict.values, 0);
}

#[test]
fn readings_that_make_no_sense_do_no_harm() {
    let good = reading([0.0; 3], [0.0, 0.0, GRAVITY]);
    let nan = f64::NAN;
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    let mut ride = |micros, value| filter.ride(Sample::new(at(micros), value));

    // Nothing to start with: no gravity, no numbers.
    assert!(ride(0, reading([0.0; 3], [0.0; 3])).is_none());
    assert!(ride(0, reading([0.0; 3], [nan, 0.0, GRAVITY])).is_none());
    assert!(ride(0, reading([nan, 0.0, 0.0], [0.0, 0.0, GRAVITY])).is_none());
    assert!(ride(5_000, good).is_some());

    // Later the gyroscope carries on alone.
    for (micros, accel) in [
        (10_000, [0.0; 3]),
        (15_000, [nan; 3]),
        (20_000, [f64::INFINITY, 0.0, 0.0]),
    ] {
        let seen = ride(micros, reading([0.0; 3], accel)).unwrap().value;
        assert!(!seen.verdict.accepted, "{accel:?}");
        assert!((seen.up() - Vector3::z()).norm() < 1e-9);
    }
    // Without a turning rate there is nothing, and the next reading bridges it.
    assert!(ride(25_000, reading([nan; 3], [0.0, 0.0, GRAVITY])).is_none());
    // Too late.
    assert!(ride(19_000, good).is_none());
    let seen = ride(30_000, good).unwrap();
    assert!(seen.value.verdict.accepted);
    assert_eq!(seen.at, at(30_000));
}

#[test]
fn two_readings_at_the_same_time_are_fine() {
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    for (micros, rate) in [(0, 0.0), (5_000, 0.1), (5_000, 0.3), (10_000, 0.1)] {
        let value = reading([rate, 0.0, 0.0], [0.0, 0.0, GRAVITY]);
        let seen = filter.ride(Sample::new(at(micros), value)).unwrap().value;
        assert!(seen.verdict.accepted, "{micros} {rate}");
        assert!(seen.up().z > 0.99 && seen.tilt_sigma() < 0.1, "{seen:?}");
    }
    // It must not forget how to judge a swing after that either.
    let claimed = |twice: bool| {
        let swing = Swing::irregular(3, Vector3::new(0.0, 0.0, -0.2), (2.0, 1e9));
        let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
        let mut last = None;
        for i in 0..200 * 10 {
            let sample = Sample::new(at(i * 5_000), swing.at(i as f64 / 200.0).1);
            if twice && i == 300 {
                filter.ride(sample);
            }
            last = filter.ride(sample);
        }
        last.unwrap().value.tilt_sigma()
    };
    assert!((claimed(true) / claimed(false) - 1.0).abs() < 0.01);
}

#[test]
fn one_wrong_timestamp_does_not_stop_it() {
    // From the future, and from long ago.
    for (wrong, most) in [(3_600_000_000, 7), (1_000, 1)] {
        let mut filter =
            Timed::new(AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), 0.001));
        let mut lost = 0;
        let mut last = None;
        for i in 0..4_000_u64 {
            let micros = if i == 1_000 { wrong } else { i * 5_000 };
            let sample = Sample::new(at(micros), reading([0.0; 3], [0.0, 0.0, GRAVITY]));
            let seen = filter.ride(sample);
            lost += u32::from(seen.is_none());
            last = seen.or(last);
        }
        assert_eq!(lost, most, "{wrong}");
        // Nobody knows what happened in an hour. An old one means nothing.
        let yaw = last.unwrap().value.yaw_sigma();
        assert_eq!(yaw > 1.7, wrong > 1_000_000, "{wrong}: {yaw}");
    }
}

#[test]
fn it_keeps_what_is_known_about_the_timing() {
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    for micros in [0, 5_000] {
        let sample = Sample::new(at(micros), reading([0.0; 3], [0.0, 0.0, GRAVITY]))
            .give_or_take(Duration::from_micros(150));
        assert_eq!(filter.ride(sample).unwrap().timing, sample.timing);
    }
}

#[test]
fn the_brief_version_says_the_same_in_less_memory() {
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    // It leans, and it turns.
    let sample = |i: u64| Sample::new(at(i * 5_000), reading([0.1, 0.0, 0.5], [3.0, -2.0, 9.0]));
    let full = (0..200)
        .filter_map(|i| filter.ride(sample(i)))
        .last()
        .unwrap();
    let brief = full.value.brief();
    assert_eq!(brief.up(), full.value.up());
    assert_eq!(
        [brief.roll(), brief.pitch(), brief.yaw()].map(f64::to_bits),
        [full.value.roll(), full.value.pitch(), full.value.yaw()].map(f64::to_bits)
    );
    assert_eq!(
        [brief.tilt_sigma, brief.yaw_sigma].map(f64::to_bits),
        [full.value.tilt_sigma(), full.value.yaw_sigma()].map(f64::to_bits)
    );
    assert_eq!((brief.rate, brief.accepted), (full.value.rate, true));
    // The docs promise 56. The full one has 216 where addresses have 32 bits.
    assert_eq!(size_of::<Sample<Attitude<f32>>>(), 232);
    assert_eq!(size_of::<Sample<Brief<f32>>>(), 56);
}

#[test]
fn it_can_lie_around_for_hours() {
    // The uncertainty of the yaw grows all that time. In single precision, a number that is too
    // large next to small ones would spoil those.
    let mut rng = Rng::new(2);
    let mut filter = Timed::new(AttitudeFilter::<f32>::new(Noise::default()));
    let mut claimed = vec![];
    // 50 readings per second for 3 hours.
    for i in 0..50 * 3600 * 3_u64 {
        let still = reading([0.0; 3], [0.0, 0.0, GRAVITY]);
        let reading = Imu {
            gyro: (still.gyro + rng.vector(0.002)).cast::<f32>(),
            accel: (still.accel + rng.vector(0.02)).cast::<f32>(),
        };
        let seen = filter
            .ride(Sample::new(at(i * 20_000), reading))
            .unwrap()
            .value;
        if i % (50 * 600) == 50 * 60 {
            claimed.push(seen.tilt_sigma().to_degrees());
            assert!(seen.up().z > 0.99999);
        }
        // Nothing is more uncertain than any direction, which is 104 degrees.
        assert!(seen.yaw_sigma() < 1.82, "{}", seen.yaw_sigma());
    }
    let (least, most) = claimed
        .iter()
        .fold((f32::MAX, 0.0_f32), |(a, b), c| (a.min(*c), b.max(*c)));
    assert!(most < 1.3 * least, "{claimed:?}");
}

#[test]
fn single_precision_is_enough() {
    let mut world = World::new(8, real_chip(), 0.05);
    let mut single = Timed::new(AttitudeFilter::<f32>::new(Noise::default()));
    let mut double = Timed::new(AttitudeFilter::<f64>::new(Noise::default()));
    // A quarter of an hour at 200 readings per second.
    for i in 0..200 * 60 * 15 {
        let sample = world.after(5_000, waving, Vector3::zeros());
        let a = single.ride(sample.map(|value| Imu {
            gyro: value.gyro.cast(),
            accel: value.accel.cast(),
        }));
        let (a, b) = (a.unwrap().value, double.ride(sample).unwrap().value);
        if i % 200 == 0 {
            let off = (a.up().cast::<f64>() - b.up()).norm();
            assert!(off < 1e-3, "{off} after {i}");
            assert!(a.covariance.cholesky().is_some(), "after {i}");
            let (a, b) = (f64::from(a.tilt_sigma()), b.tilt_sigma());
            assert!((a / b - 1.0).abs() < 0.01, "{a} {b}");
        }
    }
}

#[test]
fn splitting_a_step_changes_nothing() {
    // Only the gyroscope, lying still. What it does not know then follows a formula.
    let noise = Noise {
        gyro: 0.02_f64,
        drift: 0.03,
        accel: 1e9,
        arm: 0.0,
    };
    let bias = 0.04_f64;
    let after = |steps: u64| {
        let mut filter = Timed::new(
            AttitudeFilter::new(noise)
                .with_bias(Vector3::zeros(), bias)
                .with_longest_gap(10.0),
        );
        let mut last = None;
        for i in 0..=steps {
            let micros = i * 2_000_000 / steps;
            last = filter.ride(Sample::new(at(micros), reading([0.0; 3], [0.0, 0.0, 9.8])));
        }
        last.unwrap().value.covariance
    };
    // The yaw, after 2 s.
    let (n, w, b) = (0.02_f64.powi(2), 0.03_f64.powi(2), bias.powi(2));
    let yaw = n * 2.0 + b * 4.0 + w * 8.0 / 3.0;
    let both = -b * 2.0 - w * 2.0;
    for steps in [1, 2, 50] {
        let covariance = after(steps);
        assert!((covariance[(2, 2)] / yaw - 1.0).abs() < 1e-6, "{steps}");
        assert!((covariance[(2, 5)] / both - 1.0).abs() < 1e-6, "{steps}");
        assert!((covariance[(5, 5)] / (b + w * 2.0) - 1.0).abs() < 1e-6);
    }
}

#[test]
fn a_correction_is_proportional_to_the_angle() {
    // Two readings that count the same, 150 degrees apart, meet in the middle.
    let mut filter =
        Timed::new(AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), 1e-6));
    let mut roll = 0.0_f64;
    for (micros, angle) in [(0, 0.0), (100_000, 150.0_f64.to_radians())] {
        let accel = [0.0, GRAVITY * angle.sin(), GRAVITY * angle.cos()];
        let seen = filter.ride(Sample::new(at(micros), reading([0.0; 3], accel)));
        roll = seen.unwrap().value.roll().to_degrees();
    }
    assert!((roll - 75.0).abs() < 0.5, "{roll}");
}
