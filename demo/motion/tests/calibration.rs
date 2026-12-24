//! The calibration, checked against simulated sensors whose errors are known.

use std::f64::consts::TAU;

use embassy_time::Instant;
use motion::{
    Calibrate, Compensate, Leveler, Start,
    attitude::{AttitudeFilter, Noise},
    imu::{Calibrated, Calibration, Calibrator, Failure, GRAVITY, Imu, Poses, Progress, Side},
};
use surf::{
    Either, Ride, Sample,
    control::Timed,
    nalgebra::{Matrix3, Vector3},
};

struct Rng(u64);

impl Rng {
    const fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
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

/// A sensor with errors, which somebody holds in different positions.
struct Bench {
    rng: Rng,
    /// The calibration that would make it perfect.
    truth: Calibration<f64>,
    /// How far the average in each position is off, in m/s².
    disturbed: f64,
    micros: u64,
}

impl Bench {
    /// As far off as the calibrator expects: 0.1 g, 5 % and 0.02 rad.
    fn new(seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let (scale, skew) = (rng.vector(0.05), rng.vector(0.02));
        let truth = Calibration {
            gyro_offset: rng.vector(0.05),
            accel_offset: rng.vector(0.1 * GRAVITY),
            accel_matrix: Matrix3::new(
                1.0 + scale.x,
                skew.x,
                skew.y,
                skew.x,
                1.0 + scale.y,
                skew.z,
                skew.y,
                skew.z,
                1.0 + scale.z,
            ),
        };
        Self {
            rng,
            truth,
            disturbed: 0.03,
            micros: 0,
        }
    }

    /// What the sensor reads for something that is true, with the noise of a cheap chip.
    fn reads(&mut self, truth: Imu<f64>) -> Sample<Imu<f64>> {
        self.micros += 10_000;
        let accel = self.truth.accel_matrix.try_inverse().unwrap() * truth.accel;
        let value = Imu {
            gyro: truth.gyro + self.truth.gyro_offset + self.rng.vector(0.003),
            accel: accel + self.truth.accel_offset + self.rng.vector(0.02),
        };
        Sample::new(Instant::from_micros(self.micros), value)
    }

    fn start(&self, calibrator: &mut Calibrate<f64>) -> Progress<f64> {
        let start = Sample::new(Instant::from_micros(self.micros), Start);
        calibrator.ride(Either::Second(start)).unwrap().value
    }

    /// Holds it with `up` pointing up for a while, and turns it quickly before that. Returns what
    /// the calibrator says.
    fn hold(
        &mut self,
        calibrator: &mut Calibrate<f64>,
        up: Vector3<f64>,
        seconds: f64,
    ) -> Vec<Progress<f64>> {
        let push = self.rng.vector(self.disturbed);
        let mut said = vec![];
        for i in 0..(seconds * 100.0) as u32 + 20 {
            let moving = i < 20;
            let truth = Imu {
                gyro: Vector3::x() * if moving { 2.0 } else { 0.0 },
                accel: up.normalize() * GRAVITY + push,
            };
            let reading = self.reads(truth);
            said.extend(calibrator.ride(Either::First(reading)).map(|s| s.value));
        }
        said
    }

    /// Goes through positions, and returns the last thing that the calibrator says.
    fn go_through(
        &mut self,
        calibrator: &mut Calibrate<f64>,
        ups: &[Vector3<f64>],
    ) -> Progress<f64> {
        let mut last = self.start(calibrator);
        for up in ups {
            if let Some(said) = self.hold(calibrator, *up, 1.2).pop() {
                last = said;
            }
        }
        last
    }

    /// The six sides, each up to about 15 degrees off, as people do it.
    fn sides(&mut self) -> Vec<Vector3<f64>> {
        let sides = Side::ALL.map(Side::up::<f64>);
        let crooked = |up: Vector3<f64>| up + self.rng.vector(0.08);
        sides.map(crooked).to_vec()
    }

    /// The largest tilt in degrees that is left after correcting with `found`, over all positions.
    fn worst_tilt(&self, found: &Calibration<f64>) -> f64 {
        let mut worst = 0.0_f64;
        for i in 0..500 {
            let up = on_a_sphere(i, 500);
            let raw = Imu {
                gyro: Vector3::zeros(),
                accel: self.truth.accel_matrix.try_inverse().unwrap() * up * GRAVITY
                    + self.truth.accel_offset,
            };
            worst = worst.max(found.apply(&raw).accel.angle(&up));
        }
        worst.to_degrees()
    }
}

/// Directions that are spread evenly.
fn on_a_sphere(i: u32, of: u32) -> Vector3<f64> {
    let z = 1.0 - (2.0 * f64::from(i) + 1.0) / f64::from(of);
    let around = f64::from(i) * 2.399_963_229_7;
    let size = (1.0 - z * z).sqrt();
    Vector3::new(size * around.cos(), size * around.sin(), z)
}

/// The middle of each of the 12 edges of a cube.
fn edges() -> Vec<Vector3<f64>> {
    let mut edges = vec![];
    for (a, b) in [(0, 1), (0, 2), (1, 2)] {
        for (x, y) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let mut up = Vector3::zeros();
            (up[a], up[b]) = (x, y);
            edges.push(up);
        }
    }
    edges
}

fn done(progress: Progress<f64>) -> Calibrated<f64> {
    match progress {
        Progress::Done(calibrated) => calibrated,
        other => panic!("{other:?}"),
    }
}

/// The offset in m/s² and the six different elements of the matrix.
fn numbers(c: &Calibration<f64>) -> [f64; 9] {
    let m = c.accel_matrix;
    let o = c.accel_offset;
    [
        o.x,
        o.y,
        o.z,
        m[(0, 0)],
        m[(1, 1)],
        m[(2, 2)],
        m[(0, 1)],
        m[(0, 2)],
        m[(1, 2)],
    ]
}

#[test]
fn the_claimed_uncertainty_is_the_real_one() {
    // With a very unsteady hand, what is known about sensors in general counts as much as the
    // positions.
    for (poses, every_edge, disturbed) in [(6, false, 0.03), (18, true, 0.03), (6, false, 0.5)] {
        let runs = 600;
        let mut spread = [0.0; 9];
        let mut gyro = 0.0;
        let mut refused = 0;
        let seeds = (0..).filter(|seed| Bench::new(*seed).truth.is_plausible());
        for seed in seeds.take(runs) {
            let mut bench = Bench::new(seed);
            bench.disturbed = disturbed;
            let mut calibrator =
                Calibrate::new(Calibrator::new().with_poses(poses).with_noise(disturbed));
            let mut ups = bench.sides();
            if every_edge {
                ups.extend(edges());
            }
            let Progress::Done(found) = bench.go_through(&mut calibrator, &ups) else {
                refused += 1;
                continue;
            };
            let off = found.calibration.gyro_offset - bench.truth.gyro_offset;
            gyro += off.component_div(&found.sigma.gyro_offset).norm_squared() / 3.0;
            let truth = numbers(&bench.truth);
            let (value, sigma) = (numbers(&found.calibration), numbers(&found.sigma));
            for i in 0..9 {
                spread[i] += ((value[i] - truth[i]) / sigma[i]).powi(2);
            }
        }
        // It is found from the scatter of a few positions, so a single one can be far too small or
        // too large. On average it has to be right.
        let gyro = gyro / runs as f64;
        assert!(
            (0.6..1.4).contains(&gyro),
            "{poses} poses, gyroscope: {gyro}"
        );
        // The worst sensors can look even worse than is plausible if the hand is unsteady.
        let allowed = if disturbed > 0.1 { runs / 100 } else { 0 };
        assert!(refused <= allowed, "refused {refused} good ones");
        for (i, sum) in spread.iter().enumerate() {
            let average = sum / runs as f64;
            // Chance alone moves it by 0.06.
            assert!(
                (average - 1.0).abs() < 0.25,
                "{poses} poses, number {i}: {average}"
            );
        }
    }
}

/// As far off as sensors in cheap devices really are: 0.5 m/s², 1.5 % and 0.006 rad. Each axis is
/// tilted in its own way, so all of them together are also turned a little, which nobody can find.
fn cheap(seed: u64) -> Bench {
    let mut bench = Bench::new(seed);
    bench.truth.accel_offset *= 0.5;
    let scale = (bench.truth.accel_matrix - Matrix3::identity()).diagonal() * 0.3;
    let (a, b) = (bench.rng.vector(0.006), bench.rng.vector(0.006));
    let off = Matrix3::new(scale.x, a.x, a.y, a.z, scale.y, b.x, b.y, b.z, scale.z);
    bench.truth.accel_matrix = Matrix3::identity() + off;
    bench
}

#[test]
fn it_leaves_as_little_tilt_as_documented() {
    let typical = |poses: usize| {
        let mut left = vec![];
        let mut before = vec![];
        for seed in 0..200 {
            let mut bench = cheap(seed);
            let mut ups = bench.sides();
            // Mix them, so that the first few differ in all directions.
            ups.extend((0..poses - 6).map(|i| edges()[i * 5 % 12]));
            let mut calibrator = Calibrate::new(Calibrator::new().with_poses(poses));
            let found = done(bench.go_through(&mut calibrator, &ups));
            left.push(bench.worst_tilt(&found.calibration));
            before.push(bench.worst_tilt(&Calibration::none()));
        }
        // What 95 % stay below.
        let most = |list: &mut Vec<f64>| {
            list.sort_by(f64::total_cmp);
            list[190]
        };
        (most(&mut before), most(&mut left))
    };
    for (poses, allowed) in [(6, 1.4), (12, 1.2), (18, 1.0)] {
        let (before, left) = typical(poses);
        assert!(before > 7.0 && left < allowed, "{poses}: {before} {left}");
    }
}

/// When the calibrator has nothing to say.
const NOTHING: [Progress<f64>; 0] = [];

fn waiting(progress: Option<&Progress<f64>>) -> Poses {
    match progress {
        Some(Progress::Waiting(poses)) => *poses,
        other => panic!("{other:?}"),
    }
}

#[test]
fn it_guides_through_the_sides_in_any_order() {
    let mut bench = cheap(1);
    let mut calibrator = Calibrate::new(Calibrator::new());
    // Nothing happens before the start.
    assert_eq!(bench.hold(&mut calibrator, Vector3::z(), 2.0), NOTHING);

    let first = bench.start(&mut calibrator);
    let poses = waiting(Some(&first));
    assert_eq!((poses.sides, poses.taken, poses.wanted), ([false; 6], 0, 6));

    let order = [Side::ZUp, Side::XDown, Side::YUp, Side::ZDown, Side::XUp];
    for (i, side) in order.into_iter().enumerate() {
        // Held for long, but it counts once.
        let said = bench.hold(&mut calibrator, side.up(), 5.0);
        assert_eq!(said.len(), 1, "{side:?}: {said:?}");
        let poses = waiting(said.first());
        assert_eq!(usize::from(poses.taken), i + 1);
        for known in Side::ALL {
            assert_eq!(poses.has(known), order[..=i].contains(&known), "{known:?}");
        }
    }
    // The same side again says nothing new.
    let again = Side::ZUp.up::<f64>() + Vector3::x() * 0.2;
    assert_eq!(bench.hold(&mut calibrator, again, 2.0), NOTHING);
    // Too short.
    let last = Side::YDown.up::<f64>();
    assert_eq!(bench.hold(&mut calibrator, last, 0.8), NOTHING);

    let said = bench.hold(&mut calibrator, last, 1.2);
    assert!(matches!(said[..], [Progress::Done(_)]), "{said:?}");
    // Then it rests.
    assert_eq!(bench.hold(&mut calibrator, Vector3::z(), 2.0), NOTHING);
}

#[test]
fn there_is_always_room_for_the_sides() {
    let mut bench = cheap(2);
    let mut calibrator = Calibrate::new(Calibrator::new().with_patience(3600.0));
    // More different positions than there is room for, and never the last side.
    let mut ups: Vec<_> = (0..600).map(|i| on_a_sphere(i, 600)).collect();
    ups.retain(|up| up.z > -0.6);
    let poses = waiting(Some(&bench.go_through(&mut calibrator, &ups)));
    assert_eq!(poses.sides, [true, true, true, true, true, false]);
    assert_eq!(poses.taken, 23);
    let last = bench.hold(&mut calibrator, -Vector3::z(), 1.2);
    let found = done(last[0]).calibration;
    assert!(bench.worst_tilt(&found) < 0.6);
}

#[test]
fn it_waits_only_so_long() {
    let mut bench = cheap(3);
    let mut calibrator = Calibrate::new(Calibrator::new().with_patience(10.0));
    bench.start(&mut calibrator);
    // Each new position gives it patience again.
    for side in [Side::XUp, Side::YUp, Side::ZUp] {
        let said = bench.hold(&mut calibrator, side.up(), 8.0);
        assert_eq!(waiting(said.first()).taken as usize, side as usize / 2 + 1);
    }
    let said = bench.hold(&mut calibrator, Vector3::z(), 11.0);
    assert_eq!(said, [Progress::Failed(Failure::TooSlow)]);
    assert_eq!(bench.hold(&mut calibrator, Vector3::x(), 2.0), NOTHING);
}

#[test]
fn starting_again_forgets_what_was_there() {
    let mut bench = cheap(4);
    let mut calibrator = Calibrate::new(Calibrator::new());
    let sides = bench.sides();
    assert_eq!(
        waiting(Some(&bench.go_through(&mut calibrator, &sides[..4]))).taken,
        4
    );
    assert_eq!(waiting(Some(&bench.start(&mut calibrator))).taken, 0);
    done(bench.go_through(&mut calibrator, &sides));
}

#[test]
fn a_device_that_turns_is_refused() {
    // Slowly around the vertical axis, which the accelerometer cannot see, and another way in each
    // position.
    let mut bench = cheap(5);
    let gyro_offset = bench.truth.gyro_offset;
    let mut calibrator = Calibrate::new(Calibrator::new());
    let mut last = bench.start(&mut calibrator);
    let sides = bench.sides();
    for (i, up) in sides.iter().enumerate() {
        let speed = if i % 2 == 0 { 0.04 } else { -0.04 };
        bench.truth.gyro_offset = gyro_offset + Vector3::repeat(speed);
        last = *bench.hold(&mut calibrator, *up, 1.2).last().unwrap();
    }
    assert_eq!(last, Progress::Failed(Failure::Turning));

    // One bad position among six does no harm.
    bench.start(&mut calibrator);
    for (i, up) in sides.iter().enumerate() {
        let speed = if i == 3 { 0.2 } else { 0.0 };
        bench.truth.gyro_offset = gyro_offset + Vector3::repeat(speed);
        last = *bench.hold(&mut calibrator, *up, 1.2).last().unwrap();
    }
    let found = done(last);
    let off = found.calibration.gyro_offset - gyro_offset;
    assert!(off.amax() < 0.002, "{off}");
    assert!(found.sigma.gyro_offset.amax() < 0.002);
}

#[test]
fn a_device_on_a_turntable_is_not_still() {
    let mut bench = cheap(9);
    let mut calibrator = Calibrate::new(Calibrator::new());
    bench.start(&mut calibrator);
    bench.truth.gyro_offset = Vector3::new(0.0, 0.0, 0.5);
    assert_eq!(bench.hold(&mut calibrator, Vector3::z(), 3.0), NOTHING);
}

#[test]
fn bad_measurements_change_little() {
    // If the positions say nothing, what is known about sensors in general remains.
    let mut bench = cheap(10);
    let sides = bench.sides();
    let mut calibrator = Calibrate::new(Calibrator::new().with_noise(100.0));
    let found = done(bench.go_through(&mut calibrator, &sides));
    let numbers = numbers(&found.calibration);
    assert!(numbers[..3].iter().all(|offset| offset.abs() < 0.03));
    assert!((found.sigma.accel_offset - Vector3::repeat(0.1 * GRAVITY)).amax() < 0.01);
    assert!((found.sigma.accel_matrix[(1, 1)] - 0.05).abs() < 0.001);
    assert!((found.sigma.accel_matrix[(0, 1)] - 0.02).abs() < 0.001);
}

#[test]
fn a_push_is_noticed_if_there_are_enough_positions() {
    let caught = |poses: usize| {
        let mut caught = 0;
        for seed in 0..50 {
            let mut bench = cheap(seed);
            let mut ups = bench.sides();
            ups.extend(edges());
            let mut calibrator = Calibrate::new(Calibrator::new().with_poses(poses));
            let mut last = bench.start(&mut calibrator);
            for (i, up) in ups[..poses].iter().enumerate() {
                // As if gravity were 8 % stronger in one of them.
                let real = bench.truth;
                if i == 2 {
                    bench.truth.accel_matrix /= 1.08;
                }
                last = *bench.hold(&mut calibrator, *up, 1.2).last().unwrap();
                bench.truth = real;
            }
            caught += u32::from(last == Progress::Failed(Failure::NotGravity));
        }
        caught
    };
    assert_eq!(caught(18), 50);
    // As documented, six positions can be explained by a sensor that is off in another way.
    assert_eq!(caught(6), 0);
}

#[test]
fn readings_that_make_no_sense_start_the_position_over() {
    let mut bench = cheap(6);
    let mut calibrator = Calibrate::new(Calibrator::new());
    bench.start(&mut calibrator);
    let level = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::z() * GRAVITY,
    };
    for i in 0..500 {
        let mut reading = bench.reads(level);
        if i % 90 == 0 {
            reading.value.gyro.x = f64::NAN;
        }
        if i % 90 == 50 {
            reading.value.accel.z = f64::INFINITY;
        }
        assert!(calibrator.ride(Either::First(reading)).is_none());
    }
    // Free fall is not a position either.
    let falling = Imu {
        accel: Vector3::zeros(),
        ..level
    };
    for _ in 0..200 {
        assert!(
            calibrator
                .ride(Either::First(bench.reads(falling)))
                .is_none()
        );
    }
    // A gap is as good as a movement, because nobody knows what happened.
    for i in 0..200 {
        bench.micros += if i % 90 == 0 { 300_000 } else { 0 };
        let said = calibrator.ride(Either::First(bench.reads(level)));
        assert!(said.is_none());
    }
    assert_eq!(bench.hold(&mut calibrator, Vector3::z(), 1.2).len(), 1);
}

#[test]
fn single_precision_gives_the_same() {
    for seed in 0..20 {
        let mut bench = cheap(seed);
        let mut ups = bench.sides();
        ups.extend(edges());
        let mut double = Calibrate::new(Calibrator::<f64>::new().with_poses(18));
        let mut single = Calibrate::new(Calibrator::<f32>::new().with_poses(18));
        let start = Sample::new(Instant::from_micros(0), Start);
        double.ride(Either::Second(start));
        single.ride(Either::Second(start));
        let mut results = (None, None);
        for up in ups {
            for i in 0..140 {
                let reading = bench.reads(Imu {
                    gyro: Vector3::x() * if i < 20 { 2.0 } else { 0.0 },
                    accel: up.normalize() * GRAVITY,
                });
                let rough = reading.map(|r| Imu {
                    gyro: r.gyro.cast(),
                    accel: r.accel.cast(),
                });
                results.0 = double.ride(Either::First(reading)).or(results.0);
                results.1 = single.ride(Either::First(rough)).or(results.1);
            }
        }
        let double = done(results.0.unwrap().value).calibration;
        let Some(Progress::Done(single)) = results.1.map(|s| s.value) else {
            panic!("{:?}", results.1);
        };
        let single = single.calibration;
        let offset = (single.accel_offset.cast() - double.accel_offset).amax();
        let matrix = (single.accel_matrix.cast() - double.accel_matrix).amax();
        assert!(offset < 1e-3 && matrix < 1e-4, "{offset} {matrix}");
    }
}

#[test]
fn a_whole_pipeline_finds_up_after_a_calibration() {
    let mut bench = cheap(8);
    bench.truth.accel_offset = Vector3::new(0.8, -0.6, 0.3);
    let mut calibrator = Calibrate::new(Calibrator::new());
    let mut compensate = Compensate::new(Calibration::none());
    let mut filter = Leveler::new(Timed::new(AttitudeFilter::new(Noise::default())));

    let up = Vector3::new(0.3, -0.2, 0.93).normalize();
    let still = Imu {
        gyro: Vector3::zeros(),
        accel: up * GRAVITY,
    };
    let tilt_after = |seconds: u32,
                      bench: &mut Bench,
                      compensate: &mut Compensate<f64>,
                      filter: &mut Leveler<f64>| {
        let mut last = None;
        for _ in 0..seconds * 100 {
            let raw = bench.reads(still);
            let better = compensate.ride(Either::First(raw)).unwrap();
            last = filter.ride(Either::First(better));
        }
        let seen = last.unwrap().value;
        (seen.up().angle(&up).to_degrees(), seen)
    };
    let (before, _) = tilt_after(30, &mut bench, &mut compensate, &mut filter);
    assert!(before > 3.0, "{before}");

    let sides = bench.sides();
    let found = done(bench.go_through(&mut calibrator, &sides)).calibration;
    let new = Sample::new(Instant::from_micros(bench.micros), found);
    assert!(compensate.ride(Either::Second(new)).is_none());
    assert!(filter.ride(Either::Second(new)).is_none());
    // The filter had learned the gyroscope's offset, which is gone now. If it had not started over,
    // it would be off by degrees for a while.
    let (after, seen) = tilt_after(2, &mut bench, &mut compensate, &mut filter);
    assert!(after < 1.4, "{after}");
    assert!(seen.rate.norm() < 0.03, "{}", seen.rate);
}

#[test]
fn only_what_a_real_sensor_needs_is_plausible() {
    let good = Calibration::<f64>::none();
    assert!(good.is_plausible());
    let mut bad = [good; 6];
    bad[0].gyro_offset.x = 0.4;
    bad[1].accel_offset.y = -3.5;
    bad[2].accel_matrix[(2, 1)] = 0.3;
    bad[3].accel_matrix[(0, 0)] = 0.7;
    bad[4].gyro_offset.z = f64::NAN;
    bad[5].accel_matrix[(1, 1)] = f64::INFINITY;
    for calibration in bad {
        assert!(!calibration.is_plausible(), "{calibration:?}");
    }
}

mod kept {
    use super::*;

    const fn some() -> Calibration<f32> {
        Calibration {
            gyro_offset: Vector3::new(0.125, -0.25, 0.0),
            accel_offset: Vector3::new(1.0, -2.0, 0.5),
            accel_matrix: Matrix3::new(1.0, 0.125, 0.0, 0.0, 1.125, 0.0, -0.125, 0.0, 0.875),
        }
    }

    /// If this fails, the format changed. Then old calibrations in flash must not be read as if
    /// they were new ones, so count up the version.
    #[test]
    fn the_format_stays_the_same() {
        let bytes = some().to_bytes();
        assert_eq!(bytes[..4], *b"IMU\x01");
        let numbers: [f32; 15] = [
            0.125, -0.25, 0.0, 1.0, -2.0, 0.5, // offsets
            1.0, 0.125, 0.0, // first row
            0.0, 1.125, 0.0, // second row
            -0.125, 0.0, 0.875, // third row
        ];
        let expected: Vec<u8> = numbers.iter().flat_map(|n| n.to_le_bytes()).collect();
        assert_eq!(bytes[4..64], expected);
        // The same checksum as in zip files.
        let mut crc = !0_u32;
        for byte in &bytes[..64] {
            crc ^= u32::from(*byte);
            for _ in 0..8 {
                crc = (crc >> 1) ^ (0xEDB8_8320 * (crc & 1));
            }
        }
        assert_eq!(bytes[64..], (!crc).to_le_bytes());
    }

    #[test]
    fn it_comes_back_or_not_at_all() {
        let bytes = some().to_bytes();
        assert_eq!(Calibration::from_bytes(&bytes), Some(some()));
        // Flash is read in larger pieces.
        let mut page = [0xFF; 256];
        page[..bytes.len()].copy_from_slice(&bytes);
        assert_eq!(Calibration::from_bytes(&page), Some(some()));

        assert_eq!(Calibration::from_bytes(&[0xFF; 256]), None);
        assert_eq!(Calibration::from_bytes(&[0; 256]), None);
        assert_eq!(Calibration::from_bytes(&bytes[..67]), None);
        assert_eq!(Calibration::from_bytes(&[]), None);
        for i in 0..bytes.len() * 8 {
            let mut damaged = bytes;
            damaged[i / 8] ^= 1 << (i % 8);
            assert_eq!(Calibration::from_bytes(&damaged), None, "bit {i}");
        }
        let mut wild = some();
        wild.accel_offset.x = 50.0;
        assert_eq!(Calibration::from_bytes(&wild.to_bytes()), None);
    }
}
