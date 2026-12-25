//! All riders together, with a simulated sensor whose errors are known. Trimline tests the math.

use std::f64::consts::TAU;

use embassy_time::Instant;
use motion::{
    Calibrate, Compensate, Leveler, Start,
    attitude::{AttitudeFilter, Noise},
    imu::{Calibrated, Calibration, Calibrator, GRAVITY, Imu, Progress, Side},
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
}

fn done(progress: Progress<f64>) -> Calibrated<f64> {
    match progress {
        Progress::Done(calibrated) => calibrated,
        other => panic!("{other:?}"),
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
fn one_wrong_timestamp_does_not_stop_it() {
    // From the future, and from long ago.
    for (wrong, most) in [(3_600_000_000, 7), (1_000, 1)] {
        let filter = AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), 0.001);
        let mut filter = Timed::new(filter);
        let mut lost = 0;
        let mut last = None;
        for i in 0..4_000_u64 {
            let micros = if i == 1_000 { wrong } else { i * 5_000 };
            let flat = Imu {
                gyro: Vector3::zeros(),
                accel: Vector3::z() * GRAVITY,
            };
            let seen = filter.ride(Sample::new(Instant::from_micros(micros), flat));
            lost += u32::from(seen.is_none());
            last = seen.or(last);
        }
        assert_eq!(lost, most, "{wrong}");
        // Nobody knows what happened in an hour. An old one means nothing.
        let yaw = last.unwrap().value.yaw_sigma();
        assert_eq!(yaw > 1.7, wrong > 1_000_000, "{wrong}: {yaw}");
    }
}
