//! The calibration against simulated sensors whose errors are known. `calibration.rs` has
//! more of these, with timestamps.

mod common;

use common::Rng;
use motion::imu::{Calibration, Calibrator, Failure, GRAVITY, Imu, Progress, Side};
use skeg::{
    Controller, Elapsed,
    nalgebra::{Matrix3, Vector3},
};

/// 100 readings per second.
const DT: f64 = 0.01;

fn vector(rng: &mut Rng, sigma: f64) -> Vector3<f64> {
    Vector3::new(rng.normal(), rng.normal(), rng.normal()) * sigma
}

/// What makes the simulated sensor perfect.
const fn truth() -> Calibration<f64> {
    Calibration {
        gyro_offset: Vector3::new(0.03, -0.05, 0.02),
        accel_offset: Vector3::new(0.6, -0.4, 0.3),
        accel_matrix: Matrix3::new(
            1.02, 0.005, 0.0, //
            0.005, 0.98, -0.004, //
            0.0, -0.004, 1.01,
        ),
    }
}

/// Puts the sensor into positions, for 1.2 s each. Returns the last thing that the calibrator said.
fn go_through(
    calibrator: &mut Calibrator<f64>,
    ups: &[Vector3<f64>],
    rng: &mut Rng,
    turning: impl Fn(usize) -> Vector3<f64>,
) -> Progress<f64> {
    let truth = truth();
    let back = truth.accel_matrix.try_inverse().unwrap();
    let mut last = calibrator.start();
    for (position, up) in ups.iter().enumerate() {
        for i in 0..130 {
            // It moves at first.
            let jerk = Vector3::x() * if i < 10 { 2.0 } else { 0.0 };
            let raw = Imu {
                gyro: jerk + turning(position) + truth.gyro_offset + vector(rng, 0.003),
                accel: back * up.normalize() * GRAVITY + truth.accel_offset + vector(rng, 0.02),
            };
            if let Some(new) = calibrator.guide(&raw, Elapsed::seconds(DT)) {
                last = new;
            }
        }
    }
    last
}

fn sides() -> Vec<Vector3<f64>> {
    Side::ALL.map(Side::up).to_vec()
}

/// The six sides, and the twelve edges between them.
fn many() -> Vec<Vector3<f64>> {
    let sides = sides();
    let edges = (0..6).flat_map(|i| (i + 1..6).map(move |j| (i, j)));
    let edges = edges
        .map(|(i, j)| sides[i] + sides[j])
        .filter(|up| up.norm() > 0.1);
    sides.iter().copied().chain(edges).collect()
}

#[test]
fn it_finds_the_errors_that_it_was_given() {
    let mut rng = Rng(1);
    let mut calibrator = Calibrator::new().with_poses(18);
    let progress = go_through(&mut calibrator, &many(), &mut rng, |_| Vector3::zeros());
    let Progress::Done(result) = progress else {
        panic!("{progress:?}")
    };
    let (found, sigma, truth) = (result.calibration, result.sigma, truth());
    let within = |found: &[f64], truth: &[f64], sigma: &[f64]| {
        let all = found.iter().zip(truth).zip(sigma);
        all.map(|((f, t), s)| (f - t).abs() / s).fold(0.0, f64::max)
    };
    // Of 15 numbers, the worst one is rarely more than 4 sigma off.
    let gyro = within(
        found.gyro_offset.as_slice(),
        truth.gyro_offset.as_slice(),
        sigma.gyro_offset.as_slice(),
    );
    let offset = within(
        found.accel_offset.as_slice(),
        truth.accel_offset.as_slice(),
        sigma.accel_offset.as_slice(),
    );
    let matrix = within(
        found.accel_matrix.as_slice(),
        truth.accel_matrix.as_slice(),
        sigma.accel_matrix.as_slice(),
    );
    assert!(
        gyro.max(offset).max(matrix) < 4.0,
        "{gyro} {offset} {matrix}"
    );
    // And the claim is a useful one.
    assert!(sigma.accel_offset.amax() < 0.05);
    assert!(!calibrator.is_running());
}

#[test]
fn it_says_what_is_missing() {
    let mut calibrator = Calibrator::new();
    let ups = &sides()[..4];
    let progress = go_through(&mut calibrator, ups, &mut Rng(2), |_| Vector3::zeros());
    let Progress::Waiting(poses) = progress else {
        panic!("{progress:?}")
    };
    assert_eq!((poses.taken, poses.wanted), (4, 6));
    assert!(poses.has(Side::YDown) && !poses.has(Side::ZUp) && !poses.has(Side::ZDown));
}

#[test]
fn a_device_that_turns_differently_each_time_is_refused() {
    let mut calibrator = Calibrator::new();
    let turning = |i: usize| Vector3::z() * 0.04 * (i as f64 - 2.5);
    let progress = go_through(&mut calibrator, &sides(), &mut Rng(3), turning);
    assert_eq!(progress, Progress::Failed(Failure::Turning));
}

#[test]
fn it_waits_as_long_as_it_was_told() {
    let still = Imu::from_dps_and_g([0.0_f32; 3], [0.0, 0.0, 1.0]);
    let mut calibrator = Calibrator::new().with_hold(0.5).with_patience(2.0);
    calibrator.start();
    // In `f32`, 50 steps of 10 ms add up to a bit less than 0.5. That must not take one more.
    let mut steps = 0;
    while calibrator.guide(&still, Elapsed::seconds(0.01)).is_none() {
        steps += 1;
    }
    assert_eq!(steps, 50);
    // The same side again is nothing new, so its patience ends after another 2 s.
    let mut steps = 1;
    let end = loop {
        if let Some(end) = calibrator.guide(&still, Elapsed::seconds(0.01)) {
            break end;
        }
        steps += 1;
    };
    assert_eq!((steps, end), (201, Progress::Failed(Failure::TooSlow)));
    // After that, it ignores everything.
    assert_eq!(calibrator.guide(&still, Elapsed::seconds(0.01)), None);
}

#[test]
fn it_goes_on_from_a_saved_state() {
    let mut one = Calibrator::new();
    let sides = sides();
    let (first, second) = sides.split_at(3);
    let mut rng = Rng(4);
    go_through(&mut one, first, &mut rng, |_| Vector3::zeros());
    let mut other = Calibrator::new();
    other.restore(one.state());
    assert_eq!(one.state(), other.state());
    let raw = |up: Vector3<f64>| Imu {
        gyro: Vector3::zeros(),
        accel: up * GRAVITY,
    };
    let mut done = false;
    for up in second {
        for _ in 0..130 {
            let time = Elapsed::seconds(DT);
            let said = one.guide(&raw(*up), time);
            assert_eq!(said, other.guide(&raw(*up), time));
            done |= matches!(said, Some(Progress::Done(_) | Progress::Failed(_)));
        }
    }
    assert!(done);
}

#[test]
fn applying_a_calibration_undoes_the_errors() {
    let truth = truth();
    let real = Imu {
        gyro: Vector3::new(1.0, 2.0, 3.0),
        accel: Vector3::new(1.0, -5.0, 8.0),
    };
    let raw = Imu {
        gyro: real.gyro + truth.gyro_offset,
        accel: truth.accel_matrix.try_inverse().unwrap() * real.accel + truth.accel_offset,
    };
    let corrected = truth.apply(&raw);
    assert!((corrected.gyro - real.gyro).norm() < 1e-12);
    assert!((corrected.accel - real.accel).norm() < 1e-12);
    assert!(truth.is_plausible());
    let nan = Calibration {
        gyro_offset: Vector3::x() * f64::NAN,
        ..truth
    };
    assert!(!nan.is_plausible());
}

mod bytes {
    use super::*;

    /// Devices keep these in flash, so the format must not change without a new version.
    #[test]
    fn the_format_stays_the_same() {
        let bytes = Calibration::<f32> {
            gyro_offset: Vector3::new(0.25, 0.0, 0.0),
            ..Calibration::none()
        }
        .to_bytes();
        let mut expected = b"IMU\x01".to_vec();
        for number in [0.25, 0.0, 0.0, 0.0, 0.0, 0.0] {
            expected.extend(f32::to_le_bytes(number));
        }
        for number in [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0] {
            expected.extend(f32::to_le_bytes(number));
        }
        assert_eq!(bytes[..64], expected);
        // CRC-32 as in zip files, bit by bit.
        let sum = !expected.iter().fold(!0_u32, |sum, byte| {
            (0..8).fold(sum ^ u32::from(*byte), |sum, _| {
                (sum >> 1) ^ if sum & 1 == 1 { 0xEDB8_8320 } else { 0 }
            })
        });
        assert_eq!(bytes[64..], sum.to_le_bytes());
    }

    #[test]
    fn it_comes_back_or_not_at_all() {
        let some = Calibration {
            gyro_offset: truth().gyro_offset.cast::<f32>(),
            accel_offset: truth().accel_offset.cast(),
            accel_matrix: truth().accel_matrix.cast(),
        };
        let bytes = some.to_bytes();
        assert_eq!(Calibration::from_bytes(&bytes), Some(some));
        assert_eq!(Calibration::from_bytes(&bytes[..67]), None);
        assert_eq!(Calibration::from_bytes(&[0xFF; 68]), None);
        for i in 0..bytes.len() {
            let mut damaged = bytes;
            damaged[i] ^= 4;
            assert_eq!(Calibration::from_bytes(&damaged), None, "byte {i}");
        }
    }
}
