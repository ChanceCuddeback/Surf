//! The attitude filter against simulated boards whose true orientation is known. `attitude.rs` has
//! more of these, with timestamps.

mod common;

use common::Rng;
use motion::{
    attitude::{Attitude, AttitudeFilter, Noise},
    imu::{GRAVITY, Imu},
};
use skeg::{
    Controller, Elapsed,
    nalgebra::{Matrix3, Vector3, Vector6},
};

/// The rotation matrix for a turn by `angle.norm()` around `angle` (Rodrigues' formula). No quaternions
/// here, so that the tests cannot share a mistake with the filter.
fn rotation(angle: Vector3<f64>) -> Matrix3<f64> {
    let size = angle.norm();
    if size < 1e-12 {
        return Matrix3::identity();
    }
    let k = (angle / size).cross_matrix();
    Matrix3::identity() + k * size.sin() + k * k * (1.0 - size.cos())
}

/// The small turn that a rotation matrix describes.
fn small_angle(r: &Matrix3<f64>) -> Vector3<f64> {
    Vector3::new(
        r[(2, 1)] - r[(1, 2)],
        r[(0, 2)] - r[(2, 0)],
        r[(1, 0)] - r[(0, 1)],
    ) / 2.0
}

fn vector(rng: &mut Rng, sigma: f64) -> Vector3<f64> {
    Vector3::new(rng.normal(), rng.normal(), rng.normal()) * sigma
}

/// A board that turns, with sensors that are as noisy as the filter believes.
struct World {
    rng: Rng,
    /// From the board to the room.
    turned: Matrix3<f64>,
    bias: Vector3<f64>,
    noise: Noise<f64>,
    /// What pushes besides gravity. It lasts for 0.1 s and then changes, as the filter believes.
    jolt: Vector3<f64>,
    steps: u32,
}

/// 200 readings per second.
const DT: f64 = 0.005;

impl World {
    fn new(seed: u64, bias: f64) -> Self {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        Self {
            turned: Matrix3::identity(),
            bias: vector(&mut rng, bias),
            rng,
            noise: Noise {
                arm: 0.0,
                ..Noise::default()
            },
            jolt: Vector3::zeros(),
            steps: 0,
        }
    }

    /// The next reading, while the board turns with a constant `rate`.
    fn next(&mut self, rate: Vector3<f64>, pushed: bool) -> Imu<f64> {
        if self.steps > 0 {
            self.turned *= rotation(rate * DT);
        }
        if self.steps.is_multiple_of(20) {
            self.jolt = vector(&mut self.rng, if pushed { self.noise.accel } else { 0.05 });
        }
        self.steps += 1;
        self.bias += vector(&mut self.rng, self.noise.drift * DT.sqrt());
        let up = Vector3::new(0.0, 0.0, GRAVITY);
        Imu {
            gyro: rate + self.bias + vector(&mut self.rng, self.noise.gyro / DT.sqrt()),
            accel: self.turned.transpose() * up + self.jolt,
        }
    }

    /// The filter's error: angles around the board's axes, and the bias.
    fn error(&self, seen: &Attitude<f64>) -> Vector6<f64> {
        let seen_turned = seen.orientation.to_rotation_matrix().into_inner();
        let angle = small_angle(&(seen_turned.transpose() * self.turned));
        let bias = self.bias - seen.bias;
        Vector6::new(angle.x, angle.y, angle.z, bias.x, bias.y, bias.z)
    }
}

#[test]
fn the_first_reading_says_where_up_is() {
    for up in [
        Vector3::z(),
        -Vector3::z(),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.3, -0.8, 0.2),
    ] {
        let reading = Imu {
            gyro: Vector3::zeros(),
            accel: up.normalize() * GRAVITY,
        };
        let mut filter = AttitudeFilter::new(Noise::default());
        let seen = filter.step(&reading, Elapsed::seconds(0.0)).unwrap();
        assert!((seen.up() - up.normalize()).norm() < 1e-12);
    }
}

/// The squared error, compared to what the filter claims, is 6 on average for 6 numbers.
#[test]
fn the_claimed_uncertainty_is_the_real_one() {
    let (mut sum, mut count) = (0.0, 0.0);
    for seed in 1..=150 {
        let mut world = World::new(seed, 0.03);
        let mut filter = AttitudeFilter::new(world.noise).with_bias(Vector3::zeros(), 0.03);
        for i in 0..2000 {
            let rate = if i < 400 {
                Vector3::zeros()
            } else {
                Vector3::new(0.4, -0.3, 0.2)
            };
            let reading = world.next(rate, i >= 400);
            let seen = filter.step(&reading, Elapsed::seconds(DT)).unwrap();
            if i % 400 == 399 {
                // The first reading defines the yaw, so nobody knows it better than that.
                let error = world.error(&seen);
                let solver = seen.covariance.cholesky();
                if let Some(solver) = solver {
                    sum += error.dot(&solver.solve(&error));
                    count += 6.0;
                }
            }
        }
    }
    let ratio = sum / count;
    assert!(count > 3_000.0);
    assert!((0.5..1.5).contains(&ratio), "{ratio}");
}

#[test]
fn it_learns_the_offset_while_it_lies_still() {
    let mut world = World::new(3, 0.0);
    world.bias = Vector3::new(0.03, -0.05, 0.02);
    let mut filter = AttitudeFilter::new(Noise::default());
    let mut seen = None;
    for _ in 0..4000 {
        let reading = world.next(Vector3::zeros(), false);
        seen = filter.step(&reading, Elapsed::seconds(DT));
    }
    let seen = seen.unwrap();
    let off = world.bias - seen.bias;
    assert!(off.xy().norm() < 0.003, "{off}");
    // Nothing shows the offset around the vertical axis, and it says so.
    assert!(seen.covariance[(5, 5)].sqrt() > 0.05);
}

#[test]
fn what_nobody_can_see_gets_less_certain_as_the_noise_figures_say() {
    // Around the vertical axis, only the gyroscope says something. Its offset wanders, so after `t`
    // seconds, the variance of the offset has grown by `drift² t`, and that of the yaw by
    // `gyro² t + offset² t² + drift² t³ / 3`.
    let (gyro, drift, offset) = (0.002, 0.003, 0.001);
    let noise = Noise {
        gyro,
        drift,
        ..Noise::default()
    };
    let mut filter = AttitudeFilter::new(noise).with_bias(Vector3::zeros(), offset);
    let flat = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::z() * GRAVITY,
    };
    let mut seen = filter.step(&flat, Elapsed::seconds(0.0)).unwrap();
    for _ in 0..1000 {
        seen = filter.step(&flat, Elapsed::seconds(DT)).unwrap();
    }
    let t: f64 = 5.0;
    let bias = offset * offset + drift * drift * t;
    let yaw = gyro * gyro * t + offset * offset * t * t + drift * drift * t.powi(3) / 3.0;
    assert!((seen.covariance[(5, 5)] / bias - 1.0).abs() < 1e-9);
    assert!((seen.yaw_sigma().powi(2) / yaw - 1.0).abs() < 1e-3);
}

#[test]
fn single_precision_and_a_long_rest_give_the_same() {
    // Half a second of small steps, which do not add up exactly in `f32`, decides when it is still.
    let mut world = World::new(5, 0.02);
    let mut fine = AttitudeFilter::new(Noise::default());
    let mut rough = AttitudeFilter::<f32>::new(Noise::default());
    for i in 0..20_000 {
        let rate = Vector3::x() * if (i / 1000) % 2 == 1 { 0.5 } else { 0.0 };
        let reading = world.next(rate, false);
        let exact = fine.step(&reading, Elapsed::seconds(DT)).unwrap();
        let single = Imu {
            gyro: reading.gyro.cast::<f32>(),
            accel: reading.accel.cast(),
        };
        let seen = rough.step(&single, Elapsed::seconds(DT as f32)).unwrap();
        assert!((seen.up().cast::<f64>() - exact.up()).norm() < 1e-3, "{i}");
        let rest = |readings: u32, micros: u64| (readings, micros);
        let (a, b) = (fine.state().unwrap().rest, rough.state().unwrap().rest);
        assert_eq!(rest(a.readings, a.micros), rest(b.readings, b.micros));
    }
}

#[test]
fn after_a_gap_it_finds_up_again_and_admits_that_the_yaw_is_lost() {
    let mut world = World::new(7, 0.0);
    let mut filter = AttitudeFilter::new(Noise::default());
    for _ in 0..100 {
        filter.step(&world.next(Vector3::zeros(), false), Elapsed::seconds(DT));
    }
    let turned = Imu {
        gyro: Vector3::zeros(),
        accel: Vector3::new(0.0, GRAVITY, 0.0),
    };
    for unknown in [false, true] {
        let mut filter = filter;
        let seen = if unknown {
            filter.step_after_gap(&turned)
        } else {
            filter.step(&turned, Elapsed::seconds(0.3))
        }
        .unwrap();
        assert!((seen.up() - Vector3::y()).norm() < 1e-9);
        assert!(seen.yaw_sigma().to_degrees() > 100.0);
    }
}

#[test]
fn nonsense_changes_nothing() {
    let mut world = World::new(9, 0.0);
    let mut filter = AttitudeFilter::new(Noise::default());
    let good = world.next(Vector3::zeros(), false);
    let nan = Imu {
        gyro: Vector3::x() * f64::NAN,
        ..good
    };
    let falling = Imu {
        accel: Vector3::zeros(),
        ..good
    };
    // Up cannot be found from these.
    assert!(filter.step(&nan, Elapsed::seconds(0.0)).is_none());
    assert!(filter.step(&falling, Elapsed::seconds(0.0)).is_none());
    assert!(filter.state().is_none());

    filter.step(&good, Elapsed::seconds(0.0)).unwrap();
    let before = format!("{:?}", filter.state());
    assert!(filter.step(&nan, Elapsed::seconds(DT)).is_none());
    assert!(filter.step_after_gap(&nan).is_none());
    assert!(filter.step(&good, Elapsed::seconds(-DT)).is_none());
    assert!(filter.step(&good, Elapsed::seconds(f64::NAN)).is_none());
    assert_eq!(format!("{:?}", filter.state()), before);
    // Without gravity, the gyroscope is enough for a while.
    let seen = filter.step(&falling, Elapsed::seconds(DT)).unwrap();
    assert!(!seen.verdict.accepted);
}

#[test]
fn it_goes_on_from_a_saved_state_and_can_forget() {
    let mut world = World::new(11, 0.02);
    let mut one = AttitudeFilter::new(Noise::default());
    let rate = Vector3::new(0.2, 0.1, 0.0);
    for _ in 0..500 {
        one.step(&world.next(rate, true), Elapsed::seconds(DT));
    }
    let mut other = AttitudeFilter::new(Noise::default());
    other.restore(one.state());
    for _ in 0..500 {
        let reading = world.next(rate, true);
        let time = Elapsed::seconds(DT);
        assert_eq!(one.step(&reading, time), other.step(&reading, time));
    }
    other.reset();
    assert!(other.state().is_none());
}
