//! The filter, checked against closed-form solutions and against simulated worlds.
#![cfg(feature = "nalgebra")]

use std::f64::consts::{PI, TAU};

use embassy_time::{Duration, Instant};
use surf::{
    Either, Ride, Sample,
    kalman::{
        Correction, Estimate, Fused, Kalman, LinearMotion, LinearSensor, Motion, Offset,
        Prediction, ScalarSensor, SensorModel, Step,
    },
    nalgebra::{Matrix1, Matrix2, RowVector1, RowVector2, SMatrix, Vector1, Vector2},
    ops::{Crossing, Threshold},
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
}

const fn ms(t: u64) -> Duration {
    Duration::from_millis(t)
}

const fn us(t: u64) -> Instant {
    Instant::from_micros(t)
}

fn close<const R: usize, const C: usize>(a: SMatrix<f64, R, C>, b: SMatrix<f64, R, C>) {
    let scale = a.amax().max(b.amax()).max(1e-300);
    assert!((a - b).amax() / scale < 1e-12, "{a} is not {b}");
}

/// Draws a random vector with the given covariance.
fn draw(rng: &mut Rng, covariance: Matrix2<f64>) -> Vector2<f64> {
    covariance.cholesky().unwrap().l() * Vector2::new(rng.normal(), rng.normal())
}

#[test]
fn time_steps_match_closed_form_solutions() {
    for dt in [1e-6, 0.01, 1.0, 37.0] {
        // Constant velocity.
        let step = LinearMotion::constant_velocity(3.0).step(&Vector2::new(1.0, 2.0), dt);
        close(step.state, Vector2::new(1.0 + 2.0 * dt, 2.0));
        close(step.transition, Matrix2::new(1.0, dt, 0.0, 1.0));
        let (d2, d3) = (dt * dt / 2.0, dt * dt * dt / 3.0);
        close(step.noise, Matrix2::new(d3, d2, d2, dt) * 3.0);

        // A body that cools towards 20 degrees with a time constant of 5 s.
        let cooling = LinearMotion::new(Matrix1::new(-1.0 / 5.0), Matrix1::new(0.7))
            .with_drive(Vector1::new(20.0 / 5.0));
        let step = cooling.step(&Vector1::new(80.0), dt);
        let decay = (-dt / 5.0_f64).exp();
        close(step.state, Vector1::new(20.0 + 60.0 * decay));
        close(step.transition, Matrix1::new(decay));
        close(
            step.noise,
            Matrix1::new(0.7 * 5.0 / 2.0 * -(-2.0 * dt / 5.0_f64).exp_m1()),
        );

        // An undamped spring goes round and round, which stresses long steps.
        let w = 6.0_f64;
        let spring = LinearMotion::new(Matrix2::new(0.0, w, -w, 0.0), Matrix2::identity());
        let step = spring.step(&Vector2::new(1.0, 0.0), dt);
        let (sin, cos) = (w * dt).sin_cos();
        assert!((step.transition - Matrix2::new(cos, sin, -sin, cos)).amax() < 1e-10);
        assert!((step.noise / dt - Matrix2::identity()).amax() < 1e-10);
    }
    // Free fall under gravity.
    let fall = LinearMotion::constant_velocity(0.0).with_drive(Vector2::new(0.0, -9.81));
    close(
        fall.step(&Vector2::zeros(), 2.0).state,
        Vector2::new(-19.62, -19.62),
    );
}

#[test]
fn splitting_a_step_changes_nothing() {
    let mut rng = Rng::new(1);
    for _ in 0..200 {
        let mut random = || Matrix2::from_fn(|_, _| 4.0 * rng.uniform() - 2.0);
        let (rates, root) = (random() - Matrix2::identity(), random());
        let motion =
            LinearMotion::new(rates, root * root.transpose()).with_drive(Vector2::new(1.0, -2.0));
        let (a, b) = (3.0 * rng.uniform(), 0.1 * rng.uniform());
        let x = Vector2::new(0.3, 0.7);

        let whole = motion.step(&x, a + b);
        let first = motion.step(&x, a);
        let second = motion.step(&first.state, b);
        close(whole.state, second.state);
        close(whole.transition, second.transition * first.transition);
        let noise = second.transition * first.noise * second.transition.transpose() + second.noise;
        close(whole.noise, noise);
    }
}

#[test]
fn for_a_constant_it_is_the_average() {
    // With no drift and no prior knowledge, theory says: mean, and sigma / sqrt(n).
    let start = Estimate::new(Vector1::new(0.0), Matrix1::new(1e12));
    let sensor = ScalarSensor::new(RowVector1::new(1.0), 0.5);
    let mut filter = Kalman::new(LinearMotion::random_walk(0.0), sensor, start);
    let mut rng = Rng::new(2);
    let mut sum = 0.0;
    for n in 1..=100 {
        let value = 7.0 + 0.5 * rng.normal();
        sum += value;
        let out = filter
            .ride(Sample::new(us(n * 1_000), value))
            .unwrap()
            .value;
        assert!((out.estimate.mean[0] - sum / n as f64).abs() < 1e-9);
        assert!((out.estimate.sigma(0) - 0.5 / (n as f64).sqrt()).abs() < 1e-9);
    }
}

/// A cart with random acceleration, and two sensors with different rates and jitter.
struct Cart {
    motion: LinearMotion<f64, 2>,
    truth: Vector2<f64>,
    now: u64,
    rng: Rng,
}

const START: f64 = 4.0;
const POSITION: f64 = 0.3;
const SPEED: f64 = 0.1;

type CartFilter =
    Kalman<f64, 2, LinearMotion<f64, 2>, (ScalarSensor<f64, 2>, ScalarSensor<f64, 2>)>;

impl Cart {
    fn new(seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        Self {
            motion: LinearMotion::constant_velocity(2.0),
            truth: draw(&mut rng, Matrix2::identity() * START),
            now: 1_000,
            rng,
        }
    }

    fn filter(&self) -> CartFilter {
        let sensors = (
            ScalarSensor::new(RowVector2::new(1.0, 0.0), POSITION),
            ScalarSensor::new(RowVector2::new(0.0, 1.0), SPEED),
        );
        let start = Estimate::new(Vector2::zeros(), Matrix2::identity() * START);
        Kalman::new(self.motion, sensors, start)
    }

    fn pass(&mut self, micros: u64) {
        let step = self.motion.step(&self.truth, micros as f64 / 1e6);
        self.truth = step.state + draw(&mut self.rng, step.noise);
        self.now += micros;
    }

    /// Waits up to 80 ms and reads either sensor.
    fn reading(&mut self) -> Sample<Either<f64, f64>> {
        let pause = (self.rng.uniform() * 80_000.0) as u64 + 1;
        self.pass(pause);
        let noise = self.rng.normal();
        let value = if self.rng.uniform() < 0.3 {
            Either::First(self.truth[0] + POSITION * noise)
        } else {
            Either::Second(self.truth[1] + SPEED * noise)
        };
        Sample::new(us(self.now), value)
    }
}

/// Squared error relative to the claimed covariance. Averages 2 for two honest numbers.
fn error(estimate: &Estimate<f64, 2>, truth: Vector2<f64>) -> f64 {
    let off = truth - estimate.mean;
    off.dot(&(estimate.covariance.try_inverse().unwrap() * off))
}

#[test]
fn the_claimed_uncertainty_is_the_real_one() {
    // Many independent worlds, so that the averages have a known spread.
    let runs = 4_000;
    let (mut errors, mut surprises, mut inside) = (0.0, 0.0, 0);
    for seed in 1..=runs {
        let mut cart = Cart::new(seed);
        let mut filter = cart.filter();
        let mut out = None;
        for _ in 0..40 {
            out = filter.ride(cart.reading());
        }
        let out = out.unwrap().value;
        errors += error(&out.estimate, cart.truth);
        surprises += out.verdict.surprise;
        let off = (out.estimate.mean[0] - cart.truth[0]).abs();
        inside += u32::from(off < 1.96 * out.estimate.sigma(0));
    }
    let n = runs as f64;
    // Chi-squared averages: 2 +- 2/sqrt(n) and 1 +- sqrt(2/n). Allow four of those.
    assert!(
        (errors / n - 2.0).abs() < 4.0 * 2.0 / n.sqrt(),
        "{}",
        errors / n
    );
    assert!(
        (surprises / n - 1.0).abs() < 4.0 * (2.0 / n).sqrt(),
        "{}",
        surprises / n
    );
    let inside = f64::from(inside) / n;
    assert!(
        (inside - 0.95).abs() < 4.0 * (0.95 * 0.05 / n).sqrt(),
        "{inside}"
    );
}

#[test]
fn both_sensors_together_beat_either_alone() {
    let mut cart = Cart::new(77);
    let mut filters = [cart.filter(), cart.filter(), cart.filter()];
    let mut squares = [0.0; 3];
    for i in 0..20_000 {
        let reading = cart.reading();
        for (which, filter) in filters.iter_mut().enumerate() {
            match (which, &reading.value) {
                (1, Either::Second(_)) | (2, Either::First(_)) => {}
                _ => drop(filter.ride(reading)),
            }
            if i > 100 {
                let now = filter.predict(reading.at).unwrap();
                squares[which] += (now.mean - cart.truth).norm_squared();
            }
        }
    }
    assert!(squares[0] < 0.7 * squares[1], "{squares:?}");
    assert!(squares[0] < 0.7 * squares[2], "{squares:?}");
}

#[test]
fn interpolated_readings_make_it_overconfident() {
    // The reason the docs say to feed raw readings. One slow sensor, read every 100 ms,
    // is interpolated to 10 ms rows, and the rows are treated as readings.
    let mean_error = |interpolate: bool| {
        let mut total = 0.0;
        for seed in 1..=500 {
            let mut cart = Cart::new(seed);
            let mut filter = cart.filter();
            let mut last = cart.truth[0] + POSITION * cart.rng.normal();
            let mut out = None;
            for _ in 0..40 {
                let start = cart.now;
                cart.pass(100_000);
                let new = cart.truth[0] + POSITION * cart.rng.normal();
                for i in 1..=10 {
                    if interpolate || i == 10 {
                        let value = last + (new - last) * i as f64 / 10.0;
                        out =
                            filter.ride(Sample::new(us(start + i * 10_000), Either::First(value)));
                    }
                }
                last = new;
            }
            total += error(&out.unwrap().value.estimate, cart.truth);
        }
        total / 500.0
    };
    assert!((mean_error(false) - 2.0).abs() < 0.4);
    assert!(mean_error(true) > 5.0, "{}", mean_error(true));
}

#[test]
fn a_gate_rejects_glitches_but_not_good_readings() {
    let mut cart = Cart::new(5);
    let mut filter = cart.filter().with_gate(4.0);
    let mut rejected = 0;
    for i in 0..5_000 {
        let mut reading = cart.reading();
        let glitch = i > 100 && i % 50 == 0;
        if glitch {
            let nonsense = [1e3, -1e6, f64::NAN, f64::INFINITY][i / 50 % 4];
            reading.value = Either::First(nonsense);
        }
        let out = filter.ride(reading).unwrap().value;
        if glitch {
            assert!(!out.verdict.accepted && out.verdict.surprise > 100.0);
        } else {
            rejected += u32::from(!out.verdict.accepted);
        }
        assert!(error(&out.estimate, cart.truth) < 40.0);
    }
    assert!(rejected <= 3, "{rejected}");
}

#[test]
fn the_gate_rejects_as_often_as_documented() {
    fn rate<const M: usize>(sigmas: f64) -> f64 {
        let start = Estimate::new(Vector1::new(0.0), Matrix1::new(1e-12));
        let sensor = LinearSensor::new(
            SMatrix::<f64, M, 1>::from_element(1.0),
            SMatrix::<f64, M, M>::identity(),
        );
        let mut filter = Kalman::new(LinearMotion::random_walk(0.0), sensor, start);
        filter = filter.with_gate(sigmas);
        let mut rng = Rng::new(M as u64);
        let mut rejected = 0;
        for _ in 0..200_000 {
            let value = SMatrix::from_fn(|_, _| rng.normal());
            let out = filter.ride(Sample::new(us(0), value)).unwrap().value;
            assert_eq!(out.verdict.values, M);
            rejected += u32::from(!out.verdict.accepted);
        }
        f64::from(rejected) / 2e5
    }
    let expected = 1.0 / 740.0;
    for rate in [
        rate::<1>(3.0),
        rate::<2>(3.0),
        rate::<3>(3.0),
        rate::<6>(3.0),
    ] {
        assert!((rate / expected - 1.0).abs() < 0.3, "1 in {}", 1.0 / rate);
    }
}

#[test]
fn it_recovers_after_being_wrong() {
    // Very sure of the wrong answer, and gated. It opens up when the variance reaches
    // about (5 / 3)² = 2.8, which takes 280 s at 0.01 per second.
    let start = Estimate::new(Vector1::new(0.0), Matrix1::new(1e-6));
    let sensor = ScalarSensor::new(RowVector1::new(1.0), 0.1);
    let mut filter = Kalman::new(LinearMotion::random_walk(0.01), sensor, start).with_gate(3.0);
    let outs: Vec<_> = (0..4_000)
        .map(|i| {
            filter
                .ride(Sample::new(us(i * 100_000), 5.0))
                .unwrap()
                .value
        })
        .collect();
    let opened = outs.iter().position(|o| o.verdict.accepted).unwrap() / 10;
    assert!((220..=280).contains(&opened), "after {opened} s");
    assert!(outs[opened * 10 + 10..].iter().all(|o| o.verdict.accepted));
    assert!((outs.last().unwrap().estimate.mean[0] - 5.0_f64).abs() < 1e-3);
}

#[test]
fn late_readings_are_dropped_and_simultaneous_ones_are_not() {
    let mut cart = Cart::new(9);
    let mut filter = cart.filter();
    let at = |t, v| Sample::new(us(t), v);
    assert_eq!(filter.predict(us(1_000)), None);
    assert!(filter.ride(at(1_000, Either::First(1.0))).is_some());
    let before = filter.predict(us(1_000)).unwrap();
    assert!(filter.ride(at(999, Either::First(50.0))).is_none());
    assert_eq!(filter.predict(us(1_000)), Some(before));
    let after = filter.ride(at(1_000, Either::Second(1.0))).unwrap().value;
    assert!(after.estimate.sigma(1) < before.sigma(1));
    cart.pass(1);
}

#[test]
fn one_wrong_timestamp_does_not_stop_it() {
    let mut cart = Cart::new(3);
    let mut filter = cart.filter();
    let mut lost = 0;
    let mut last = None;
    for i in 0..2_000 {
        let mut reading = cart.reading();
        if i == 1_000 {
            reading.at += Duration::from_secs(3_600);
        }
        match filter.ride(reading) {
            Some(out) => last = Some(out.value.estimate),
            None => lost += 1,
        }
    }
    // The wrong one was used, and a few after it were taken for late ones.
    assert_eq!(lost, 7);
    // It knew nothing after an hour without readings, so it has to be right again and to know it.
    let last = last.unwrap();
    assert!(error(&last, cart.truth) < 20.0);
    assert!(last.sigma(0) < 0.5, "{}", last.sigma(0));
}

#[test]
fn many_late_readings_are_not_a_wrong_clock() {
    let mut filter = Cart::new(5).filter();
    let at = |t, v| Sample::new(us(t), Either::First(v));
    for i in 1..200_u64 {
        assert!(filter.ride(at(i * 1_000, 1.0)).is_some());
        // One of two arrives too late, again and again.
        assert!(filter.ride(at(i * 1_000 - 500, 50.0)).is_none(), "{i}");
    }
}

#[test]
fn single_precision_stays_valid_over_many_steps() {
    // Precise sensors and a vague start are what breaks simpler covariance updates.
    let sensors = (
        ScalarSensor::new(RowVector2::new(1.0_f32, 0.0), 1e-4),
        ScalarSensor::new(RowVector2::new(1.0_f32, 1e-3), 1e-4),
    );
    let start = Estimate::new(Vector2::zeros(), Matrix2::identity() * 1e6);
    let mut filter = Kalman::new(LinearMotion::constant_velocity(1e-3), sensors, start);
    let mut rng = Rng::new(3);
    let mut t = 0;
    for i in 0..200_000 {
        t += (rng.uniform() * 2_000.0) as u64;
        let value = 1e-4 * rng.normal() as f32;
        let value = if i % 2 == 0 {
            Either::First(value)
        } else {
            Either::Second(value)
        };
        let Fused { estimate, verdict } = filter.ride(Sample::new(us(t), value)).unwrap().value;
        assert!(verdict.accepted, "step {i}");
        assert!(
            estimate.covariance.cholesky().is_some(),
            "step {i}: {}",
            estimate.covariance
        );
    }
    let last = filter.predict(us(t)).unwrap();
    assert!(last.mean.amax() < 0.01, "{}", last.mean);
}

#[test]
fn single_precision_copes_with_timing_errors() {
    let sensors = (
        ScalarSensor::new(RowVector2::new(1.0_f32, 0.0), 1e-3),
        ScalarSensor::new(RowVector2::new(0.0_f32, 1.0), 1e-3),
    );
    let start = Estimate::new(Vector2::zeros(), Matrix2::identity() * 1e4);
    let mut filter = Kalman::new(LinearMotion::constant_velocity(1e-3), sensors, start);
    let mut rng = Rng::new(4);
    for i in 0..200_000_u64 {
        let t = i as f64 * 1e-3;
        let noise = 1e-3 * rng.normal();
        // Swings back and forth, with timestamps 5 ms late.
        let value = if i % 2 == 0 {
            Either::First((0.01 * (0.1 * (t - 0.005)).sin() + noise) as f32)
        } else {
            Either::Second((0.001 * (0.1 * (t - 0.005)).cos() + noise) as f32)
        };
        let reading = Sample::new(us(i * 1_000), value).give_or_take(ms(5));
        let out = filter.ride(reading).unwrap().value;
        assert!(out.verdict.accepted, "step {i}");
        assert!(out.estimate.covariance.cholesky().is_some(), "step {i}");
    }
}

/// Range and bearing from the origin to a point: nonlinear, and the bearing wraps.
struct Radar;

impl SensorModel<f64, 2> for Radar {
    type Value = Vector2<f64>;
    type Shared = Offset<f64, 2>;

    fn update(
        &self,
        value: &Vector2<f64>,
        prediction: Prediction<'_, f64, 2>,
        shared: &mut Offset<f64, 2>,
    ) -> Correction<f64, 2> {
        let (x, y) = (prediction.state()[0], prediction.state()[1]);
        let range = x.hypot(y);
        let turn = value[1] - y.atan2(x);
        let residual = Vector2::new(value[0] - range, turn - TAU * (turn / TAU).round());
        let square = range * range;
        let jacobian = Matrix2::new(x / range, y / range, -y / square, x / square);
        prediction.correct(
            residual,
            jacobian,
            Matrix2::new(0.05 * 0.05, 0.0, 0.0, 0.01 * 0.01),
            shared,
        )
    }
}

/// Drives in a circle about the origin at 0.5 rad/s, written as custom motion.
struct Circling;

impl Motion<f64, 2> for Circling {
    fn step(&self, state: &Vector2<f64>, dt: f64) -> Step<f64, 2> {
        let (sin, cos) = (0.5 * dt).sin_cos();
        let transition = Matrix2::new(cos, -sin, sin, cos);
        Step {
            state: transition * state,
            transition,
            noise: Matrix2::identity() * 1e-4 * dt,
        }
    }
}

#[test]
fn custom_nonlinear_models_work_across_the_angle_wrap() {
    let mut rng = Rng::new(8);
    let start = Estimate::new(Vector2::new(9.0, 1.0), Matrix2::identity());
    let mut filter = Kalman::new(Circling, Radar, start);
    let mut truth = Vector2::new(10.0, 0.0);
    let (mut total, mut wraps, mut last) = (0.0, 0, 0.0);
    for i in 0..10_000_u64 {
        if i > 0 {
            truth = Circling.step(&truth, 0.05).state
                + Vector2::new(rng.normal(), rng.normal()) * (1e-4_f64 * 0.05).sqrt();
        }
        let bearing = truth[1].atan2(truth[0]);
        wraps += u32::from((bearing - last).abs() > PI);
        last = bearing;
        let noise = Vector2::new(0.05 * rng.normal(), 0.01 * rng.normal());
        let value = Vector2::new(truth.norm(), bearing) + noise;
        let out = filter
            .ride(Sample::new(us(i * 50_000), value))
            .unwrap()
            .value;
        if i > 100 {
            total += error(&out.estimate, truth);
            assert!((out.estimate.mean - truth).norm() < 0.3);
        }
    }
    assert!(wraps > 30);
    let mean = total / 9_899.0;
    assert!((mean - 2.0).abs() < 0.4, "{mean}");
}

/// Mean error over many worlds in which the position sensor's timestamps are off by a
/// fixed amount. The filter is told `stated` and the truth is `actual`, in microseconds.
fn error_with_offset(stated: u64, actual: impl Fn(&mut Rng) -> f64) -> f64 {
    let runs = 3_000;
    let mut total = 0.0;
    for seed in 1..=runs {
        let mut cart = Cart::new(seed);
        // Fast enough for timing to matter: tens of meters per second.
        cart.truth[1] *= 15.0;
        let start = Estimate::new(
            Vector2::zeros(),
            Matrix2::new(START, 0.0, 0.0, 225.0 * START),
        );
        let sensors = (
            ScalarSensor::new(RowVector2::new(1.0, 0.0), POSITION),
            ScalarSensor::new(RowVector2::new(0.0, 1.0), SPEED),
        );
        let mut filter = Kalman::new(cart.motion, sensors, start);
        let late = actual(&mut cart.rng) / 1e6;
        let mut out = None;
        for _ in 0..150 {
            let mut reading = cart.reading();
            if let Either::First(position) = &mut reading.value {
                // What it saw was the position a little later or earlier.
                *position += cart.truth[1] * late;
                reading = reading.give_or_take(Duration::from_micros(stated));
            }
            out = filter.ride(reading);
        }
        total += error(&out.unwrap().value.estimate, cart.truth);
    }
    total / runs as f64
}

#[test]
fn a_constant_timing_offset_is_accounted_for() {
    let anywhere = |rng: &mut Rng| 20_000.0 * (2.0 * rng.uniform() - 1.0);
    // Stated honestly, the claimed uncertainty is right although 150 readings share an error.
    let honest = error_with_offset(20_000, anywhere);
    assert!((honest - 2.0).abs() < 0.2, "{honest}");
    // Not stated, the filter is badly overconfident.
    let silent = error_with_offset(0, anywhere);
    assert!(silent > 5.0, "{silent}");
    // Stating an error that is not there only makes it cautious.
    let cautious = error_with_offset(20_000, |_| 0.0);
    assert!(cautious < 2.0, "{cautious}");
}

#[test]
fn a_timing_error_does_not_average_out() {
    // Moving at a known 10 m/s with timestamps off by up to 30 ms: 0.3 m at most, which has
    // a standard deviation of 0.3 / sqrt(3). No number of readings gets below that.
    let start = Estimate::new(Vector2::new(0.0, 10.0), Matrix2::new(100.0, 0.0, 0.0, 0.0));
    let sensor = ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.5);
    let mut filter = Kalman::new(LinearMotion::constant_velocity(0.0), sensor, start);
    let mut sigma = 0.0;
    for i in 0..100_000_u64 {
        let reading = Sample::new(us(i * 1_000), i as f64 * 0.01).give_or_take(ms(30));
        sigma = filter.ride(reading).unwrap().value.estimate.sigma(0);
    }
    assert!((sigma - 0.3 / 3_f64.sqrt()).abs() < 1e-3, "{sigma}");
}

#[test]
fn confident_decisions_are_as_reliable_as_they_claim() {
    // Is the cart past 1 m? Ask once per world, right after a few readings.
    let limit = 1.0;
    let (mut hasty, mut sure, mut undecided) = ([0, 0], [0, 0], 0);
    for seed in 1..=20_000 {
        let mut cart = Cart::new(seed);
        let mut filter = cart.filter();
        let mut out = None;
        for _ in 0..6 {
            out = filter.ride(cart.reading());
        }
        let position = out.unwrap().map(|f| f.estimate.element(0));
        let truth = if cart.truth[0] > limit {
            Crossing::Rising
        } else {
            Crossing::Falling
        };
        // The hardest cases are the ones that count.
        let hard = (position.value.value - limit).abs() < 4.0 * position.value.sigma;
        if !hard {
            continue;
        }
        let bare = Threshold::new(limit, limit).ride(position.map(|p| p.value));
        hasty[usize::from(bare.unwrap().value != truth)] += 1;
        match Threshold::new(limit, limit).when_sure(2.33).ride(position) {
            Some(event) => sure[usize::from(event.value != truth)] += 1,
            None => undecided += 1,
        }
    }
    let rate = |[right, wrong]: [u32; 2]| f64::from(wrong) / f64::from(right + wrong);
    assert!(rate(hasty) > 0.05, "{hasty:?}");
    assert!(rate(sure) < 0.01, "{sure:?}");
    assert!(sure[0] > 1_000 && undecided > 1_000, "{sure:?} {undecided}");
}

#[test]
fn a_weighted_sum_uses_the_correlation() {
    let covariance = Matrix2::new(4.0, 3.9, 3.9, 4.0);
    let estimate = Estimate::new(Vector2::new(5.0, 3.0), covariance);
    let difference = estimate.weighted(&RowVector2::new(1.0, -1.0));
    assert!((difference.value - 2.0_f64).abs() < 1e-12);
    assert!((difference.sigma - 0.2_f64.sqrt()).abs() < 1e-12);
    assert_eq!(estimate.element(0).sigma, 2.0);
}

#[cfg(feature = "std")]
mod in_order {
    use std::pin::pin;

    use surf::{
        InOrder, Rider, Source,
        replay::{Collect, Replay, run_until_stalled},
    };

    use super::*;

    fn collect<S: Source>(source: S) -> Vec<S::Item> {
        let mut out = vec![];
        let rider = Rider::new(source, surf::Pass, Collect(&mut out));
        assert!(run_until_stalled(pin!(rider.run())).is_pending());
        out
    }

    #[test]
    fn sorts_by_timestamp_and_nests() {
        let every =
            |step: u64, n: u64| Replay::new((0..n).map(move |i| Sample::new(us(i * step), i)));
        let out = collect(InOrder::new(
            InOrder::new(every(3, 100), every(7, 50)),
            every(50, 7),
        ));
        let times: Vec<_> = out.iter().map(|s| s.at.as_micros()).collect();
        assert!(times.is_sorted());
        // Everything up to the point where one source ends. The rest might be too early.
        let mut expected: Vec<u64> = (0..100).map(|i| i * 3).collect();
        expected.extend((0..50).map(|i| i * 7));
        expected.extend((0..7).map(|i| i * 50));
        expected.sort_unstable();
        expected.retain(|t| *t <= 297);
        assert_eq!(times, expected);
        assert!(
            out.iter()
                .any(|s| matches!(s.value, Either::First(Either::Second(_))))
        );
    }

    #[test]
    fn a_whole_fusion_pipeline() {
        let mut cart = Cart::new(21);
        let filter = cart.filter();
        let (mut position, mut speed, mut truth) = (vec![], vec![], vec![]);
        for _ in 0..500 {
            let reading = cart.reading();
            truth.push((reading.at, cart.truth));
            match reading.value {
                Either::First(v) => position.push(Sample::new(reading.at, v)),
                Either::Second(v) => speed.push(Sample::new(reading.at, v)),
            }
        }
        // The recordings are separate, so their order is lost until `InOrder` restores it.
        let mut out: Vec<Sample<Fused<f64, 2>>> = vec![];
        {
            let input = InOrder::new(Replay::new(position), Replay::new(speed));
            let rider = Rider::new(input, filter, Collect(&mut out));
            assert!(run_until_stalled(pin!(rider.run())).is_pending());
        }
        assert!(out.len() > 480);
        for (out, (at, truth)) in out.iter().zip(truth) {
            assert_eq!(out.at, at);
            assert!(error(&out.value.estimate, truth) < 25.0);
        }
    }
}

#[test]
fn models_can_describe_their_uncertainty_in_time() {
    // Looking ahead costs certainty at the documented rate.
    let start = Estimate::new(Vector1::new(20.0), Matrix1::new(0.0));
    let sensor = ScalarSensor::new(RowVector1::new(1.0), 1.0);
    let mut filter = Kalman::new(LinearMotion::random_walk(0.04), sensor, start);
    filter.ride(Sample::new(us(0), 20.0));
    let ahead = filter.predict(us(0) + Duration::from_secs(25)).unwrap();
    assert!((ahead.sigma(0) - 1.0_f64).abs() < 1e-12);
}
