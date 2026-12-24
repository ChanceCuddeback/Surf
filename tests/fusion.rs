//! A filter from skeg as logic for a rider: late readings, wrong clocks, and several inputs. Skeg tests its math.
#![cfg(feature = "nalgebra")]

use std::f64::consts::TAU;

use embassy_time::{Duration, Instant};
use skeg::kalman::{Estimate, Fused, Kalman, LinearMotion, Motion, ScalarSensor};
use surf::{
    Either, Ride, Sample, TimeError,
    control::Timed,
    nalgebra::{Matrix2, RowVector2, Vector2},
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

const fn us(t: u64) -> Instant {
    Instant::from_micros(t)
}

/// Draws a random vector with the given covariance.
fn draw(rng: &mut Rng, covariance: Matrix2<f64>) -> Vector2<f64> {
    covariance.cholesky().unwrap().l() * Vector2::new(rng.normal(), rng.normal())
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
    Timed<Kalman<f64, 2, LinearMotion<f64, 2>, (ScalarSensor<f64, 2>, ScalarSensor<f64, 2>)>>;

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
        Timed::new(Kalman::new(self.motion, sensors, start))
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

/// What is known at `at`, without a new reading.
fn look_ahead(filter: &CartFilter, at: Instant) -> Option<Estimate<f64, 2>> {
    let time = filter.elapsed(at)?;
    Some(filter.controller().predict(time.since_last))
}

#[test]
fn late_readings_are_dropped_and_simultaneous_ones_are_not() {
    let mut cart = Cart::new(9);
    let mut filter = cart.filter();
    let at = |t, v| Sample::new(us(t), v);
    assert_eq!(look_ahead(&filter, us(1_000)), None);
    assert!(filter.ride(at(1_000, Either::First(1.0))).is_some());
    let before = look_ahead(&filter, us(1_000)).unwrap();
    assert!(filter.ride(at(999, Either::First(50.0))).is_none());
    assert_eq!(look_ahead(&filter, us(1_000)), Some(before));
    assert_eq!(look_ahead(&filter, us(999)), None);
    // Its speed is not known well, so a second ahead, neither is its position.
    let ahead = look_ahead(&filter, us(1_001_000)).unwrap();
    assert!(ahead.sigma(0) > 5.0 * before.sigma(0));
    let after = filter.ride(at(1_000, Either::Second(1.0))).unwrap().value;
    assert!(after.estimate.sigma(1) < before.sigma(1));
    cart.pass(1);
}

/// The uncertainty of the estimate already contains it, so nobody may count it again.
#[test]
fn an_estimate_has_no_timing_error_left() {
    let ms = Duration::from_millis;
    let ride = |error: Duration| {
        let mut filter = Cart::new(4).filter();
        let reading = Sample::new(us(1_000), Either::First(1.0)).give_or_take(error);
        filter.ride(reading).unwrap()
    };
    let (exact, vague) = (ride(ms(0)), ride(ms(500)));
    assert_eq!(vague.timing, TimeError::NONE);
    assert!(vague.value.estimate.sigma(0) > 1.5 * exact.value.estimate.sigma(0));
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
