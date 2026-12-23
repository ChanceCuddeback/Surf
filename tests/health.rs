//! Sensor health, checked on simulated sensors that fail in known ways.
#![cfg(feature = "nalgebra")]

use std::f64::consts::TAU;

use embassy_time::Instant;
use surf::{
    Either, Ride, Sample,
    health::{Condition, Health, Report},
    kalman::{Estimate, Fused, Kalman, LinearMotion, ScalarSensor, Verdict},
    nalgebra::{Matrix1, RowVector1, Vector1},
};

struct Rng(u64);

impl Rng {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) + 1) as f64 / (1_u64 << 53) as f64
    }

    fn normal(&mut self) -> f64 {
        (-2.0 * self.uniform().ln()).sqrt() * (TAU * self.uniform()).cos()
    }
}

/// Three thermometers with 0.2 degrees of noise in a slowly changing room. After reading
/// 6 000, `fault` may tamper with the second one. Returns every report as (reading, report).
fn run(
    seed: u64,
    readings: usize,
    gate: Option<f64>,
    mut fault: impl FnMut(usize, f64, &mut Rng) -> f64,
) -> Vec<(usize, Report)> {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let sensor = ScalarSensor::new(RowVector1::new(1.0), 0.2);
    let start = Estimate::new(Vector1::new(20.0), Matrix1::new(1.0));
    let sensors = ((sensor, sensor), sensor);
    let mut filter = Kalman::new(LinearMotion::random_walk(0.05), sensors, start);
    if let Some(sigmas) = gate {
        filter = filter.with_gate(sigmas);
    }
    let mut health = Health::<f64, 3>::new(100, 4.0);
    let mut room = 20.0 + rng.normal();
    let mut reports = vec![];
    for i in 0..readings {
        room += (0.05_f64 * 0.01).sqrt() * rng.normal();
        let mut value = room + 0.2 * rng.normal();
        if i % 3 == 1 && i >= 6_000 {
            value = fault(i, value, &mut rng);
        }
        let value = match i % 3 {
            0 => Either::First(Either::First(value)),
            1 => Either::First(Either::Second(value)),
            _ => Either::Second(value),
        };
        let at = Instant::from_millis(i as u64 * 10);
        let fused = filter.ride(Sample::new(at, value)).unwrap();
        assert_eq!(fused.value.verdict.sensor, i % 3);
        if let Some(report) = health.ride(fused) {
            reports.push((i, report.value));
        }
    }
    reports
}

fn after_fault(reports: &[(usize, Report)], sensor: usize) -> Option<(usize, Condition)> {
    let mut all = reports
        .iter()
        .filter(|(i, r)| *i > 6_000 && r.sensor == sensor);
    all.next().map(|(i, r)| (*i - 6_000, r.status))
}

#[test]
fn healthy_sensors_are_reported_once_and_as_healthy() {
    for seed in 1..=20 {
        let reports = run(seed, 12_000, None, |_, v, _| v);
        let reports: Vec<_> = reports.iter().map(|(_, r)| (r.sensor, r.status)).collect();
        let healthy = |sensor| (sensor, Condition::Healthy);
        assert_eq!(reports, [healthy(0), healthy(1), healthy(2)], "seed {seed}");
    }
}

#[test]
fn faults_are_detected_and_told_apart() {
    for seed in 1..=20 {
        for gate in [None, Some(4.0)] {
            // Creeps up by 0.02 degrees per second.
            let drift = run(seed, 30_000, gate, |i, v, _| v + (i - 6_000) as f64 * 2e-4);
            let (after, status) = after_fault(&drift, 1).expect("drift");
            assert_eq!(status, Condition::High, "seed {seed}");
            // By then it is off by at most 0.4 degrees, twice its noise.
            assert!(after < 2_000, "seed {seed}: {after}");

            let down = run(seed, 9_000, gate, |_, v, _| v - 0.4);
            assert_eq!(
                after_fault(&down, 1).unwrap().1,
                Condition::Low,
                "seed {seed}"
            );

            let noisy = run(seed, 9_000, gate, |_, v, rng| v + 0.3 * rng.normal());
            let (after, status) = after_fault(&noisy, 1).expect("noise");
            assert_eq!(status, Condition::Noisy, "seed {seed}");
            assert!(after < 700, "seed {seed}: {after}");

            let dead = run(seed, 9_000, gate, |_, _, _| f64::NAN);
            assert_eq!(
                after_fault(&dead, 1).unwrap().1,
                Condition::Noisy,
                "seed {seed}"
            );
        }
    }
}

#[test]
fn a_sensor_frozen_near_the_right_value_is_quiet() {
    // One sensor in a room that does not change. Frozen on the right value, it looks
    // perfect to everyone except someone who knows that real sensors have noise.
    let start = Estimate::new(Vector1::new(20.0), Matrix1::new(1.0));
    let sensor = ScalarSensor::new(RowVector1::new(1.0), 0.2);
    let mut filter = Kalman::new(LinearMotion::random_walk(1e-6), sensor, start);
    let mut health = Health::<f64, 1>::new(100, 4.0);
    let mut rng = Rng(77);
    let mut reports = vec![];
    for i in 0..1_000 {
        let value = if i < 500 {
            20.0 + 0.2 * rng.normal()
        } else {
            20.0
        };
        let fused = filter
            .ride(Sample::new(Instant::from_millis(i * 10), value))
            .unwrap();
        reports.extend(health.ride(fused).map(|r| (i, r.value.status)));
    }
    assert_eq!(reports, [(99, Condition::Healthy), (599, Condition::Quiet)]);
}

/// Feeds a health monitor directly and counts how many windows were not healthy.
fn alarms(window: usize, sigmas: f64, windows: usize, mut lean: impl FnMut(usize) -> f64) -> usize {
    let mut count = 0;
    for w in 0..windows {
        let mut health = Health::<f64, 1>::new(window, sigmas);
        let mut last = None;
        for i in 0..window {
            let lean = lean(w * window + i);
            let verdict = Verdict {
                sensor: 0,
                accepted: true,
                surprise: lean * lean,
                lean,
                values: 1,
            };
            let estimate = Estimate::new(Vector1::new(0.0), Matrix1::new(1.0));
            last = health.ride(Sample::new(
                Instant::from_ticks(0),
                Fused { estimate, verdict },
            ));
        }
        count += usize::from(last.unwrap().value.status != Condition::Healthy);
    }
    count
}

#[test]
fn false_alarms_are_as_rare_as_documented() {
    let mut rng = Rng(5);
    for window in [50, 200] {
        let rate = 40_000.0 / alarms(window, 3.0, 40_000, |_| rng.normal()) as f64;
        assert!(
            (130.0..300.0).contains(&rate),
            "once in {rate} windows of {window}"
        );
    }
    let rate = 200_000.0 / alarms(50, 4.0, 200_000, |_| rng.normal()) as f64;
    assert!((4_000.0..16_000.0).contains(&rate), "once in {rate}");
}

#[test]
fn it_finds_the_offset_it_promises() {
    // An offset of 2 * sigmas / sqrt(window) times the noise.
    let mut rng = Rng(6);
    let offset = 2.0 * 4.0 / 10.0;
    let found = alarms(100, 4.0, 5_000, |_| rng.normal() + offset);
    assert!(found > 4_990, "{found} of 5000");
}

#[test]
fn one_glitch_is_not_a_failure() {
    let mut rng = Rng(7);
    let glitch = |i: usize, rng: &mut Rng| if i % 50 == 25 { 1e6 } else { rng.normal() };
    let count = alarms(50, 4.0, 5_000, |i| glitch(i, &mut rng));
    assert!(count < 100, "{count} of 5000");
}

#[test]
fn a_known_offset_can_be_tolerated() {
    let mut rng = Rng(8);
    let mut status = |offset: f64, tolerance: f64| {
        let mut health = Health::<f64, 1>::new(1_000, 4.0).with_tolerance(tolerance);
        let mut last = None;
        for _ in 0..1_000 {
            let lean = rng.normal() + offset;
            let verdict = Verdict {
                sensor: 0,
                accepted: true,
                surprise: lean * lean,
                lean,
                values: 1,
            };
            let estimate = Estimate::new(Vector1::new(0.0), Matrix1::new(1.0));
            last = health.ride(Sample::new(
                Instant::from_ticks(0),
                Fused { estimate, verdict },
            ));
        }
        last.unwrap().value.status
    };
    assert_eq!(status(0.2, 0.0), Condition::High);
    assert_eq!(status(0.2, 0.3), Condition::Healthy);
    // A large one must not be mistaken for noise either.
    assert_eq!(status(1.0, 1.5), Condition::Healthy);
}
