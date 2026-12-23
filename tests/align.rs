//! Alignment, checked against signals whose true value is known at every instant.
#![cfg(feature = "std")]

use std::{
    f64::consts::{PI, TAU},
    pin::pin,
};

use embassy_futures::join::join3;
use embassy_sync::blocking_mutex::raw::NoopRawMutex as M;
use embassy_time::{Duration, Instant};
use surf::{
    Angle, Held, Pass, Ride, Rider, Sample, Source,
    align::{Align, Averaged, Point, Track},
    ops::{Latency, RollingMean},
    replay::{Collect, Replay, run_until_stalled},
    wave::{Broadcast, Overflow},
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn secs(at: Instant) -> f64 {
    at.as_micros() as f64 / 1e6
}

/// Samples `signal` at the given microsecond timestamps.
fn sampled<T>(times: impl IntoIterator<Item = u64>, signal: impl Fn(f64) -> T) -> Vec<Sample<T>> {
    let sample = |us| {
        let at = Instant::from_micros(us);
        Sample::new(at, signal(secs(at)))
    };
    times.into_iter().map(sample).collect()
}

fn rows<T: Track>(period: Duration, tracks: T) -> Vec<Sample<T::Value>> {
    let mut rows = vec![];
    let rider = Rider::new(Align::every(period, tracks), Pass, Collect(&mut rows));
    assert!(run_until_stalled(pin!(rider.run())).is_pending());
    rows
}

fn point<T: surf::Interpolate>(
    data: &[Sample<T>],
    max_gap: Duration,
) -> Point<impl Source<Item = Sample<T>>, T> {
    Point::new(Replay::new(data.to_vec()), max_gap)
}

fn averaged<T: surf::Linear>(
    data: &[Sample<T>],
    max_gap: Duration,
) -> Averaged<impl Source<Item = Sample<T>>, T> {
    Averaged::new(Replay::new(data.to_vec()), max_gap)
}

/// Timestamps with random spacing between `min` and `max` microseconds.
fn jittered(mut seed: u64, min: u64, max: u64, end: u64) -> Vec<u64> {
    let mut times = vec![];
    let mut t = 0;
    while t < end {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        t += min + (seed >> 33) % (max - min);
        times.push(t);
    }
    times
}

fn at_ms<T>(rows: &[Sample<T>]) -> Vec<u64> {
    rows.iter().map(|r| r.at.as_millis()).collect()
}

#[test]
fn straight_lines_are_exact_whatever_the_rates_and_jitter() {
    for seed in 1..=50 {
        let a = sampled(jittered(seed, 300, 4_000, 1_000_000), |t| 3.0 * t - 1.0);
        let b = sampled(jittered(seed + 99, 9_000, 45_000, 1_000_000), |t| {
            5.0 - 2.0 * t
        });
        let c = sampled(jittered(seed + 7, 2_000, 30_000, 1_000_000), |t| 7.0 * t);
        let out = rows(
            ms(10),
            (point(&a, ms(4)), point(&b, ms(45)), averaged(&c, ms(30))),
        );

        // Every row that all three sensors cover is there, exactly once and in order.
        let first = a[0]
            .at
            .max(b[0].at)
            .max(c[0].at + ms(5))
            .as_micros()
            .div_ceil(10_000);
        let ends = [&a, &b].map(|s| s.last().unwrap().at);
        let end = ends[0].min(ends[1]).min(c.last().unwrap().at - ms(5));
        let expected: Vec<_> = (first..=end.as_micros() / 10_000).map(|k| k * 10).collect();
        assert_eq!(at_ms(&out), expected, "seed {seed}");

        for Sample { at, value, .. } in out {
            let t = secs(at);
            assert!((value.0 - (3.0 * t - 1.0)).abs() < 1e-9);
            assert!((value.1 - (5.0 - 2.0 * t)).abs() < 1e-9);
            assert!((value.2 - 7.0 * t).abs() < 1e-9);
        }
    }
}

#[test]
fn curved_signals_stay_within_the_documented_bound() {
    let (amplitude, hz, gap) = (2.0, 1.5, 0.020);
    let signal = |t: f64| amplitude * (TAU * hz * t).sin();
    let data = sampled((0..200).map(|i| i * 20_000), signal);
    let worst = rows(ms(7), (point(&data, ms(20)),))
        .iter()
        .map(|r| (r.value.0 - signal(secs(r.at))).abs())
        .fold(0.0, f64::max);
    let bound = amplitude * (TAU * hz * gap).powi(2) / 8.0;
    assert!(worst <= bound, "{worst} > {bound}");
    assert!(
        worst > 0.9 * bound,
        "the bound should be tight, got {worst} of {bound}"
    );
}

#[test]
fn uncorrected_latency_biases_and_correction_removes_it() {
    // Both sensors see the same ramp of 10 units/s. The slow one reports 30 ms late.
    let ramp = |t: f64| 10.0 * t;
    let fast = sampled((0..100).map(|i| i * 5_000), ramp);
    let late: Vec<_> = sampled((0..12).map(|i| i * 40_000), ramp)
        .into_iter()
        .map(|s| Sample::new(s.at + ms(30), s.value))
        .collect();
    let mut latency = Latency::new(ms(30));
    let fixed: Vec<_> = late.iter().filter_map(|&s| latency.ride(s)).collect();

    let error = |slow: &[Sample<f64>]| {
        let out = rows(ms(10), (point(&fast, ms(5)), point(slow, ms(40))));
        assert!(out.len() > 20);
        out.iter()
            .map(|r| r.value.0 - r.value.1)
            .fold(0.0, f64::max)
    };
    assert!((error(&late) - 0.3).abs() < 1e-9, "10 units/s times 30 ms");
    assert!(error(&fixed).abs() < 1e-9);
}

#[test]
fn centered_mean_removes_the_filter_lag() {
    let ramp = sampled(jittered(3, 500, 9_000, 500_000), |t| 4.0 * t);
    let worst = |mut mean: RollingMean<f64, 8>| {
        ramp.iter()
            .filter_map(|&s| mean.ride(s))
            .map(|s| (s.value - 4.0 * secs(s.at)).abs())
            .fold(0.0, f64::max)
    };
    assert!(worst(RollingMean::new()) > 0.05);
    // What is left is timestamp rounding: under one microsecond of ramp.
    assert!(worst(RollingMean::centered()) < 4.1e-6);
}

#[test]
fn dropouts_leave_holes_and_are_never_bridged() {
    // Sensor `b` dies from 100 ms to 200 ms.
    let a = sampled((0..60).map(|i| i * 5_000), |_| 1.0);
    let b = sampled(
        (0..30)
            .map(|i| i * 10_000)
            .filter(|t| !(100_001..200_000).contains(t)),
        |_| 2.0,
    );
    let expected: Vec<u64> = (1..=5).chain(10..=14).map(|k| k * 20).collect();
    assert_eq!(
        at_ms(&rows(ms(20), (point(&a, ms(5)), point(&b, ms(10))))),
        expected
    );

    // An average needs the whole period, so it also loses the rows on the edges.
    let expected: Vec<u64> = (1..=4).chain(11..=14).map(|k| k * 20).collect();
    assert_eq!(
        at_ms(&rows(ms(20), (point(&a, ms(5)), averaged(&b, ms(10))))),
        expected
    );
}

#[test]
fn rows_carry_the_worst_timing_error_behind_them() {
    // The third sample of `a` has a bad timestamp. `b` is always off by 1 ms.
    let mut a = sampled((0..10).map(|i| i * 10_000), |t| t);
    let b = sampled((0..20).map(|i| i * 5_000), |t| t);
    let b: Vec<_> = b.into_iter().map(|s| s.give_or_take(ms(1))).collect();
    a[2] = a[2].give_or_take(ms(3));
    let errors = |rows: Vec<Sample<(f64, f64)>>| -> Vec<u64> {
        rows.iter()
            .take(5)
            .map(|r| r.timing.as_duration().as_millis())
            .collect()
    };
    // Rows at 5, 10, 15, 20 and 25 ms. Only those next to 20 ms are affected.
    assert_eq!(
        errors(rows(ms(5), (point(&a, ms(10)), point(&b, ms(5))))),
        [1, 1, 3, 3, 3]
    );
    // Rows at 10, 20, 30, 40, 50 ms, each covering 5 ms on either side.
    assert_eq!(
        errors(rows(ms(10), (averaged(&a, ms(10)), point(&b, ms(5))))),
        [3, 3, 3, 1, 1]
    );
}

#[test]
fn a_very_long_dropout_is_skipped_in_one_step() {
    let year = 365 * 24 * 3600 * 1_000_000_u64;
    let data = sampled([0, 1_000, 2_000, year, year + 1_000], |_| 0.0);
    assert_eq!(rows(ms(1), (point(&data, ms(1)),)).len(), 4);
    assert_eq!(rows(ms(1), (averaged(&data, ms(1)),)).len(), 1);
}

#[test]
fn averages_conserve_the_integral() {
    // Irregular samples of a rough signal. Integrate it directly, then via the rows.
    let data = sampled(jittered(11, 200, 3_000, 2_000_000), |t| {
        (40.0 * t).sin() + 0.5 * (333.0 * t).cos() + t
    });
    let out = rows(ms(20), (averaged(&data, ms(3)),));
    let (from, to) = (out[0].at - ms(10), out.last().unwrap().at + ms(10));

    let value_at = |t: f64| {
        let i = data.partition_point(|s| secs(s.at) < t).max(1);
        let (a, b) = (&data[i - 1], &data[i]);
        a.value + (b.value - a.value) * (t - secs(a.at)) / (secs(b.at) - secs(a.at))
    };
    let mut knots = vec![secs(from), secs(to)];
    knots.extend(
        data.iter()
            .map(|s| secs(s.at))
            .filter(|&t| t > secs(from) && t < secs(to)),
    );
    knots.sort_by(f64::total_cmp);
    let direct: f64 = knots
        .windows(2)
        .map(|w| (w[1] - w[0]) * (value_at(w[0]) + value_at(w[1])) / 2.0)
        .sum();
    let through_rows: f64 = out.iter().map(|r| r.value.0 * 0.020).sum();
    assert!(out.len() > 90);
    assert!(
        (direct - through_rows).abs() < 1e-9,
        "{direct} vs {through_rows}"
    );
}

#[test]
fn averaging_rejects_vibration_that_point_sampling_aliases() {
    // 50 Hz hum on a 1 kHz sensor, aligned to 10 Hz. There is no real slow signal.
    let hum = sampled((0..2_000).map(|i| i * 1_000), |t| {
        (TAU * 50.0 * t + 1.0).sin()
    });
    let out = rows(ms(100), (point(&hum, ms(1)), averaged(&hum, ms(1))));
    for r in &out {
        assert!(r.value.0 > 0.8, "point sampling invents a constant offset");
        assert!(
            r.value.1.abs() < 1e-9,
            "the average sees that there is nothing"
        );
    }
}

#[test]
fn angles_take_the_short_way_round() {
    // One turn per second, reported in [-π, π], so it wraps every second.
    let spin = |t: f64| Angle((TAU * t + PI).rem_euclid(TAU) - PI);
    let data = sampled((0..150).map(|i| i * 21_000), spin);
    let out = rows(ms(10), (point(&data, ms(21)),));
    assert!(out.len() > 300);
    for r in out {
        let error = r.value.0.0 - TAU * secs(r.at);
        assert!((error / TAU - (error / TAU).round()).abs() < 1e-9);
        assert!(r.value.0.0.abs() <= PI + 1e-9);
    }
    // Half a turn could have gone either way, so there is no honest answer.
    let flip = sampled([0, 20_000], |t| Angle(if t > 0.0 { PI } else { 0.0 }));
    assert_eq!(at_ms(&rows(ms(10), (point(&flip, ms(20)),))), [20]);
}

#[test]
fn switches_are_held_not_blended() {
    let valve = sampled([0, 30_000, 60_000], |t| Held(t >= 0.03));
    let out = rows(ms(10), (point(&valve, ms(30)),));
    let open: Vec<_> = out.iter().map(|r| r.value.0.0).collect();
    assert_eq!(open, [false, false, true, true, true, true]);
}

#[test]
fn late_and_repeated_samples_are_ignored() {
    let data = sampled([0, 10_000, 10_000, 4_000, 20_000], |t| t);
    let out = rows(ms(5), (point(&data, ms(10)),));
    assert_eq!(at_ms(&out), [5, 10, 15, 20]);
    assert!(out.iter().all(|r| (r.value.0 - secs(r.at)).abs() < 1e-12));
}

#[test]
fn works_across_waves_with_very_different_rates() {
    // 1 kHz against 20 Hz. The fast wave holds one slow period of samples.
    let fast = Broadcast::<M, Sample<f64>, 64, 1>::new();
    let slow = Broadcast::<M, Sample<f64>, 2, 1>::new();
    let mut out = vec![];
    {
        let align = Align::every(
            ms(10),
            (
                Averaged::new(fast.rx().unwrap(), ms(1)),
                Point::new(slow.rx().unwrap(), ms(50)),
            ),
        );
        let data = sampled((0..1_000).map(|i| i * 1_000), |t| t);
        let a = Rider::new(Replay::new(data), Pass, fast.tx(Overflow::Block).unwrap());
        let data = sampled((0..21).map(|i| i * 50_000), |t| t);
        let b = Rider::new(Replay::new(data), Pass, slow.tx(Overflow::Block).unwrap());
        let c = Rider::new(align, Pass, Collect(&mut out));
        assert!(run_until_stalled(pin!(join3(a.run(), b.run(), c.run()))).is_pending());
    }
    assert_eq!(at_ms(&out), (1..=99).map(|k| k * 10).collect::<Vec<_>>());
    assert!(out.iter().all(|r| (r.value.0 - r.value.1).abs() < 1e-9));
    assert_eq!((fast.lost(), slow.lost()), (0, 0));
}

#[cfg(feature = "nalgebra")]
mod with_nalgebra {
    use surf::nalgebra::{UnitQuaternion, Vector3};

    use super::*;

    #[test]
    fn orientation_turns_at_constant_rate_and_vectors_go_straight() {
        let axis = Vector3::new(1.0, 2.0, -0.5).normalize();
        let attitude = |t: f64| UnitQuaternion::from_scaled_axis(axis * 4.0 * t);
        let accel = |t: f64| Vector3::new(t, -2.0 * t, 9.81);
        let q = sampled((0..60).map(|i| i * 33_000), attitude);
        // A quaternion and its negative are the same rotation. Real sensors flip sign.
        let q: Vec<_> = q
            .into_iter()
            .enumerate()
            .map(|(i, s)| {
                s.map(|q| {
                    if i % 3 == 0 {
                        UnitQuaternion::new_unchecked(-q.into_inner())
                    } else {
                        q
                    }
                })
            })
            .collect();
        let v = sampled((0..400).map(|i| i * 5_000), accel);

        let out = rows(ms(10), (point(&q, ms(33)), averaged(&v, ms(5))));
        assert!(out.len() > 150);
        for Sample {
            at, value: (q, v), ..
        } in out
        {
            assert!(q.angle_to(&attitude(secs(at))) < 1e-7);
            assert!((q.norm() - 1.0).abs() < 1e-12);
            assert!((v - accel(secs(at))).norm() < 1e-9);
        }
    }

    #[test]
    fn a_half_turn_between_orientations_is_undetermined() {
        let q = sampled([0, 20_000], |t| {
            UnitQuaternion::from_scaled_axis(Vector3::z() * if t > 0.0 { PI } else { 0.0 })
        });
        assert_eq!(at_ms(&rows(ms(10), (point(&q, ms(20)),))), [20]);
    }
}
