//! The stress tester, checked on pipelines whose margins can be worked out by hand.
#![cfg(feature = "std")]
#![expect(clippy::float_cmp, reason = "these numbers have to be exact")]

use std::pin::pin;

use embassy_time::{Duration, Instant};
use surf::{
    Pass, Ride, Rider, Sample,
    align::{Align, Point},
    ops::{Crossing, Threshold},
    replay::{Collect, Replay, run_until_stalled},
    stress::{self, Rng, margin, same_events},
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// One sample every 10 ms, rising by 1 per second.
fn ramp(n: u64) -> Vec<Sample<f64>> {
    let sample = |i| Sample::new(Instant::from_millis(1_000 + i * 10), i as f64 / 100.0);
    (0..n).map(sample).collect()
}

/// Crosses 5.0 after 5 s.
fn decide(data: &[Sample<f64>]) -> Vec<Sample<Crossing>> {
    let mut threshold = Threshold::new(-1e9, 5.0);
    data.iter().filter_map(|s| threshold.ride(*s)).collect()
}

/// Disturbs a ramp and tells how the crossing fared, give or take 50 ms.
fn stressed(
    levels: impl IntoIterator<Item = u64>,
    tries: u64,
    disturb: impl Fn(&mut Vec<Sample<f64>>, u64, &mut Rng),
) -> stress::Report<u64> {
    let run = |level: &u64, rng: &mut Rng| {
        let mut data = ramp(1_000);
        disturb(&mut data, *level, rng);
        decide(&data)
    };
    margin(&decide(&ramp(1_000)), levels, tries, run, |a, b| {
        same_events(a, b, ms(50))
    })
}

#[test]
fn margins_match_the_ones_worked_out_by_hand() {
    // A late timestamp moves the event by as much. 50 ms are allowed.
    let late = stressed((0..=100).step_by(5), 1, |data, n, _| {
        stress::late(data, ms(n));
    });
    assert_eq!(late.safe_up_to(), Some(&50));

    // The crossing comes 5 s after the start, so 50 ms are 1% or 10 000 ppm.
    let drift = stressed((0..=20).map(|i| i * 1_000), 1, |data, n, _| {
        stress::drift(data, n as f64);
    });
    assert_eq!(drift.safe_up_to(), Some(&10_000));
    let slow = stressed((0..=20).map(|i| i * 1_000), 1, |data, n, _| {
        stress::drift(data, -(n as f64));
    });
    assert_eq!(slow.safe_up_to(), Some(&10_000));

    // At 1 per second, an offset of 0.05 moves the event by 50 ms.
    let offset = stressed(0..=10, 1, |data, n, _| {
        stress::offset(data, n as f64 / 100.0);
    });
    assert_eq!(offset.safe_up_to(), Some(&5));

    // Only the timestamp of the one deciding sample matters.
    let jitter = stressed((0..=100).step_by(10), 300, |data, n, rng| {
        stress::jitter(data, ms(n), rng);
    });
    assert_eq!(jitter.safe_up_to(), Some(&50));
    let failed: Vec<_> = jitter.rows.iter().map(|r| r.failures).collect();
    // At 100 ms, half of the possible shifts are too large.
    assert!((120..180).contains(failed.last().unwrap()), "{failed:?}");
}

#[test]
fn a_gap_is_survived_up_to_the_limit_of_align() {
    // Samples every 10 ms, and at most 30 ms may be bridged. A gap of 20 ms swallows two
    // samples at most, which leaves 30. A gap of 25 ms can swallow three.
    let run = |length: &u64, rng: &mut Rng| {
        let mut data = ramp(200);
        stress::gap(&mut data, ms(*length), rng);
        let mut rows = vec![];
        let align = Align::every(ms(10), (Point::new(Replay::new(data), ms(30)),));
        let rider = Rider::new(align, Pass, Collect(&mut rows));
        assert!(run_until_stalled(pin!(rider.run())).is_pending());
        rows.len()
    };
    let expected = run(&0, &mut Rng::new(0));
    assert_eq!(expected, 200);
    // Losing a few rows at either end is fine. A hole in the middle loses at least 3.
    let report = margin(&expected, (0..=40).step_by(5), 300, run, |a, b| b + 2 >= *a);
    assert_eq!(report.safe_up_to(), Some(&20), "{report}");
}

#[test]
fn reports_are_reproducible_and_seeds_recreate_failures() {
    let noisy = |data: &mut Vec<Sample<f64>>, n: u64, rng: &mut Rng| {
        stress::noise(data, n as f64 / 100.0, rng);
    };
    let first = stressed(0..=10, 50, noisy);
    assert_eq!(first, stressed(0..=10, 50, noisy));

    let failed = first.rows.iter().find(|r| r.failures > 0).unwrap();
    let mut data = ramp(1_000);
    noisy(
        &mut data,
        failed.level,
        &mut Rng::new(failed.first_failure.unwrap()),
    );
    assert!(!same_events(&decide(&ramp(1_000)), &decide(&data), ms(50)));
}

#[test]
fn a_lucky_pass_above_a_failure_does_not_count() {
    let report = margin(
        &0,
        [1, 2, 3, 4],
        2,
        |level, _| i32::from(*level == 3),
        |a, b| a == b,
    );
    assert_eq!(report.safe_up_to(), Some(&2));
    let text = report.to_string();
    assert!(text.starts_with("safe up to 2\n"), "{text}");
    assert!(
        text.contains("3: 2 of 2 failed, first with seed 0"),
        "{text}"
    );
    assert!(
        text.contains("4: 0 of 2 failed, so the true rate is likely below 77.6%"),
        "{text}"
    );
    let hopeless = margin(&0, [1], 1, |_, _| 1, |a, b| a == b);
    assert_eq!(hopeless.safe_up_to(), None);
}

#[test]
fn events_are_compared_by_kind_order_and_time() {
    let at = |t, v| Sample::new(Instant::from_millis(t), v);
    let a = [at(100, 'x'), at(200, 'y')];
    assert!(same_events(&a, &[at(110, 'x'), at(190, 'y')], ms(10)));
    assert!(!same_events(&a, &[at(111, 'x'), at(200, 'y')], ms(10)));
    assert!(!same_events(&a, &[at(100, 'y'), at(200, 'y')], ms(10)));
    assert!(!same_events(&a, &a[..1], ms(10)));
}

#[test]
fn disturbances_do_what_they_say() {
    let n = 20_000;
    let clean = ramp(n);
    let rng = &mut Rng::new(1);
    let disturbed = |f: &mut dyn FnMut(&mut Vec<Sample<f64>>)| {
        let mut data = clean.clone();
        f(&mut data);
        data
    };
    let shift =
        |a: &Sample<f64>, b: &Sample<f64>| b.at.as_micros() as f64 - a.at.as_micros() as f64;

    // Jitter: up to 4 ms either way, evenly spread.
    let data = disturbed(&mut |d| stress::jitter(d, ms(4), rng));
    let shifts: Vec<_> = clean.iter().zip(&data).map(|(a, b)| shift(a, b)).collect();
    let (min, max) = shifts
        .iter()
        .fold((0.0, 0.0), |(l, h), s| (s.min(l), s.max(h)));
    assert!((-4_000.0..-3_950.0).contains(&min) && (3_950.0..=4_000.0).contains(&max));
    assert!((shifts.iter().sum::<f64>() / n as f64).abs() < 70.0);

    // Noise: the right size, no offset, timestamps untouched.
    let data = disturbed(&mut |d| stress::noise(d, 0.5, rng));
    let errors: Vec<_> = clean
        .iter()
        .zip(&data)
        .map(|(a, b)| b.value - a.value)
        .collect();
    let mean = errors.iter().sum::<f64>() / n as f64;
    let sigma = (errors.iter().map(|e| e * e).sum::<f64>() / n as f64).sqrt();
    assert!(
        mean.abs() < 0.015 && (sigma - 0.5).abs() < 0.01,
        "{mean} {sigma}"
    );
    assert!(clean.iter().zip(&data).all(|(a, b)| a.at == b.at));

    // Losses and glitches: the right share of samples.
    let data = disturbed(&mut |d| stress::drop_some(d, 0.3, rng));
    assert!((data.len() as f64 / n as f64 - 0.7).abs() < 0.015);
    assert!(disturbed(&mut |d| stress::drop_some(d, 1.0, rng)).is_empty());
    assert_eq!(disturbed(&mut |d| stress::drop_some(d, 0.0, rng)), clean);
    let data = disturbed(&mut |d| stress::glitch(d, 0.1, 7.0, rng));
    let hits: Vec<_> = clean
        .iter()
        .zip(&data)
        .map(|(a, b)| b.value - a.value)
        .collect();
    let up = hits.iter().filter(|h| (**h - 7.0).abs() < 1e-9).count() as f64 / n as f64;
    let down = hits.iter().filter(|h| (**h + 7.0).abs() < 1e-9).count() as f64 / n as f64;
    assert!(
        (up - 0.05).abs() < 0.007 && (down - 0.05).abs() < 0.007,
        "{up} {down}"
    );

    // A gap and a frozen sensor: one stretch of the right length.
    for _ in 0..200 {
        let data = disturbed(&mut |d| stress::gap(d, ms(500), rng));
        let lost = clean.len() - data.len();
        let at_end = data.last() != clean.last();
        assert!(lost == 50 || at_end && lost < 50, "{lost}");
        let data = disturbed(&mut |d| stress::stick(d, ms(500), rng));
        assert_eq!(data.len(), clean.len());
        let changed: Vec<_> = (0..data.len())
            .filter(|&i| data[i].value != clean[i].value)
            .collect();
        if let (Some(&a), Some(&b)) = (changed.first(), changed.last()) {
            assert_eq!(b - a + 1, changed.len(), "one stretch");
            assert!(changed.len() == 50 || changed.len() < 50 && b == data.len() - 1);
            assert!(changed.iter().all(|&i| data[i].value == clean[a - 1].value));
        }
    }

    // Drift: 1% fast or slow, counted from the first sample.
    for ppm in [10_000.0, -10_000.0] {
        let data = disturbed(&mut |d| stress::drift(d, ppm));
        assert_eq!(shift(&clean[0], &data[0]), 0.0);
        assert_eq!(shift(&clean[100], &data[100]), ppm.signum() * 10_000.0);
    }

    // Reordering: the same samples, displaced by no more than the delay allows.
    let data = disturbed(&mut |d| stress::reorder(d, ms(35), rng));
    let moved = data.iter().zip(&clean).filter(|(a, b)| a != b).count();
    assert!(moved > clean.len() / 2);
    let mut newest = Instant::from_ticks(0);
    for s in &data {
        newest = newest.max(s.at);
        assert!(newest - s.at <= ms(35));
    }
    let mut sorted = data;
    sorted.sort_by_key(|s| s.at);
    assert_eq!(sorted, clean);
}

#[test]
fn empty_recordings_are_fine() {
    let rng = &mut Rng::new(0);
    let mut none: Vec<Sample<f64>> = vec![];
    stress::drift(&mut none, 5.0);
    stress::gap(&mut none, ms(5), rng);
    stress::stick(&mut none, ms(5), rng);
    stress::reorder(&mut none, ms(5), rng);
    assert!(none.is_empty());
}
