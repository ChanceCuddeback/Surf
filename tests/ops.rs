//! Operators and history, called directly. No async needed.

use embassy_time::{Duration, Instant};
use surf::{
    Fraction, Interpolate, Ride, Sample, TimeError, Uncertain, Wake,
    ops::{
        Crossing, Decimate, Latency, LowPass, Rate, RollingMean, RollingStats, Threshold,
        WithSigma, map,
    },
};

const fn at(ms: u64, value: f64) -> Sample<f64> {
    Sample::new(Instant::from_millis(ms), value)
}

#[test]
fn wake_evicts_oldest_and_keeps_order() {
    let mut wake = Wake::<f64, 3>::new();
    assert_eq!(wake.push(at(0, 0.)), None);
    wake.push(at(10, 1.));
    wake.push(at(20, 2.));
    assert_eq!(wake.push(at(30, 3.)), Some(at(0, 0.)));
    assert_eq!(
        wake.iter().map(|s| s.value).collect::<Vec<_>>(),
        [1., 2., 3.]
    );
    assert_eq!(wake.since(Instant::from_millis(20)).count(), 2);
    assert_eq!((wake.len(), wake.span()), (3, Duration::from_millis(20)));
}

#[test]
fn wake_interpolates_but_never_extrapolates() {
    let mut wake = Wake::<f64, 4>::new();
    let value_at = |w: &Wake<f64, 4>, ms| w.value_at(Instant::from_millis(ms));
    assert_eq!(value_at(&wake, 0), None);
    wake.push(at(10, 1.));
    wake.push(at(20, 3.));
    assert_eq!(value_at(&wake, 10), Some(1.));
    assert_eq!(value_at(&wake, 15), Some(2.));
    assert_eq!(value_at(&wake, 20), Some(3.));
    assert_eq!(value_at(&wake, 9), None);
    assert_eq!(value_at(&wake, 21), None);
}

#[test]
fn stats_summarize_a_full_window() {
    let mut stats = RollingStats::<f64, 4>::new();
    for v in [2., 4., 4.] {
        assert_eq!(stats.ride(at(0, v)), None);
    }
    let s = stats.ride(at(0, 6.)).unwrap().value;
    assert_eq!((s.mean, s.variance, s.min, s.max), (4., 2., 2., 6.));
}

#[test]
fn low_pass_accounts_for_irregular_gaps() {
    let mut lp = LowPass::<f64>::new(Duration::from_millis(100));
    assert_eq!(lp.ride(at(0, 0.)).unwrap().value, 0.);
    assert_eq!(lp.ride(at(100, 1.)).unwrap().value, 0.5);
    // A gap of three time constants counts for three times as much.
    assert_eq!(lp.ride(at(400, 1.)).unwrap().value, 0.875);
}

#[test]
fn rate_uses_timestamps() {
    let mut rate = Rate::<f64>::new();
    assert_eq!(rate.ride(at(0, 0.)), None);
    assert_eq!(rate.ride(at(500, 1.)).unwrap().value, 2.);
    assert_eq!(rate.ride(at(500, 9.)), None, "time did not advance");
}

#[test]
fn threshold_ignores_noise_inside_the_band() {
    let mut t = Threshold::new(1.0, 2.0);
    let mut go = |v| t.ride(at(0, v)).map(|s| s.value);
    assert_eq!(go(1.5), None);
    assert_eq!(go(2.0), Some(Crossing::Rising));
    assert_eq!(go(1.5), None);
    assert_eq!(go(2.1), None);
    assert_eq!(go(f64::NAN), None);
    assert_eq!(go(1.0), Some(Crossing::Falling));
}

#[test]
fn decimate_keeps_the_first_of_each_group() {
    let mut d = Decimate::new(3);
    let kept: Vec<_> = (0..7).filter_map(|n| d.ride(n)).collect();
    assert_eq!(kept, [0, 3, 6]);
    let mut all = Decimate::new(0);
    assert_eq!((0..3).filter_map(|n| all.ride(n)).count(), 3);
}

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

#[test]
fn samples_stay_small() {
    assert_eq!(size_of::<Sample<f32>>(), 16);
}

#[test]
fn timing_errors_travel_through_operators() {
    let off = |t, v, error| at(t, v).give_or_take(ms(error));
    let error = |s: Option<TimeError>| s.unwrap().as_duration();

    // Several samples: the worst one counts, until it leaves the window.
    let mut mean = RollingMean::<f64, 2>::new();
    let mut rate = Rate::new();
    let mut out = vec![];
    for (t, e) in [(0, 1), (10, 5), (20, 2), (30, 2)] {
        let s = off(t, t as f64, e);
        out.push((
            mean.ride(s).map(|s| s.timing),
            rate.ride(s).map(|s| s.timing),
        ));
    }
    let worst: Vec<_> = out[1..].iter().map(|o| (error(o.0), error(o.1))).collect();
    assert_eq!(worst, [(ms(5), ms(5)), (ms(5), ms(5)), (ms(2), ms(2))]);

    // A filter with memory forgets a bad timestamp as it forgets the value.
    let mut lp = LowPass::new(ms(10));
    lp.ride(off(0, 0.0, 8));
    assert_eq!(error(lp.ride(at(10, 0.0)).map(|s| s.timing)), ms(4));

    // Decisions pass it on, and an uncertain latency adds to it.
    let event = Threshold::new(0.0, 1.0).ride(off(0, 2.0, 3));
    assert_eq!(error(event.map(|s| s.timing)), ms(3));
    let moved = Latency::new(ms(20))
        .give_or_take(ms(2))
        .ride(off(100, 0.0, 3))
        .unwrap();
    assert_eq!(
        (moved.at, moved.timing),
        (Instant::from_millis(80), ms(5).into())
    );
    // Too long for 32 bits: still never too small.
    assert!(
        TimeError::from(Duration::from_secs(1 << 40)).as_duration() > Duration::from_secs(3_600)
    );
}

#[test]
fn a_repeating_threshold_says_where_it_stands() {
    let mut t = Threshold::new(1.0, 2.0).repeating();
    let mut ride = |value: f32| {
        t.ride(Sample::new(Instant::from_millis(7), value))
            .map(|c| c.value)
    };
    // In between, and nothing is known yet.
    assert_eq!(ride(1.5), None);
    assert_eq!(ride(2.5), Some(Crossing::Rising));
    assert_eq!(ride(2.6), Some(Crossing::Rising));
    assert_eq!(ride(1.5), Some(Crossing::Rising));
    assert_eq!(ride(0.5), Some(Crossing::Falling));
    assert_eq!(ride(1.9), Some(Crossing::Falling));
    // Not a reading.
    assert_eq!(ride(f32::NAN), None);
    assert_eq!(ride(2.0), Some(Crossing::Rising));

    let mut sure = Threshold::new(10.0, 10.0).repeating().when_sure(2.0);
    let mut ride = |value: f32, sigma| {
        let sample = Sample::new(Instant::from_millis(7), Uncertain { value, sigma });
        sure.ride(sample).map(|c| c.value)
    };
    assert_eq!(ride(12.0, 0.5), Some(Crossing::Rising));
    assert_eq!(ride(9.0, 5.0), Some(Crossing::Rising));
    // Nobody knows anything.
    assert_eq!(ride(9.0, f32::NAN), None);
    assert_eq!(ride(9.0, f32::INFINITY), None);
}

#[test]
fn sure_thresholds_wait_for_certainty() {
    let mut sure = Threshold::new(10.0, 10.0).when_sure(2.0);
    let mut go = |value, sigma| {
        let sample = WithSigma::new(sigma).ride(at(0, value)).unwrap();
        sure.ride(sample).map(|s| s.value)
    };
    assert_eq!(go(11.0, 1.0), None);
    assert_eq!(go(12.0, 1.0), Some(Crossing::Rising));
    assert_eq!(go(9.0, 1.0), None);
    assert_eq!(go(9.0, 0.5), Some(Crossing::Falling));
    assert_eq!(go(100.0, f64::NAN), None);
    assert_eq!(go(100.0, f64::INFINITY), None);
}

#[test]
fn uncertainty_is_interpolated_without_wishful_thinking() {
    let (a, b) = (
        Uncertain {
            value: 0.0,
            sigma: 1.0,
        },
        Uncertain {
            value: 4.0,
            sigma: 3.0,
        },
    );
    let middle = a.interpolate(&b, Fraction::new(ms(1), ms(2))).unwrap();
    assert_eq!(
        middle,
        Uncertain {
            value: 2.0,
            sigma: 2.0
        }
    );
}

#[test]
fn map_changes_the_value_and_nothing_else() {
    let sample = at(5, 2.0).give_or_take(Duration::from_millis(3));
    let mut calls = 0;
    let mut half = map(|value: f64| {
        calls += 1;
        value / 2.0
    });
    let expected = at(5, 1.0).give_or_take(Duration::from_millis(3));
    assert_eq!(half.ride(sample), Some(expected));
    assert_eq!(calls, 1);
}
