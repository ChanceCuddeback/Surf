//! Operators and history, called directly. No async needed.

use embassy_time::{Duration, Instant};
use surf::{
    Ride, Sample, Wake,
    ops::{Crossing, Decimate, LowPass, Rate, RollingStats, Threshold},
};

fn at(ms: u64, value: f64) -> Sample<f64> {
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
fn stats_summarise_a_full_window() {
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
