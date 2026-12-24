//! Controllers in riders: the time comes from the samples, and nothing gets lost in silence.
#![cfg(feature = "nalgebra")]

use embassy_time::{Duration, Instant};
use skeg::{
    Controller as _, Elapsed,
    feedback::{Lqg, StateFeedback},
    kalman::{Actuated, Estimate, Kalman, LinearMotion, ScalarSensor},
    pid::{Gains, Pid, Tracking},
};
use surf::{
    Counter, Ride, Sample,
    control::Timed,
    nalgebra::{Matrix2, RowVector2, Vector1, Vector2},
};

/// Only the integral, so that the output is the time that has passed: 1 per second.
fn stopwatch() -> Timed<Pid<f64>> {
    let gains = Gains {
        proportional: 0.0,
        integral: 1.0,
        derivative: 0.0,
    };
    Timed::new(Pid::new(gains, -1e6, 1e6))
}

const fn sample(ms: u64, measured: f64) -> Sample<Tracking<f64>> {
    Sample::new(
        Instant::from_millis(ms),
        Tracking {
            target: 1.0,
            measured,
        },
    )
}

#[test]
fn time_comes_from_the_samples() {
    let mut watch = stopwatch();
    let mut total = |ms| watch.ride(sample(ms, 0.0)).unwrap();
    // Not from the start of the clock.
    assert_eq!(total(70_000).value, 0.0);
    assert_eq!(total(70_250).value, 0.25);
    // Twice at the same time is fine.
    assert_eq!(total(70_250).value, 0.25);
    let last = total(72_000);
    assert_eq!((last.at, last.value), (Instant::from_millis(72_000), 2.0));
}

#[test]
fn the_command_keeps_the_timing_error_of_the_measurement() {
    let input = sample(5, 0.0).give_or_take(Duration::from_micros(30));
    let output = stopwatch().ride(input).unwrap();
    assert_eq!(output.timing, input.timing);
}

#[test]
fn late_samples_and_nonsense_are_counted_and_take_no_time() {
    static DROPPED: Counter = Counter::new();
    let mut watch = stopwatch().count_dropped(&DROPPED);
    watch.ride(sample(1_000, 0.0));
    watch.ride(sample(2_000, 0.0));
    assert_eq!(watch.ride(sample(1_500, 0.0)), None);
    assert_eq!(watch.ride(sample(2_500, f64::NAN)), None);
    assert_eq!(DROPPED.get(), 2);
    // From the last good sample on, and not from the one with NaN.
    assert_eq!(watch.ride(sample(3_000, 0.0)).unwrap().value, 2.0);
    assert_eq!(DROPPED.get(), 2);
}

#[test]
fn it_recovers_from_a_timestamp_in_the_far_future() {
    let mut watch = stopwatch();
    watch.ride(sample(1_000, 0.0));
    let wrong = watch.ride(sample(10_000_000, 0.0)).unwrap().value;
    let late = (0..7).filter_map(|i| watch.ride(sample(1_010 + i, 0.0)));
    assert_eq!(late.count(), 0);
    // The eighth one in a row shows that the clock is back. No time has passed then.
    assert_eq!(watch.ride(sample(1_020, 0.0)).unwrap().value, wrong);
    assert_eq!(watch.ride(sample(2_020, 0.0)).unwrap().value, wrong + 1.0);
}

#[test]
fn settings_can_change_while_it_runs() {
    let mut watch = stopwatch();
    watch.ride(sample(0, 0.0));
    watch.controller_mut().set_gains(Gains {
        proportional: 0.0,
        integral: 3.0,
        derivative: 0.0,
    });
    assert_eq!(watch.ride(sample(1_000, 0.0)).unwrap().value, 3.0);
}

fn lqg() -> Lqg<f32, 2, 1, ScalarSensor<f32, 2>> {
    let filter = Kalman::new(
        Actuated::new(LinearMotion::constant_velocity(0.5), Vector2::new(0.0, 1.0)),
        ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.1),
        Estimate::new(Vector2::new(0.0, 3.0), Matrix2::identity()),
    );
    Lqg::new(filter, StateFeedback::new(RowVector2::new(1.0, 1.5)))
}

#[test]
fn a_timing_error_reaches_the_filter() {
    // It moves with 3 m/s, so 20 ms are 6 cm. The filter must not claim to know it better.
    let sigma = |error: Duration| {
        let mut control = Timed::new(lqg());
        let mut last = None;
        for i in 0..500 {
            let input = Sample::new(Instant::from_millis(i * 10), 0.03 * i as f32);
            last = control.ride(input.give_or_take(error));
        }
        last.unwrap().value.fused.estimate.sigma(0)
    };
    assert!(sigma(Duration::from_millis(20)) > sigma(Duration::from_ticks(0)));
}

/// The filter alone and the one inside of a controller are the same.
#[test]
fn without_a_command_an_lqg_estimates_like_the_filter() {
    let mut control = lqg();
    control = {
        // A gain of zero never does anything.
        let filter = *control.filter();
        Lqg::new(filter, StateFeedback::new(RowVector2::zeros()))
    };
    let filter = Kalman::new(
        LinearMotion::constant_velocity(0.5),
        ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.1),
        Estimate::new(Vector2::new(0.0, 3.0), Matrix2::identity()),
    );
    let mut filter = Timed::new(filter);
    let mut control = Timed::new(control);
    for i in 0..100_u16 {
        let input = Sample::new(
            Instant::from_millis(u64::from(i) * 7),
            (f32::from(i) * 0.3).sin(),
        );
        let steering = control.ride(input).unwrap().value;
        assert_eq!(steering.command, Vector1::zeros());
        assert_eq!(steering.fused, filter.ride(input).unwrap().value);
    }
}

/// A rider and the bare controller give the same commands.
#[test]
fn it_changes_nothing_about_the_controller() {
    let mut timed = Timed::new(lqg());
    let mut bare = lqg();
    for i in 0..100_u16 {
        let reading = (f32::from(i) * 0.3).sin();
        let input = Sample::new(Instant::from_millis(u64::from(i) * 10), reading);
        let since = if i == 0 { 0.0 } else { 0.01 };
        let expected = bare.step(&reading, Elapsed::seconds(since));
        assert_eq!(timed.ride(input).map(|out| out.value), expected);
    }
}

/// For logic that begins something new: the time counts from there, and not from the last sample.
#[test]
fn the_time_can_start_anew() {
    let mut watch = stopwatch();
    watch.ride(sample(1_000, 0.0));
    watch.start_at(Instant::from_secs(10));
    assert_eq!(
        watch.elapsed(Instant::from_secs(12)).unwrap().since_last,
        2.0
    );
    let now = watch.ride(sample(13_000, 0.0)).unwrap();
    assert!((now.value - 3.0).abs() < 1e-9, "{}", now.value);
    // What came before it is late.
    assert!(watch.ride(sample(9_000, 0.0)).is_none());
}

#[test]
fn what_is_not_there_is_left_out() {
    let some = Sample::new(Instant::from_secs(1), Some(3)).give_or_take(Duration::from_millis(2));
    assert_eq!(some.transpose(), Some(some.map(|_| 3)));
    assert_eq!(some.map(|_| None::<u8>).transpose(), None);
}
