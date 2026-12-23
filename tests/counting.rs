//! Whatever is dropped has to be counted. Every test knows how many readings went in and which of
//! them are useless.
#![cfg(feature = "std")]

use std::pin::pin;

use embassy_time::{Duration, Instant};
use surf::{
    Counter, Either, InOrder, Pass, Ride, Rider, Sample, Source,
    align::{Align, Averaged, Point},
    clock::{ClockSpec, Fix, Stamped, Synced},
    replay::{Collect, Replay, run_until_stalled},
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn samples(times: &[u64]) -> Vec<Sample<f32>> {
    let sample = |&t| Sample::new(Instant::from_millis(t), 1.0);
    times.iter().map(sample).collect()
}

fn collect<S: Source>(source: S) -> Vec<S::Item> {
    let mut all = vec![];
    let _ = run_until_stalled(pin!(Rider::new(source, Pass, Collect(&mut all)).run()));
    all
}

#[test]
fn it_stops_at_the_largest_number_and_can_be_shown() {
    let counter = Counter::new();
    counter.count();
    counter.count();
    assert_eq!(counter.get(), 2);
    assert_eq!(format!("{counter:?}"), "Counter(2)");
}

#[test]
fn aligning_counts_late_and_repeated_readings_of_each_sensor() {
    static POINT: Counter = Counter::new();
    static AVERAGED: Counter = Counter::new();
    // One is repeated, one is late.
    let one = Replay::new(samples(&[0, 10, 10, 4, 20, 30]));
    // Three are late.
    let two = Replay::new(samples(&[0, 5, 1, 2, 3, 10, 20, 30]));
    let rows = collect(Align::every(
        ms(10),
        (
            Point::new(one, ms(10)).count_dropped(&POINT),
            Averaged::new(two, ms(10)).count_dropped(&AVERAGED),
        ),
    ));
    assert_eq!(rows.len(), 2);
    assert_eq!((POINT.get(), AVERAGED.get()), (2, 3));
}

#[test]
fn merging_in_order_counts_what_came_too_late() {
    static DROPPED: Counter = Counter::new();
    // One source goes back in time, which it must not. Two of its readings are too old.
    let one = Replay::new(samples(&[10, 20, 5, 6, 40]));
    let two = Replay::new(samples(&[11, 21, 50]));
    let all = collect(InOrder::new(one, two).count_dropped(&DROPPED));
    let times: Vec<_> = all.iter().map(|s| s.at.as_millis()).collect();
    // The last one waits for a newer reading of the other source.
    assert_eq!(times, [10, 11, 20, 21, 40]);
    assert_eq!(DROPPED.get(), 2);
}

#[test]
fn clock_sync_counts_values_and_not_fixes() {
    static DROPPED: Counter = Counter::new();
    let spec = ClockSpec::new(1_000_000, 32, 100).with_wander(0);
    let at = Instant::from_micros;
    // A delay of up to 10 ms leaves 5 ms of doubt, which is too much without a fix.
    let mut synced = Synced::new(spec, ms(0)..=ms(10), Duration::from_micros(50));
    synced = synced.count_dropped(&DROPPED);
    let mut dropped = 0;
    for i in 1..=20_u64 {
        let now = i * 1_000;
        let stamped = Stamped {
            ticks: now,
            received: at(now + 5_000),
            value: i,
        };
        let out: Option<Sample<u64>> = synced.ride(Either::Second(stamped));
        dropped += u32::from(out.is_none());
        assert_eq!(out.is_none(), i <= 5, "{i}");
        if i >= 5 {
            let pulse = Fix::one_way(now + 500, at(now + 500), ms(0)..=Duration::from_micros(1));
            let none: Option<Sample<u64>> = synced.ride(Either::First(pulse));
            assert_eq!(none, None);
        }
    }
    assert_eq!((DROPPED.get(), dropped), (5, 5));
}

#[cfg(feature = "nalgebra")]
mod filters {
    use super::*;
    use surf::{
        attitude::{AttitudeFilter, Noise},
        imu::{Calibration, GRAVITY, Imu},
        kalman::{Estimate, Kalman, LinearMotion, ScalarSensor},
        nalgebra::{Matrix2, RowVector2, Vector2, Vector3},
    };

    #[test]
    fn kalman_counts_late_readings_but_not_glitches() {
        static DROPPED: Counter = Counter::new();
        let start = Estimate::new(Vector2::zeros(), Matrix2::identity());
        let mut filter = Kalman::new(
            LinearMotion::new(Matrix2::new(0.0, 1.0, 0.0, 0.0), Matrix2::identity()),
            ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.1),
            start,
        )
        .with_gate(4.0)
        .count_dropped(&DROPPED);
        let mut ride = |ms, value| {
            let out = filter.ride(Sample::new(Instant::from_millis(ms), value));
            out.map(|out| out.value.verdict.accepted)
        };
        assert_eq!(ride(10, 0.0), Some(true));
        assert_eq!(ride(20, 0.0), Some(true));
        assert_eq!(ride(15, 0.0), None, "late");
        assert_eq!(ride(30, 1e6), Some(false), "a glitch");
        assert_eq!(ride(12, 0.0), None, "late");
        assert_eq!(DROPPED.get(), 2);
    }

    #[test]
    fn the_attitude_filter_counts_useless_readings() {
        static DROPPED: Counter = Counter::new();
        let mut filter = AttitudeFilter::<f32>::new(Noise::default()).count_dropped(&DROPPED);
        let up = [0.0, 0.0, GRAVITY as f32];
        let mut ride = |ms, gyro: f32, accel: [f32; 3]| {
            let value = Imu {
                accel: Vector3::from(accel),
                gyro: Vector3::new(gyro, 0.0, 0.0),
            };
            let sample = Sample::new(Instant::from_millis(ms), value);
            filter.ride(Either::First(sample)).is_some()
        };
        assert!(!ride(5, 0.0, [0.0; 3]), "falls, so there is no up yet");
        assert!(ride(10, 0.0, up));
        assert!(!ride(15, f32::NAN, up), "nobody knows how it turned");
        assert!(ride(15, 0.0, [f32::NAN; 3]), "the gyroscope is enough");
        assert!(!ride(12, 0.0, up), "late");
        assert_eq!(DROPPED.get(), 3);

        // A new calibration is not a reading.
        let calibration = Sample::new(Instant::from_millis(20), Calibration::default());
        assert!(filter.ride(Either::Second(calibration)).is_none());
        assert_eq!(DROPPED.get(), 3);
    }
}
