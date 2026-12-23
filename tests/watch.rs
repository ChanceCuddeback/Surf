//! Checks on the output of a rider: they find what they should, and stay quiet otherwise.
#![cfg(feature = "std")]

use std::{cell::RefCell, pin::pin, rc::Rc};

use embassy_time::{Duration, Instant};
use surf::{
    Pass, RideExt, Rider, Sample, Sink, Uncertain,
    halt::{Halt, SafeState},
    replay::{Collect, Replay, run_until_stalled},
    ride_fn,
    stress::Rng,
    watch::{Check, Checks, Monitor, Readings, Warning},
    wave::{Overflow, Queue},
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// One reading every 10 ms.
const fn at(i: usize) -> Instant {
    Instant::from_millis(1_000 + 10 * i as u64)
}

/// What a monitor says about readings: at which reading, about which number, whether it begins.
fn judge<V: Readings, const N: usize>(
    mut monitor: Monitor<V, N>,
    readings: impl IntoIterator<Item = V>,
) -> Vec<(usize, Warning)> {
    let mut warnings = vec![];
    for (i, reading) in readings.into_iter().enumerate() {
        let sample = Sample::new(at(i), reading).give_or_take(ms(3));
        monitor.check(&sample, |w| {
            assert_eq!((w.at, w.timing), (sample.at, sample.timing));
            warnings.push((i, w.value));
        });
    }
    warnings
}

/// The same without the measured values.
fn events(warnings: &[(usize, Warning)]) -> Vec<(usize, Check, bool)> {
    warnings
        .iter()
        .map(|(i, w)| (*i, w.check, w.active))
        .collect()
}

fn noise(rng: &mut Rng, n: usize) -> Vec<f32> {
    (0..n).map(|_| rng.normal() as f32).collect()
}

#[test]
fn everything_is_off_at_first() {
    let garbage = [0.0, f32::NAN, 1e30, f32::NEG_INFINITY, -5.0, 0.0, 0.0];
    let mut monitor = Monitor::new("x", Checks::new());
    // The times jump back and forth, too.
    for (i, value) in garbage.into_iter().cycle().take(500).enumerate() {
        let at = Instant::from_millis(((i * 7_919) % 1_000) as u64);
        monitor.check(&Sample::new(at, value), |w| panic!("{:?}", w.value));
    }
    // Also with a window that nobody looks at.
    let checks = Checks::new().window::<16>().normal(0.0, 1.0);
    let readings = garbage.into_iter().cycle().take(500);
    assert_eq!(judge(Monitor::<f32, 16>::new("x", checks), readings), []);
}

#[test]
fn single_readings_are_checked() {
    let checks = Checks::new().range(-1.0, 3.0).jump(2.0).finite().calm(3);
    let readings = [
        1.0,
        3.0,  // exactly both limits
        3.5,  // out of range
        2.0,  // good
        -1.0, // jumps by 3
        -1.1, // out of range again, before the warning was over
        0.0,
        f32::NAN,
        0.5, // does not jump, as NaN does not count
        0.5,
        0.5, // three good ones: finite and range are fine again
        0.5,
    ];
    let warnings = judge(Monitor::<f32>::new("pump", checks), readings);
    let expected = [
        (2, Check::Range, true),
        (4, Check::Jump, true),
        (7, Check::Finite, true),
        (8, Check::Jump, false),
        (10, Check::Finite, false),
        (10, Check::Range, false),
    ];
    assert_eq!(events(&warnings), expected);
    let (_, range) = warnings[0];
    assert_eq!((range.value, range.limit), (3.5, 3.0));
    let (_, jump) = warnings[1];
    assert_eq!((jump.value, jump.limit, jump.number), (-3.0, 2.0, 0));
    assert_eq!(range.to_string(), "pump: Range is 3.500, limit 3.000");
    assert_eq!(warnings[5].1.to_string(), "pump: Range is fine again");
    // The lower limit is reported if that is the one.
    let low = judge(Monitor::<f32>::new("x", checks), [-7.0]);
    assert_eq!((low[0].1.value, low[0].1.limit), (-7.0, -1.0));
}

#[test]
fn timestamps_are_checked() {
    let checks = Checks::<f32>::new().interval(ms(15)).clock().calm(2);
    let mut monitor = Monitor::<f32>::new("x", checks);
    let mut seen = vec![];
    for at in [100, 110, 125, 141, 151, 161, 161, 150, 160, 170] {
        let sample = Sample::new(Instant::from_millis(at), 0.0);
        monitor.check(&sample, |w| {
            seen.push((at, w.value.check, w.value.active, w.value.value));
        });
    }
    let expected = [
        (141, Check::Interval, true, 0.016),
        (161, Check::Interval, false, 0.01),
        // Standing still is fine, because one packet can carry several readings.
        (150, Check::Clock, true, 0.011),
        (170, Check::Clock, false, 0.0),
    ];
    assert_eq!(seen, expected);
}

#[test]
fn statistics_match_those_done_by_hand() {
    // 2 4 4 4 5 5 7 9: mean 5, sum of squares 32, so a deviation of sqrt(32 / 7). The median
    // is 4.5, with distances .5 .5 .5 .5 .5 2.5 2.5 4.5, so a noise of 0.5 * 1.4826.
    let window = [5.0, 2.0, 9.0, 4.0, 4.0, 7.0, 4.0, 5.0];
    let checks = Checks::new()
        .window::<8>()
        .spread(0.0, 2.0)
        .normal(4.0, 0.25)
        .shift(1.0)
        .scale(2.0);
    let warnings = judge(Monitor::<f64, 8>::new("x", checks), window);
    let expected = [Check::Spread, Check::Shift, Check::Scale];
    assert_eq!(events(&warnings), expected.map(|check| (7, check, true)));
    let values = [(32.0_f32 / 7.0).sqrt(), 0.5 / 0.25, 0.5 * 1.4826 / 0.25];
    for ((_, warning), value) in warnings.iter().zip(values) {
        assert!((warning.value - value).abs() < 1e-5, "{warning} {value}");
    }
    // Down is negative, and half the noise counts like double.
    let checks = checks.spread(3.0, 9.0).normal(6.0, 1.5);
    let warnings = judge(Monitor::<f64, 8>::new("x", checks), window);
    let values: Vec<_> = warnings.iter().map(|(_, w)| (w.value, w.limit)).collect();
    assert_eq!(values[0].1, 3.0);
    assert_eq!(warnings.len(), 2);
    assert!((values[1].0 - 0.4942).abs() < 1e-4 && values[1].1 == 0.5);

    // An odd size, whose median is a single reading.
    let checks = Checks::new().window::<9>().normal(0.0, 1.0).shift(1.0);
    let warnings = judge(
        Monitor::<f32, 9>::new("x", checks),
        [1., 2., 3., 4., 5., 6., 7., 8., 90.],
    );
    assert_eq!(warnings[0].1.value, 5.0);
    // More than half of the readings are the same, so it goes by the average distance.
    let checks = Checks::new().window::<8>().normal(0.0, 0.01).scale(2.0);
    let warnings = judge(
        Monitor::<f32, 8>::new("x", checks),
        [1., 1., 1., 1., 1., 1., 1., 5.],
    );
    assert!((warnings[0].1.value - 0.5 * 1.2533 / 0.01).abs() < 1e-2);
}

/// Which checks have warned, of signals with noise 1 that change after 600 readings.
fn found(
    checks: Checks<f32, 64>,
    change: impl Fn(&mut Rng, usize, f32) -> f32,
) -> Vec<(Check, usize)> {
    let mut count = vec![];
    for seed in 1..=100 {
        let mut rng = Rng::new(seed);
        let mut readings = noise(&mut rng, 3_000);
        for (i, value) in readings.iter_mut().enumerate().skip(600) {
            *value = change(&mut rng, i - 600, *value);
        }
        let mut warnings = judge(Monitor::new("x", checks), readings);
        warnings.retain(|(_, w)| w.active);
        for check in [Check::Spread, Check::Shift, Check::Scale] {
            if warnings.iter().any(|(_, w)| w.check == check) {
                match count.iter_mut().find(|(c, _)| *c == check) {
                    Some((_, n)) => *n += 1,
                    None => count.push((check, 1)),
                }
            }
        }
    }
    count
}

#[test]
fn every_kind_of_trouble_has_its_check() {
    const ALL: Checks<f32, 64> = Checks::new()
        .window::<64>()
        .spread(0.5, 2.0)
        .shift(1.0)
        .scale(2.5);
    let often = |found: Vec<(Check, usize)>| {
        // At least 95 of 100, or at most 5 of them.
        let clear = |(_, n): &(Check, usize)| *n >= 95 || *n <= 5;
        assert!(found.iter().all(clear), "{found:?}");
        let found = found.into_iter().filter(|(_, n)| *n >= 95);
        found.map(|(check, _)| check).collect::<Vec<_>>()
    };
    assert_eq!(often(found(ALL, |_, _, v| v)), []);
    // A step. While it passes through the window, the scatter is hardly larger.
    assert_eq!(often(found(ALL, |_, _, v| v + 1.6)), [Check::Shift]);
    // A drift of one noise level per 1000 readings.
    let drift = |_: &mut Rng, i: usize, v: f32| v + i as f32 / 1_000.0;
    assert_eq!(often(found(ALL, drift)), [Check::Shift]);
    assert_eq!(
        often(found(ALL.versus_previous().shift(1.3).scale(3.0), drift)),
        []
    );
    // Four times the noise. The median moves more, too.
    let more = found(ALL.shift(3.0), |_, _, v| v * 4.0);
    assert_eq!(often(more), [Check::Spread, Check::Scale]);
    assert_eq!(
        often(found(ALL, |_, _, v| v / 4.0)),
        [Check::Spread, Check::Scale]
    );
    // Frozen.
    assert_eq!(
        often(found(ALL, |_, _, _| 0.1)),
        [Check::Spread, Check::Scale]
    );
    // One glitch in 30 readings.
    let glitch = |rng: &mut Rng, _: usize, v: f32| {
        if rng.bits().is_multiple_of(30) {
            40.0
        } else {
            v
        }
    };
    assert_eq!(often(found(ALL, glitch)), [Check::Spread]);
    // A signal that moves on purpose. Only the comparison with the window before can stand it.
    let swing = |_: &mut Rng, i: usize, v: f32| v + 5.0 * (i as f32 / 1_000.0).sin();
    assert_eq!(often(found(ALL, swing)), [Check::Shift]);
    assert_eq!(
        often(found(ALL.versus_previous().shift(1.5).scale(3.0), swing)),
        []
    );
}

#[test]
fn a_sudden_step_is_found_without_a_normal_state() {
    let checks = Checks::new().window::<64>().shift(1.3).versus_previous();
    let warned = found(checks, |_, _, v| v + 4.0);
    assert_eq!(warned, [(Check::Shift, 100)]);
    // It ends by itself, because the new state becomes the one before.
    let mut rng = Rng::new(1);
    let readings = noise(&mut rng, 1_200).into_iter().enumerate();
    let readings = readings.map(|(i, v)| if i >= 600 { v + 4.0 } else { v });
    let warnings = judge(Monitor::<f32, 64>::new("x", checks), readings);
    let events = events(&warnings);
    assert_eq!(events.len(), 2, "{events:?}");
    let (begin, end) = (events[0].0, events[1].0);
    assert!((625..=660).contains(&begin) && events[0].2, "{begin}");
    assert!((720..=780).contains(&end) && !events[1].2, "{end}");
}

#[test]
fn a_bad_start_does_not_teach_nonsense() {
    // One of the four windows is off by a lot.
    let mut rng = Rng::new(3);
    let mut readings = noise(&mut rng, 2_000);
    for value in &mut readings[70..120] {
        *value += 100.0;
    }
    let checks = Checks::new().window::<64>().shift(1.2).scale(2.5);
    assert_eq!(
        judge(Monitor::<f32, 64>::new("x", checks), readings.clone()),
        []
    );
    // All of them are, but someone knows better.
    let readings = readings.iter().map(|v| v + 5.0);
    let warnings = judge(
        Monitor::<f32, 64>::new("x", checks.normal(0.0, 1.0)),
        readings,
    );
    assert_eq!(events(&warnings)[0], (63, Check::Shift, true));
}

/// When the warning begins and ends, for a step that lasts 1000 readings.
fn delay<const N: usize>(checks: Checks<f32, N>) -> (usize, usize) {
    let mut rng = Rng::new(5);
    let readings = noise(&mut rng, 4_000).into_iter().enumerate();
    let readings = readings.map(|(i, v)| {
        if (2_000..3_000).contains(&i) {
            v + 20.0
        } else {
            v
        }
    });
    let warnings = judge(Monitor::<f32, N>::new("x", checks), readings);
    let events = events(&warnings);
    assert_eq!(events.len(), 2, "{N}: {events:?}");
    (events[0].0 - 2_000, events[1].0 - 3_000)
}

#[test]
fn the_window_can_have_any_size() {
    const CHECKS: Checks<f32, 64> = Checks::new().window::<64>().shift(4.0);
    // It takes half a window to notice, up to a quarter to look, and one more to calm down.
    let within = |size: usize, (begin, end): (usize, usize)| {
        assert!(
            (size / 2 - 1..=size * 3 / 4 + 1).contains(&begin),
            "{size}: {begin}"
        );
        assert!(
            (size * 5 / 4 - 1..=size * 7 / 4 + 1).contains(&end),
            "{size}: {end}"
        );
    };
    within(64, delay(CHECKS));
    // Changing the size keeps the check.
    within(16, delay(CHECKS.window::<16>()));
    within(33, delay(CHECKS.window::<33>()));
    within(100, delay(CHECKS.window::<100>()));
    within(256, delay(CHECKS.window::<256>()));

    // All the other settings stay as well.
    let checks = Checks::new()
        .range(0.0, 1.0)
        .jump(1.0)
        .finite()
        .interval(ms(1))
        .clock()
        .calm(7)
        .window::<8>()
        .spread(1.0, 2.0)
        .scale(3.0)
        .normal(4.0, 5.0)
        .noise_floor(6.0)
        .shift(7.0);
    let text = format!("{checks:?}");
    assert_eq!(text, format!("{:?}", checks.window::<200>()));
    assert!(
        !text.contains("None") && text.contains("Known(4.0, 5.0)"),
        "{text}"
    );
    for part in [
        "finite: true",
        "clock: true",
        "calm: 7",
        "range: Some((0.0, 1.0))",
    ] {
        assert!(text.contains(part), "{part} in {text}");
    }
}

/// The share of judgements that begin a false warning.
fn false_warnings<const N: usize>(checks: Checks<f32, N>) -> f64 {
    let (mut begins, mut judgements) = (0, 0);
    let mut rng = Rng::new(N as u64);
    for _ in 0..200_000 / N {
        let readings = noise(&mut rng, 14 * N);
        judgements += 40;
        let warnings = judge(Monitor::<f32, N>::new("x", checks), readings);
        begins += warnings.iter().filter(|(_, w)| w.active).count();
    }
    begins as f64 / f64::from(judgements)
}

#[test]
fn the_documented_limits_are_quiet() {
    fn check<const N: usize>(limits: [f32; 4]) {
        let [shift, sudden, scale, change] = limits;
        let checks = Checks::new().window::<N>();
        for (name, checks) in [
            ("shift", checks.shift(shift)),
            ("shift, previous", checks.shift(sudden).versus_previous()),
            ("scale", checks.scale(scale)),
            ("scale, previous", checks.scale(change).versus_previous()),
            ("shift, normal", checks.shift(shift).normal(0.0, 1.0)),
            ("scale, normal", checks.scale(scale).normal(0.0, 1.0)),
        ] {
            let rate = false_warnings(checks);
            assert!(rate < 2e-4, "{N} {name}: {rate}");
        }
        // They are not larger than they have to be.
        let rate = false_warnings(checks.shift(shift * 0.6));
        assert!(rate > 2e-4, "{N}: {rate}");
    }
    check::<16>([1.8, 3.6, 5.0, 6.4]);
    check::<32>([1.1, 1.7, 2.9, 3.4]);
    check::<64>([0.8, 1.1, 2.0, 2.4]);
    check::<128>([0.55, 0.7, 1.6, 1.8]);
}

#[test]
fn coarse_sensors_need_a_noise_floor() {
    // Noise of 0.2 steps, so the reading stands still most of the time.
    let mut rng = Rng::new(8);
    let readings: Vec<i16> = (0..20_000)
        .map(|_| (100.3 + 0.2 * rng.normal()).round() as i16)
        .collect();
    let checks = Checks::new().window::<64>().shift(3.0).scale(3.0);
    let jumpy = judge(Monitor::<i16, 64>::new("x", checks), readings.clone());
    assert_ne!(jumpy, []);
    let checks = checks.noise_floor(0.5);
    assert_eq!(
        judge(Monitor::<i16, 64>::new("x", checks), readings.clone()),
        []
    );
    // It still finds a step of two.
    let step = readings
        .into_iter()
        .enumerate()
        .map(|(i, v)| if i > 5_000 { v + 2 } else { v });
    let warnings = judge(Monitor::<i16, 64>::new("x", checks), step);
    assert_eq!(events(&warnings).len(), 1);

    // Also if the normal state is given, and much too calm.
    let checks = Checks::new().window::<8>().normal(100.0, 0.0).shift(3.0);
    let near = || [101.0; 100];
    assert_eq!(judge(Monitor::<f32, 8>::new("x", checks), near()).len(), 1);
    let checks = checks.noise_floor(0.5);
    assert_eq!(judge(Monitor::<f32, 8>::new("x", checks), near()), []);

    // Without any noise at all, standing still is fine, and every change is one.
    let checks = Checks::new().window::<8>().shift(100.0).scale(100.0);
    let steady = judge(Monitor::<f32, 8>::new("x", checks), [5.0; 200]);
    assert_eq!(steady, []);
    let changed = (0..200).map(|i| if i < 100 { 5.0 } else { 5.1 });
    let warnings = judge(Monitor::<f32, 8>::new("x", checks), changed);
    assert!(
        events(&warnings)
            .iter()
            .any(|(_, check, _)| *check == Check::Shift)
    );

    // Back to the old value, the shift is zero and the noise the usual one.
    let back = (0..300).map(|i| if (100..200).contains(&i) { 6.0 } else { 5.0 });
    let warnings = judge(Monitor::<f32, 8>::new("x", checks), back);
    let last = |check| warnings.iter().rfind(|(_, w)| w.check == check).unwrap().1;
    assert_eq!(
        (last(Check::Shift).active, last(Check::Shift).value),
        (false, 0.0)
    );
    assert_eq!(
        (last(Check::Scale).active, last(Check::Scale).value),
        (false, 1.0)
    );
}

#[test]
fn every_number_is_judged_by_itself() {
    fn one<V: Readings<Numbers = [f32; C]>, const C: usize>(value: V) -> Vec<u8> {
        let warnings = judge(
            Monitor::<V>::new("x", Checks::new().range(0.0, 5.0)),
            [value],
        );
        warnings.iter().map(|(_, w)| w.number).collect()
    }

    struct Motion {
        acceleration: [i16; 2],
        temperature: f32,
    }
    impl Readings for Motion {
        type Numbers = [f32; 3];
        fn numbers(&self) -> [f32; 3] {
            let [x, y] = self.acceleration.map(f32::from);
            [x, y, self.temperature]
        }
    }

    let reading = |y, temperature| Motion {
        acceleration: [1, y],
        temperature,
    };
    let checks = Checks::new().range(0.0, 50.0);
    let readings = [reading(1, 20.0), reading(70, 20.0), reading(71, 60.0)];
    let warnings = judge(Monitor::<Motion>::new("motion", checks), readings);
    let numbers: Vec<_> = warnings
        .iter()
        .map(|(i, w)| (*i, w.number, w.value))
        .collect();
    assert_eq!(numbers, [(1, 1, 70.0), (2, 2, 60.0)]);
    assert_eq!(
        warnings[0].1.to_string(),
        "motion[1]: Range is 70.000, limit 50.000"
    );

    assert_eq!(one(7.0_f32), [0]);
    assert_eq!(one([1.0_f32, 7.0, -1.0]), [1, 2]);
    assert_eq!(one([9_u8, 1]), [0]);
    let value = Uncertain {
        value: 1.0_f32,
        sigma: 99.0,
    };
    assert_eq!(one(value), [0_u8; 0]);
    #[cfg(feature = "nalgebra")]
    assert_eq!(one(nalgebra::Vector3::new(1.0_f32, 2.0, 8.0)), [2]);
    let large = judge(
        Monitor::<u32>::new("x", Checks::new().jump(0.5)),
        [u32::MAX, u32::MAX - 1],
    );
    assert_eq!(large[0].1.value, -1.0);
}

#[derive(Clone, Debug, PartialEq)]
enum Seen {
    Value(f32),
    Warning(Check),
    Safe,
}

#[derive(Clone, Default)]
struct Log(Rc<RefCell<Vec<Seen>>>);

impl Sink<Sample<f32>> for Log {
    async fn put(&mut self, sample: Sample<f32>) {
        self.0.borrow_mut().push(Seen::Value(sample.value));
    }
}

impl Sink<Sample<Warning>> for Log {
    async fn put(&mut self, warning: Sample<Warning>) {
        self.0.borrow_mut().push(Seen::Warning(warning.value.check));
    }
}

impl SafeState for Log {
    async fn make_safe(&mut self) {
        self.0.borrow_mut().push(Seen::Safe);
    }
}

#[test]
fn a_rider_passes_everything_on() {
    let log = Log::default();
    let readings = [1.0, 9.0, 9.5, f32::INFINITY, 1.0];
    let samples = readings
        .iter()
        .enumerate()
        .map(|(i, v)| Sample::new(at(i), *v));
    let checks = Checks::new().range(0.0, 5.0).finite();
    // The logic changes the value, and it is the result that counts.
    let double = ride_fn(|s: Sample<f32>| Some(s.map(|v| v * 2.0)));
    let rider = Rider::new(Replay::new(samples), double, log.clone());
    let rider = rider.watched("x", log.clone(), checks);
    assert!(run_until_stalled(pin!(rider.run())).is_pending());
    let expected = [
        Seen::Value(2.0),
        Seen::Warning(Check::Range),
        Seen::Value(18.0),
        Seen::Value(19.0),
        Seen::Warning(Check::Finite),
        Seen::Value(f32::INFINITY),
        Seen::Value(2.0),
    ];
    assert_eq!(*log.0.borrow(), expected);
}

#[test]
fn a_warning_can_stop_the_device() {
    static WARNINGS: Queue<Sample<Warning>, 4> = Queue::new(Overflow::DropOldest);
    let halt = Halt::<&str, 1>::new();
    let log = Log::default();
    let samples = [1.0, 2.0, 80.0].into_iter().enumerate();
    let samples = samples.map(|(i, v)| Sample::new(at(i), v));
    let drive = Rider::new(Replay::new(samples), Pass, log.clone())
        .watched(
            "heater",
            WARNINGS.tx(),
            Checks::new().range(0.0, 60.0).jump(10.0),
        )
        .guarded_by(&halt);
    let decide = ride_fn(|warning: Sample<Warning>| {
        let warning = warning.value;
        (warning.active && warning.check == Check::Range).then_some("too hot")
    });
    let act = Rider::new(WARNINGS.rx(), decide, &halt);
    let both = embassy_futures::join::join(drive.run(), act.run());
    assert!(run_until_stalled(pin!(both)).is_pending());
    assert_eq!(halt.cause(), Some("too hot"));
    assert_eq!(log.0.borrow().last(), Some(&Seen::Safe));
}

#[test]
fn a_window_of_every_axis_belongs_to_that_axis() {
    // Only the second axis moves.
    let mut rng = Rng::new(4);
    let readings = (0..2_000).map(|i| {
        let mut reading = [(); 3].map(|()| rng.normal());
        if i > 1_000 {
            reading[1] -= 3.0;
        }
        reading
    });
    let checks = Checks::new().window::<64>().shift(1.0).spread(0.1, 5.0);
    let warnings = judge(Monitor::<[f64; 3], 64>::new("x", checks), readings);
    let seen: Vec<_> = warnings
        .iter()
        .map(|(_, w)| (w.check, w.number, w.value < 0.0))
        .collect();
    assert_eq!(seen, [(Check::Shift, 1, true)]);
}

#[test]
fn a_halt_does_not_depend_on_a_queue_with_room() {
    // Many jumps are harmless. A single value out of range is not.
    let decide = |w: Sample<Warning>| {
        let fatal = w.value.active && w.value.check == Check::Range;
        fatal.then_some(w.value.check)
    };
    let checks = Checks::new().jump(1.0).range(-10.0, 10.0).calm(1);
    let readings = [0.0_f32, 50.0, 0.0, 0.0, 5.0, 5.0, 0.0, 0.0];
    let readings: Vec<_> = readings
        .into_iter()
        .enumerate()
        .map(|(i, v)| Sample::new(at(i), v))
        .collect();

    // The harmless ones push out the one that matters before anybody has read it.
    let warnings = Queue::<Sample<Warning>, 2>::new(Overflow::DropOldest);
    let halt = Halt::<Check, 1>::new();
    let mut seen = vec![];
    let rider = Rider::new(Replay::new(readings.clone()), Pass, Collect(&mut seen));
    let rider = rider.watched("x", warnings.tx(), checks);
    let _ = run_until_stalled(pin!(rider.run()));
    let act = Rider::new(warnings.rx(), ride_fn(decide), &halt);
    let _ = run_until_stalled(pin!(act.run()));
    assert_eq!((warnings.lost(), halt.cause()), (6, None));

    // With the decision in front of the queue, that cannot happen.
    let mut seen = vec![];
    let see = |s: Sample<f32>| Some((s.value, halt.cause().is_some()));
    let see = ride_fn(see).put_into(Collect(&mut seen));
    let rider = Rider::new(Replay::new(readings), Pass, see).watched(
        "x",
        (ride_fn(decide).put_into(&halt), warnings.tx()),
        checks,
    );
    let _ = run_until_stalled(pin!(rider.run()));
    assert_eq!(halt.cause(), Some(Check::Range));
    // It was tripped before the bad reading went anywhere.
    assert_eq!(seen[..2], [(0.0, false), (50.0, true)]);
}

#[test]
fn nonsense_is_refused() {
    let refuse = |name: &'static str, checks: Checks<f32, 8>| {
        let result = std::panic::catch_unwind(|| Monitor::<f32, 8>::new(name, checks));
        *result.expect_err(name).downcast::<&str>().unwrap()
    };
    let checks = Checks::new().window::<8>();
    let long = "a name that is far too long";
    let texts = [
        refuse("range", checks.range(1.0, 0.0)),
        refuse("range of nothing", checks.range(f32::NAN, 0.0)),
        refuse("spread", checks.spread(1.0, 0.0)),
        refuse("jump", checks.jump(-1.0)),
        refuse("shift", checks.shift(0.0)),
        refuse("scale", checks.scale(1.0)),
        refuse("floor", checks.noise_floor(-1.0)),
        refuse("normal", checks.normal(f32::NAN, 1.0)),
    ];
    assert!(
        texts[0].contains("range") && texts[5].contains("above 1"),
        "{texts:?}"
    );
    assert!(std::panic::catch_unwind(|| Monitor::<f32>::new(long, Checks::new())).is_err());
}

#[test]
#[cfg(feature = "stream")]
fn warnings_reach_a_computer() {
    use embedded_io_async::{ErrorType, Write};
    use surf::link::{Link, Receiver};

    struct Wire<'a>(&'a mut Vec<u8>);
    impl ErrorType for Wire<'_> {
        type Error = std::convert::Infallible;
    }
    impl Write for Wire<'_> {
        async fn write(&mut self, bytes: &[u8]) -> Result<usize, Self::Error> {
            self.0.extend(bytes);
            Ok(bytes.len())
        }
        async fn flush(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    surf::messages! { API: Api { warnings: Stream<Warning> } }

    let link = Link::<4_096>::new(1);
    let mut wire: Vec<u8> = vec![];
    let samples = [1.0_f32, 9.0].into_iter().enumerate();
    let samples = samples.map(|(i, v)| Sample::new(at(i), v));
    let mut kept = vec![];
    let rider = Rider::new(Replay::new(samples), Pass, Collect(&mut kept));
    let rider = rider.watched(
        "température",
        link.tx(API.warnings),
        Checks::new().range(0.0, 5.0),
    );
    let _ = run_until_stalled(pin!(rider.run()));
    let _ = run_until_stalled(pin!(link.run(Wire(&mut wire))));
    let mut warnings = vec![];
    Receiver::new().feed(&wire, |event| warnings.extend(API.warnings.read(&event)));
    let [warning] = &warnings[..] else {
        panic!("{warnings:?}")
    };
    assert_eq!(&*warning.value.source, "température");
    assert_eq!((warning.at, warning.value.value), (1.01, 9.0));
}
