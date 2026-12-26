//! What Surf does with the riders: record and replay them exactly, and count what they drop.

use std::fmt::Debug;

use embassy_time::{Duration, Instant};
use motion::{
    Calibrate, Compensate, Leveler, Start,
    attitude::{AttitudeFilter, Noise},
    imu::{Calibration, Calibrator, GRAVITY, Imu, Side},
};
use surf::{
    Counter, Either, Ride, Sample,
    black_box::{BlackBox, Memory, Recording},
    control::Timed,
    nalgebra::Vector3,
    postcard,
    serde::{Serialize, de::DeserializeOwned},
    stress::Rng,
};

fn image<const BYTES: usize, const RECORD: usize>(black_box: &BlackBox<BYTES, RECORD>) -> Vec<u8> {
    let mut image = black_box.image().expect("frozen");
    let mut bytes = vec![0; image.size()];
    assert_eq!(image.read(&mut bytes), bytes.len());
    assert_eq!(image.read(&mut [0; 9]), 0);
    bytes
}

/// Runs logic with a recorder that keeps only the end, and checks that the replay repeats the
/// last outputs exactly. Returns the replay, and what the logic does without its memory.
fn replays_exactly<In, L>(make: impl Fn() -> L, input: &[In])
where
    In: Clone + Serialize + DeserializeOwned,
    L: Ride<In> + Memory,
    L::Out: Debug,
{
    let black_box = BlackBox::<4_096, 1_024>::new(1);
    let mut device = black_box.record(3, 20, make());
    let outputs: Vec<_> = input.iter().map(|item| device.ride(item.clone())).collect();
    black_box.freeze();
    let bytes = image(&black_box);
    let recording = Recording::parse(&bytes).unwrap();
    assert_eq!((recording.lost(), recording.from_start()), (0, false));

    let replayed = recording.replay::<In, _>(3, make()).unwrap();
    assert_eq!(replayed.mismatches, 0);
    let used = recording.items::<In>(3).count() - replayed.skipped;
    assert!(used > 20, "only {used}");
    // `Debug` prints floats so that they can be read back exactly, and it can print NaN.
    let last: Vec<_> = outputs[outputs.len() - used..].iter().flatten().collect();
    assert_eq!(format!("{:?}", replayed.outputs), format!("{last:?}"));
    assert!(!last.is_empty());
}

fn signal(n: u64) -> Vec<Sample<f32>> {
    let mut rng = Rng::new(n);
    let mut at = 0;
    let sample = |i| {
        at += 5_000 + rng.bits() % 10_000;
        let value = (i as f32 / 40.0).sin() + 0.1 * rng.normal() as f32;
        Sample::new(Instant::from_micros(at), value).give_or_take(Duration::from_micros(at % 7))
    };
    (0..n).map(sample).collect()
}

#[test]
fn the_attitude_filter_replays_exactly() {
    let input = signal(3_000).into_iter();
    let input: Vec<_> = input
        .map(|s| s.map(|v| Imu::from_dps_and_g([90.0 * v, 20.0, -v], [0.2, v, 0.9])))
        .collect();
    replays_exactly(|| Timed::new(AttitudeFilter::new(Noise::default())), &input);
}

#[test]
fn a_calibration_replays_exactly() {
    let start = Sample::new(Instant::from_micros(0), Start);
    // About five seconds on each side, with a jerk in between. The recording ends just after the
    // sixth one is taken.
    let readings = signal(3_000).into_iter().enumerate().map(|(i, s)| {
        let side = Side::ALL[(i / 480).min(5)];
        let up = side.up::<f32>().into();
        let turn = if i % 480 < 5 { 90.0 } else { 0.01 * s.value };
        Either::First(s.map(|_| Imu::from_dps_and_g([turn, 0.5, 0.0], up)))
    });
    let input: Vec<_> = std::iter::once(Either::Second(start))
        .chain(readings.take(2_530))
        .collect();
    replays_exactly(|| Calibrate::new(Calibrator::<f32>::new()), &input);

    // A new calibration in the middle of the readings, which only the memory knows later.
    let new = Calibration {
        gyro_offset: [0.1, 0.0, -0.1].into(),
        ..Calibration::none()
    };
    let input: Vec<_> = signal(3_000)
        .into_iter()
        .enumerate()
        .map(|(i, s)| {
            if i == 1_500 {
                Either::Second(s.map(|_| new))
            } else {
                Either::First(s.map(|v| Imu::from_dps_and_g([v, 1.0, 0.0], [0.1, v, 0.9])))
            }
        })
        .collect();
    replays_exactly(|| Compensate::new(Calibration::none()), &input);
    replays_exactly(
        || Leveler::new(Timed::new(AttitudeFilter::new(Noise::default()))),
        &input,
    );
}

/// Old recordings have to stay readable, so the layout of what logic remembers must not change. These
/// readings give numbers without rounding.
#[test]
fn the_memory_of_motion_sensor_logic_has_a_fixed_layout() {
    let floats = |bytes: &mut Vec<u8>, numbers: &[f32]| {
        for number in numbers {
            bytes.extend(number.to_le_bytes());
        }
    };
    let reading = Imu {
        gyro: Vector3::new(0.25_f32, 0.0, -0.5),
        accel: Vector3::new(0.0, 0.0, 9.806_65),
    };
    let numbers = [0.25, 0.0, -0.5, 0.0, 0.0, 9.806_65];
    let at = |micros| Instant::from_micros(micros);

    // Lying flat, with exact figures for the noise.
    let noise = Noise {
        gyro: 0.0,
        drift: 0.0,
        accel: 0.0,
        arm: 0.0,
        rest: 0.0,
    };
    let mut filter =
        Timed::new(AttitudeFilter::new(noise).with_bias(Vector3::new(1.0, 2.0, 3.0), 0.5));
    let _: Option<Sample<_>> = filter.ride(Sample::new(at(300), reading));
    let mut expected = vec![1]; // it knows something
    floats(&mut expected, &[0.0, 0.0, 0.0, 1.0]); // the orientation: x, y, z, w
    floats(&mut expected, &[1.0, 2.0, 3.0]); // the bias
    for size in [0.25, 0.5] {
        // The covariance, and its square root. Only the bias is uncertain.
        for i in 0..36 {
            let bias = [21, 28, 35].contains(&i);
            floats(&mut expected, &[if bias { size } else { 0.0 }]);
        }
    }
    floats(&mut expected, &numbers[..3]); // the gyroscope
    floats(&mut expected, &[0.0; 3]); // how it changes
    floats(&mut expected, &[0.0; 9]); // what was read since the last correction
    expected.extend([0, 1]); // at rest for 0 µs, with 1 reading
    floats(&mut expected, &numbers);
    expected.extend([0, 1]); // the first sensor was accepted
    floats(&mut expected, &[0.0; 2]); // without any surprise
    expected.push(0); // because there was nothing to compare
    expected.extend([1, 0xAC, 0x02]); // the last reading was at 300 µs, in groups of 7 bits
    expected.push(0); // late readings
    assert_eq!(postcard::to_allocvec(&filter.state()).unwrap(), expected);

    let mut calibrator = Calibrate::new(Calibrator::<f32>::new());
    calibrator.ride(Either::Second(Sample::new(at(300), Start)));
    calibrator.ride(Either::First(Sample::new(at(500), reading)));
    calibrator.ride(Either::First(Sample::new(at(1_000), reading)));
    let mut expected = vec![1, 0xBC, 0x05]; // it has been running for 700 µs
    expected.extend([1, 0xF4, 0x03, 2]); // at rest for 500 µs, with 2 readings
    floats(&mut expected, &numbers);
    expected.extend([0; 7]); // no position yet, and none of the six sides
    expected.extend([1, 0xE8, 0x07]); // the last reading was at 1000 µs
    expected.push(0); // late readings
    assert_eq!(
        postcard::to_allocvec(&calibrator.state()).unwrap(),
        expected
    );
}

#[test]
fn the_attitude_filter_counts_useless_readings() {
    static DROPPED: Counter = Counter::new();
    let mut filter = Leveler::new(
        Timed::new(AttitudeFilter::<f32>::new(Noise::default())).count_dropped(&DROPPED),
    );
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
