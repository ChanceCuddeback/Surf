//! The black box: exact replay, damaged recordings, and flash that loses power.
#![cfg(all(feature = "std", feature = "black-box"))]

use std::{collections::VecDeque, fmt::Debug};

use embassy_time::{Duration, Instant};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use surf::{
    Ride, RideExt, Sample, Wake,
    black_box::{BlackBox, Memory, ParseError, Recording, ReplayError, Replayed},
    clock::{ClockSpec, Stamped, Synced},
    ops::{Decimate, Latency, LowPass, Rate, RollingMean, RollingStats, Threshold, Windowed},
    ride_fn,
    stress::Rng,
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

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
fn every_kind_of_logic_replays_exactly() {
    let input = signal(3_000);
    replays_exactly(RollingMean::<f32, 16>::new, &input);
    replays_exactly(RollingStats::<f32, 16>::new, &input);
    replays_exactly(|| LowPass::new(ms(5_000)), &input);
    replays_exactly(Rate::new, &input);
    replays_exactly(|| Decimate::new(7), &input);
    replays_exactly(|| Latency::new(ms(1)), &input);
    replays_exactly(
        || {
            let positive = ride_fn(|s: Sample<f32>| (s.value > 0.0).then_some(s));
            LowPass::new(ms(300))
                .then(positive)
                .then(Threshold::new(0.2, 0.6))
        },
        &input,
    );
    replays_exactly(
        || Windowed::new(|w: &Wake<f32, 9>| Some(w.latest()?.value - w.oldest()?.value)),
        &input,
    );
}

#[test]
fn clock_sync_replays_exactly() {
    let mut rng = Rng::new(4);
    let mut now = 0.0;
    let stamped = |_| {
        now += 2_000.0 + 1_000.0 * rng.uniform();
        Stamped {
            ticks: (now * 0.040_01) as u64 % (1 << 24),
            received: Instant::from_micros((now + 8_000.0 * rng.uniform()) as u64),
            value: rng.normal(),
        }
    };
    let input: Vec<_> = (0..3_000).map(stamped).collect();
    let spec = ClockSpec::new(40_000, 24, 1_000).with_wander(100);
    replays_exactly(|| Synced::new(spec, ms(0)..=ms(9), ms(5)), &input);
}

#[cfg(feature = "nalgebra")]
#[test]
fn filters_and_health_replay_exactly() {
    use surf::{
        Either,
        health::Health,
        kalman::{Estimate, Kalman, LinearMotion, ScalarSensor},
        nalgebra::{Matrix2, RowVector2, Vector2},
    };

    let filter = || {
        let sensors = (
            ScalarSensor::new(RowVector2::new(1.0_f32, 0.0), 0.1),
            ScalarSensor::new(RowVector2::new(0.0, 1.0), 0.5),
        );
        let start = Estimate::new(Vector2::zeros(), Matrix2::identity() * 10.0);
        Kalman::new(LinearMotion::constant_velocity(1.0), sensors, start).with_gate(3.0)
    };
    let either = |(i, s): (usize, Sample<f32>)| {
        s.map(|v| {
            if i % 3 == 0 {
                Either::Second(v)
            } else {
                Either::First(v)
            }
        })
    };
    let input: Vec<_> = signal(3_000).into_iter().enumerate().map(either).collect();
    replays_exactly(filter, &input);
    replays_exactly(|| filter().then(Health::<f32, 2>::new(50, 3.0)), &input);
}

#[cfg(feature = "nalgebra")]
#[test]
fn controllers_replay_exactly() {
    use surf::{
        control::Timed,
        kalman::{Actuated, Estimate, LinearMotion, ScalarSensor},
        nalgebra::{Matrix2, RowVector2, Vector2},
        skeg::{
            feedback::{Lqg, StateFeedback},
            kalman::Kalman,
            pid::{Gains, Pid, Tracking},
            seek::{ExtremumSeeker, Wiggle},
        },
    };

    let pid = || {
        let gains = Gains {
            proportional: 2.0_f32,
            integral: 0.5,
            derivative: 0.1,
        };
        Timed::new(Pid::new(gains, -20.0, 20.0).with_smoothing(0.02))
    };
    let tracking = |s: Sample<f32>| {
        s.map(|measured| Tracking {
            target: 1.0,
            measured,
        })
    };
    let input: Vec<_> = signal(3_000).into_iter().map(tracking).collect();
    replays_exactly(pid, &input);

    let lqg = || {
        let motion = LinearMotion::constant_velocity(1.0_f32);
        let filter = Kalman::new(
            Actuated::new(motion, Vector2::new(0.0, 2.0)),
            ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.1),
            Estimate::new(Vector2::zeros(), Matrix2::identity()),
        );
        let feedback = StateFeedback::new(RowVector2::new(3.0, 2.0)).with_limit(5.0);
        Timed::new(Lqg::new(filter, feedback))
    };
    replays_exactly(lqg, &signal(3_000));

    let wiggle = Wiggle {
        amplitude: 0.1_f32,
        hertz: 5.0,
    };
    let seeker = || Timed::new(ExtremumSeeker::new(wiggle, 1.0, -5.0, 5.0));
    replays_exactly(seeker, &signal(3_000));
}

#[cfg(feature = "nalgebra")]
#[test]
fn the_attitude_filter_replays_exactly() {
    use surf::{
        attitude::{AttitudeFilter, Noise},
        imu::Imu,
    };

    let input = signal(3_000).into_iter();
    let input: Vec<_> = input
        .map(|s| s.map(|v| Imu::from_dps_and_g([90.0 * v, 20.0, -v], [0.2, v, 0.9])))
        .collect();
    replays_exactly(|| AttitudeFilter::new(Noise::default()), &input);
}

#[cfg(feature = "nalgebra")]
#[test]
fn a_calibration_replays_exactly() {
    use surf::{
        Either,
        attitude::{AttitudeFilter, Noise},
        imu::{Calibration, Calibrator, Compensate, Imu, Side, Start},
    };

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
    replays_exactly(Calibrator::<f32>::new, &input);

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
    replays_exactly(|| AttitudeFilter::new(Noise::default()), &input);
}

/// Old recordings have to stay readable, so the layout of what logic remembers must not change. These
/// readings give numbers without rounding.
#[cfg(feature = "nalgebra")]
#[test]
fn the_memory_of_motion_sensor_logic_has_a_fixed_layout() {
    use surf::{
        Either,
        attitude::{AttitudeFilter, Noise},
        imu::{Calibrator, Imu, Start},
        nalgebra::Vector3,
    };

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
    };
    let mut filter = AttitudeFilter::new(noise).with_bias(Vector3::new(1.0, 2.0, 3.0), 0.5);
    let _: Option<Sample<_>> = filter.ride(Sample::new(at(300), reading));
    let mut expected = vec![1]; // it knows something
    expected.extend([0xAC, 0x02]); // 300 µs, in groups of 7 bits
    floats(&mut expected, &[0.0, 0.0, 0.0, 1.0]); // the orientation: x, y, z, w
    floats(&mut expected, &[1.0, 2.0, 3.0]); // the bias
    for i in 0..36 {
        // The covariance. Only the bias is uncertain.
        let bias = [21, 28, 35].contains(&i);
        floats(&mut expected, &[if bias { 0.25 } else { 0.0 }]);
    }
    floats(&mut expected, &numbers[..3]); // the gyroscope
    floats(&mut expected, &[0.0; 3]); // how it changes
    expected.extend([0xAC, 0x02, 0xAC, 0x02, 1]); // at rest since, until, readings
    floats(&mut expected, &numbers);
    expected.push(0); // late readings
    assert_eq!(postcard::to_allocvec(&filter.state()).unwrap(), expected);

    let mut calibrator = Calibrator::<f32>::new();
    calibrator.ride(Either::Second(Sample::new(at(300), Start)));
    calibrator.ride(Either::First(Sample::new(at(500), reading)));
    calibrator.ride(Either::First(Sample::new(at(1_000), reading)));
    let mut expected = vec![1, 0xAC, 0x02]; // it is running since 300 µs
    expected.extend([1, 0xF4, 0x03, 0xE8, 0x07, 2]); // at rest from 500 to 1000 µs, with 2 readings
    floats(&mut expected, &numbers);
    expected.extend([0; 7]); // no position yet, and none of the six sides
    assert_eq!(
        postcard::to_allocvec(&calibrator.state()).unwrap(),
        expected
    );
}

#[test]
fn without_its_memory_a_filter_would_not_repeat_itself() {
    // The reason for checkpoints. The same inputs, but starting from nothing.
    let input = signal(1_000);
    let black_box = BlackBox::<2_048>::new(0);
    let mut device = black_box.record(0, 10, LowPass::new(ms(5_000)));
    let outputs: Vec<_> = input.iter().filter_map(|s| device.ride(*s)).collect();
    black_box.freeze();
    let bytes = image(&black_box);
    let recording = Recording::parse(&bytes).unwrap();
    let kept: Vec<Sample<f32>> = recording.items(0).collect();
    let mut fresh = LowPass::new(ms(5_000));
    let naive = kept.iter().filter_map(|s| fresh.ride(*s)).last().unwrap();
    assert!((naive.value - outputs.last().unwrap().value).abs() > 0.01);
}

#[test]
fn after_a_restart_it_can_be_replayed_at_once() {
    let black_box = BlackBox::<4_096>::new(1);
    let filter = || LowPass::<f32>::new(ms(50));
    let mut device = black_box.record(0, 100, filter());
    let input = signal(200);
    for sample in &input[..10] {
        device.ride(*sample);
    }
    black_box.freeze();
    // Ridden while frozen, so the memory changes without a trace.
    device.ride(input[10]);
    black_box.restart();
    let outputs: Vec<_> = input[11..60]
        .iter()
        .filter_map(|s| device.ride(*s))
        .collect();
    black_box.freeze();
    let bytes = image(&black_box);
    let recording = Recording::parse(&bytes).unwrap();
    let replayed = recording.replay::<Sample<f32>, _>(0, filter()).unwrap();
    assert_eq!((replayed.skipped, replayed.mismatches), (0, 0));
    assert_eq!(replayed.outputs, outputs);
}

#[test]
fn a_different_program_is_noticed() {
    let black_box = BlackBox::<2_048>::new(42);
    let mut device = black_box.record(0, 10, LowPass::new(ms(100)));
    for s in signal(200) {
        device.ride(s);
    }
    black_box.freeze();
    let bytes = image(&black_box);
    let recording = Recording::parse(&bytes).unwrap();
    assert_eq!(recording.version(), 42);
    let replay = |tau| {
        recording
            .replay::<Sample<f32>, _>(0, LowPass::new(tau))
            .unwrap()
    };
    assert_eq!(replay(ms(100)).mismatches, 0);
    assert!(replay(ms(101)).mismatches > 5);

    let wrong = recording.replay::<(u8, u8), _>(0, ride_fn(|n: (u8, u8)| Some(n)));
    assert_eq!(wrong.unwrap_err(), ReplayError::WrongType);
    let empty = recording.replay::<Sample<f32>, _>(1, LowPass::new(ms(100)));
    assert_eq!(empty.unwrap_err(), ReplayError::NoCheckpoint);
}

/// Sums up lengths. Long inputs do not fit into a record.
#[derive(Default)]
struct Total(u64);

impl Ride<Vec<u8>> for Total {
    type Out = u64;

    fn ride(&mut self, input: Vec<u8>) -> Option<u64> {
        self.0 += input.len() as u64;
        Some(self.0)
    }
}

impl Memory for Total {
    type State = u64;

    fn state(&self) -> u64 {
        self.0
    }

    fn restore(&mut self, state: u64) {
        self.0 = state;
    }
}

#[test]
fn a_record_that_does_not_fit_is_counted_and_the_replay_recovers() {
    let black_box = BlackBox::<4_096, 64>::new(0);
    let mut device = black_box.record(0, 1_000, Total::default());
    let sizes = [3, 5, 100, 7, 2];
    let outputs: Vec<_> = sizes
        .iter()
        .filter_map(|n| device.ride(vec![0; *n]))
        .collect();
    assert_eq!(outputs, [3, 8, 108, 115, 117]);
    assert_eq!(black_box.lost(), 1);
    black_box.freeze();
    let bytes = image(&black_box);
    let recording = Recording::parse(&bytes).unwrap();
    assert_eq!((recording.lost(), recording.from_start()), (1, true));
    // The third one is missing, the ones after it are right, and the gap is noticed.
    let expected = Replayed {
        outputs: vec![3, 8, 115, 117],
        skipped: 0,
        mismatches: 1,
    };
    assert_eq!(recording.replay(0, Total::default()).unwrap(), expected);
}

#[test]
fn it_always_holds_the_latest_records_that_fit() {
    // Compared with a simple model, for many sizes of record.
    for seed in 0..200 {
        let mut rng = Rng::new(seed);
        let black_box = BlackBox::<300, 100>::new(0);
        let mut model: VecDeque<(u8, Vec<u8>)> = VecDeque::new();
        let mut evicted = false;
        for i in 0..rng.bits() % 200 {
            let channel = (rng.bits() % 3) as u8;
            let value = vec![i as u8; (rng.bits() % 90) as usize];
            assert!(black_box.note(channel, &value));
            model.push_back((channel, value));
            // Three bytes for the frame, one for the length of the `Vec`.
            while model.iter().map(|(_, v)| v.len() + 4).sum::<usize>() > 300 {
                model.pop_front();
                evicted = true;
            }
        }
        black_box.freeze();
        assert!(!black_box.note(0, &1_u8), "frozen");
        let bytes = image(&black_box);
        let recording = Recording::parse(&bytes).unwrap();
        assert_eq!(
            (recording.lost(), recording.from_start()),
            (0, !evicted),
            "seed {seed}"
        );
        for channel in 0..3 {
            let expected = model
                .iter()
                .filter(|(c, _)| *c == channel)
                .map(|(_, v)| v.clone());
            let items = recording.items::<Vec<u8>>(channel);
            assert!(items.eq(expected), "seed {seed}");
        }
    }
}

fn small_recording() -> Vec<u8> {
    let black_box = BlackBox::<512>::new(0x0102_0304);
    black_box.note(1, &0xAB_u8);
    black_box.note(2, &Sample::new(Instant::from_ticks(300), 1.5_f32));
    black_box.freeze();
    image(&black_box)
}

#[test]
fn the_format_stays_the_same() {
    // Recordings from devices in the field must stay readable. If this fails, raise `FORMAT`.
    let expected = [
        &b"SURF\x01\x01"[..],                      // format 1, from the start
        &[4, 3, 2, 1],                             // version
        &[0x40, 0x42, 0x0F, 0, 0, 0, 0, 0],        // one million ticks per second
        &[0, 0, 0, 0, 14, 0, 0, 0],                // nothing lost, 14 bytes
        &[1, 2, 0, 0xAB],                          // channel 1, one byte
        &[2, 14, 0, 0xAC, 2, 0, 0, 0, 0xC0, 0x3F], // channel 2, seven bytes
    ];
    let bytes = small_recording();
    assert_eq!(bytes[..bytes.len() - 4], expected.concat());
    assert_eq!(bytes.len(), 26 + 14 + 4);
}

#[test]
fn any_damage_is_noticed() {
    let good = small_recording();
    assert!(Recording::parse(&good).is_ok());
    for i in 0..good.len() {
        for bit in 0..8 {
            let mut bad = good.clone();
            bad[i] ^= 1 << bit;
            assert!(Recording::parse(&bad).is_err(), "byte {i}, bit {bit}");
        }
        assert!(Recording::parse(&good[..i]).is_err(), "cut off after {i}");
    }
    let mut longer = good.clone();
    longer.extend([0xFF; 20]);
    assert!(
        Recording::parse(&longer).is_ok(),
        "erased flash after the end is fine"
    );
    assert_eq!(
        Recording::parse(b"hello").unwrap_err(),
        ParseError::NotARecording
    );
    let mut newer = good;
    newer[4] = 9;
    assert_eq!(
        Recording::parse(&newer).unwrap_err(),
        ParseError::UnknownFormat(9)
    );
}

#[test]
fn it_can_be_read_in_pieces_and_restarted() {
    let black_box = BlackBox::<200, 64>::new(0);
    assert!(black_box.image().is_none(), "still running");
    for i in 0..100_u32 {
        black_box.note(0, &i);
    }
    black_box.freeze();
    let whole = image(&black_box);
    for size in 1..40 {
        let mut image = black_box.image().unwrap();
        let (mut bytes, mut piece): (Vec<u8>, _) = (vec![], vec![0; size]);
        loop {
            let n = image.read(&mut piece);
            if n == 0 {
                break;
            }
            bytes.extend(&piece[..n]);
        }
        assert_eq!(bytes, whole, "in pieces of {size}");
    }
    black_box.restart();
    assert!(black_box.note(0, &7_u32));
    black_box.freeze();
    let bytes = image(&black_box);
    let recording = Recording::parse(&bytes).unwrap();
    assert!(recording.from_start());
    assert!(recording.items::<u32>(0).eq([7]));
}

#[test]
fn a_sample_takes_about_as_much_as_the_docs_say() {
    let black_box = BlackBox::<65_536>::new(0);
    // An hour after the start, 1 000 samples.
    let start = Instant::from_secs(3_600);
    for i in 0..1_000_u32 {
        black_box.note(0, &Sample::new(start + ms(i.into()), 0.1 * i as f32));
    }
    black_box.freeze();
    let each = (image(&black_box).len() - 30) as f64 / 1_000.0;
    assert!((12.5..=13.5).contains(&each), "{each}");
}

#[test]
fn own_types_and_outputs_can_be_noted() {
    #[derive(Debug, PartialEq, Serialize, Deserialize)]
    enum Fault {
        TooHot { degrees: f32 },
    }
    let black_box = BlackBox::<512>::new(0);
    black_box.note(9, &Fault::TooHot { degrees: 99.5 });
    {
        use std::pin::pin;
        use surf::{
            Pass, Rider,
            replay::{Replay, run_until_stalled},
        };
        let rider = Rider::new(Replay::new([1_u32, 2]), Pass, black_box.tx(1));
        assert!(run_until_stalled(pin!(rider.run())).is_pending());
    }
    black_box.freeze();
    let bytes = image(&black_box);
    let recording = Recording::parse(&bytes).unwrap();
    assert!(
        recording
            .items::<Fault>(9)
            .eq([Fault::TooHot { degrees: 99.5 }])
    );
    assert!(recording.items::<u32>(1).eq([1, 2]));
}

#[cfg(feature = "flash")]
mod flash {
    use std::{
        pin::pin,
        task::{Context, Poll, Waker},
    };

    use embedded_storage_async::nor_flash::{
        ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
    };
    use surf::flash::{FlashError, Saved, Shelf};

    use super::*;

    const PAGE: usize = 1_024;

    /// NOR flash: erasing sets all bits of a page, and writing can only clear them. The power
    /// fails after `power` more operations, in the middle of the next one.
    #[derive(Clone)]
    struct Chip {
        bytes: Vec<u8>,
        power: usize,
    }

    #[derive(Debug, PartialEq)]
    struct Failed;

    impl NorFlashError for Failed {
        fn kind(&self) -> NorFlashErrorKind {
            NorFlashErrorKind::Other
        }
    }

    impl Chip {
        fn new(pages: usize) -> Self {
            Self {
                bytes: vec![0xFF; pages * PAGE],
                power: usize::MAX,
            }
        }

        /// Uses up power. Returns whether there was enough.
        const fn spend(&mut self) -> bool {
            let on = self.power > 0;
            self.power = self.power.saturating_sub(1);
            on
        }
    }

    impl ErrorType for Chip {
        type Error = Failed;
    }

    impl ReadNorFlash for Chip {
        const READ_SIZE: usize = 4;

        async fn read(&mut self, offset: u32, to: &mut [u8]) -> Result<(), Failed> {
            if self.power == 0 {
                return Err(Failed);
            }
            assert!(
                offset.is_multiple_of(4) && to.len().is_multiple_of(4),
                "unaligned read"
            );
            to.copy_from_slice(&self.bytes[offset as usize..][..to.len()]);
            Ok(())
        }

        fn capacity(&self) -> usize {
            self.bytes.len()
        }
    }

    impl NorFlash for Chip {
        const WRITE_SIZE: usize = 4;
        const ERASE_SIZE: usize = PAGE;

        async fn erase(&mut self, from: u32, to: u32) -> Result<(), Failed> {
            for page in self.bytes[from as usize..to as usize].chunks_mut(PAGE) {
                let on = self.power > 0;
                self.power = self.power.saturating_sub(1);
                if !on {
                    // Only a part of the page got erased.
                    page[..PAGE / 3].fill(0xFF);
                    return Err(Failed);
                }
                page.fill(0xFF);
            }
            Ok(())
        }

        async fn write(&mut self, offset: u32, from: &[u8]) -> Result<(), Failed> {
            assert!(
                offset.is_multiple_of(4) && from.len().is_multiple_of(4),
                "unaligned write"
            );
            for (i, word) in from.chunks(4).enumerate() {
                let on = self.spend();
                let at = offset as usize + i * 4;
                // The last word before the power fails gets only half its bytes.
                let written = if on { 4 } else { 2 };
                for (cell, new) in self.bytes[at..at + written].iter_mut().zip(word) {
                    *cell &= new;
                }
                if !on {
                    return Err(Failed);
                }
            }
            Ok(())
        }
    }

    fn block_on<F: Future>(future: F) -> F::Output {
        match pin!(future).poll(&mut Context::from_waker(Waker::noop())) {
            Poll::Ready(out) => out,
            Poll::Pending => panic!("the simulated chip never waits"),
        }
    }

    const fn shelf(chip: Chip) -> Shelf<Chip, 128> {
        let end = chip.bytes.len() as u32;
        Shelf::new(chip, 0..end)
    }

    /// A recording that can be told apart by its version.
    fn recorded(version: u32) -> BlackBox<1_650, 64> {
        let black_box = BlackBox::new(version);
        for i in 0..400_u32 {
            black_box.note(0, &(version, i));
        }
        black_box.freeze();
        black_box
    }

    fn load(shelf: &mut Shelf<Chip, 128>, saved: Saved) -> Vec<u8> {
        let mut bytes = vec![];
        block_on(shelf.read(saved.id, async |piece| bytes.extend(piece))).unwrap();
        assert_eq!(bytes.len(), saved.size);
        bytes
    }

    fn list(shelf: &mut Shelf<Chip, 128>) -> Vec<Saved> {
        let mut all = vec![];
        block_on(shelf.list(|saved| all.push(saved))).unwrap();
        all
    }

    #[test]
    fn recordings_survive_a_reset() {
        let mut shelf = shelf(Chip::new(8));
        assert_eq!(block_on(shelf.newest()), Ok(None));
        for version in 0..50 {
            let black_box = recorded(version);
            assert_eq!(
                block_on(shelf.save(black_box.image().unwrap())),
                Ok(version)
            );
            shelf = self::shelf(shelf.release());

            let all = list(&mut shelf);
            assert!(all.len() >= 2.min(version as usize + 1), "{all:?}");
            for saved in all {
                let bytes = load(&mut shelf, saved);
                assert_eq!(bytes, image(&recorded(saved.id)));
                assert_eq!(Recording::parse(&bytes).unwrap().version(), saved.id);
            }
            assert_eq!(block_on(shelf.newest()).unwrap().unwrap().id, version);
        }
        block_on(shelf.erase()).unwrap();
        assert_eq!(block_on(shelf.newest()), Ok(None));
    }

    #[test]
    fn a_power_cut_at_any_moment_never_harms_the_recording_before() {
        let mut cuts = 0;
        // Start from many states, so that pages get erased at different points.
        let mut chip = Chip::new(6);
        for version in 0..12 {
            let black_box = recorded(version);
            for power in 0.. {
                let mut broken = chip.clone();
                broken.power = power;
                let mut shelf = shelf(broken);
                let finished = block_on(shelf.save(black_box.image().unwrap())).is_ok();
                let mut after = shelf.release();
                after.power = usize::MAX;

                let mut shelf = self::shelf(after);
                let newest = block_on(shelf.newest()).unwrap();
                if finished {
                    assert_eq!(newest.unwrap().id, version);
                    break;
                }
                cuts += 1;
                // The new one may be complete if only the very last step was missing.
                let id = newest.map(|saved| saved.id);
                assert!(
                    id == version.checked_sub(1) || id == Some(version),
                    "version {version}, power {power}: {id:?}"
                );
                if let Some(saved) = newest {
                    assert_eq!(load(&mut shelf, saved), image(&recorded(saved.id)));
                }
                // And the shelf still works.
                let next = recorded(100);
                let id = block_on(shelf.save(next.image().unwrap())).unwrap();
                let newest = block_on(shelf.newest()).unwrap().unwrap();
                assert_eq!(newest.id, id);
                assert_eq!(load(&mut shelf, newest), image(&next));
            }
            let mut shelf = shelf(chip);
            block_on(shelf.save(black_box.image().unwrap())).unwrap();
            chip = shelf.release();
        }
        assert!(cuts > 3_000, "{cuts}");
    }

    #[test]
    fn a_recording_that_decays_is_not_offered_any_more() {
        let mut shelf = shelf(Chip::new(6));
        for version in 0..2 {
            block_on(shelf.save(recorded(version).image().unwrap())).unwrap();
        }
        let good = shelf.release();
        let newest = |chip: Chip| {
            let mut shelf = self::shelf(chip);
            let newest = block_on(shelf.newest()).unwrap()?;
            assert_eq!(load(&mut shelf, newest), image(&recorded(newest.id)));
            Some(newest.id)
        };
        assert_eq!(newest(good.clone()), Some(1));
        // Flip a bit in the data of every piece, one at a time.
        let mut harmed = 0;
        for at in (0..good.bytes.len()).step_by(64) {
            if good.bytes[at] == 0xFF {
                continue;
            }
            let mut bad = good.clone();
            bad.bytes[at] ^= 0x10;
            // Whatever is still offered is intact, which `newest` checks.
            harmed += usize::from(newest(bad) != Some(1));
        }
        assert!(harmed > 10, "{harmed}");
    }

    #[test]
    fn a_recording_that_would_endanger_the_last_one_is_refused() {
        let mut shelf = shelf(Chip::new(4));
        let size = recorded(0).image().unwrap().size();
        assert!(shelf.capacity() < size, "{}", shelf.capacity());
        let refused = block_on(shelf.save(recorded(0).image().unwrap()));
        assert_eq!(refused, Err(FlashError::TooLarge));
        // The power cut test uses this size, and fills it almost completely.
        let capacity = self::shelf(Chip::new(6)).capacity();
        assert!(
            (size..size + 16).contains(&capacity),
            "{size} of {capacity}"
        );
    }
}
