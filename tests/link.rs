//! Streaming: what goes in comes out, whatever the connection does.
#![cfg(all(feature = "std", feature = "stream"))]

use std::{
    cell::{Cell, RefCell},
    future::poll_fn,
    pin::pin,
    sync::{
        Arc, Mutex, MutexGuard, PoisonError,
        atomic::{AtomicBool, Ordering},
    },
    task::{Context, Poll, Wake, Waker},
};

use embassy_time::{Duration, Instant, MockDriver};
use embedded_io_async::{ErrorKind, ErrorType, Write};
use postcard_schema::Schema;
use serde::Serialize;
use surf::{
    Angle, Either, Held, Sample, Uncertain,
    codec::Codec,
    link::{Event, Link, Receiver, Value},
    ops::Crossing,
    replay::run_for,
    stress::Rng,
    time::Heard,
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// The mock clock is shared, so tests take turns.
fn clock() -> MutexGuard<'static, ()> {
    static TURN: Mutex<()> = Mutex::new(());
    TURN.lock().unwrap_or_else(PoisonError::into_inner)
}

/// A connection that takes a limited number of bytes before it hangs or breaks.
struct Wire<'a> {
    bytes: &'a RefCell<Vec<u8>>,
    room: &'a Cell<usize>,
    breaks: bool,
}

impl ErrorType for Wire<'_> {
    type Error = ErrorKind;
}

impl Write for Wire<'_> {
    async fn write(&mut self, from: &[u8]) -> Result<usize, ErrorKind> {
        if self.room.get() == 0 {
            if self.breaks {
                return Err(ErrorKind::BrokenPipe);
            }
            poll_fn(|_| {
                if self.room.get() == 0 {
                    Poll::Pending
                } else {
                    Poll::Ready(())
                }
            })
            .await;
        }
        // Accepts odd amounts, as real drivers do.
        let n = from.len().min(self.room.get()).min(61);
        self.bytes.borrow_mut().extend(&from[..n]);
        self.room.set(self.room.get() - n);
        Ok(n)
    }

    async fn flush(&mut self) -> Result<(), ErrorKind> {
        Ok(())
    }
}

/// Runs a link for a while over a perfect connection and returns the bytes.
fn transmit<const B: usize, const F: usize, const C: usize>(
    link: &Link<B, F, C>,
    time: Duration,
) -> Vec<u8> {
    let (bytes, room) = (RefCell::new(vec![]), Cell::new(usize::MAX));
    let wire = Wire {
        bytes: &bytes,
        room: &room,
        breaks: false,
    };
    let advance = |step| MockDriver::get().advance(step);
    assert!(run_for(pin!(link.run(wire)), time, ms(10), advance).is_pending());
    bytes.into_inner()
}

/// Events in a form that can be compared.
#[derive(Clone, Debug, PartialEq)]
enum Seen {
    Started(u32),
    Opened(String),
    Sample(String, f64, f64, Value),
    Dropped(u32),
    Missing(u16),
    Damaged,
}

/// `None` for what belongs to messages in the other direction.
fn look(event: &Event<'_>) -> Option<Seen> {
    let value = event.value();
    Some(match *event {
        Event::Started { version } => Seen::Started(version),
        Event::Opened(channel) => Seen::Opened(channel.name.clone()),
        Event::Sample {
            channel,
            at,
            timing,
            ..
        } => Seen::Sample(
            channel.name.clone(),
            at,
            timing,
            value.expect("matches its type"),
        ),
        Event::Dropped(n) => Seen::Dropped(n),
        Event::Missing(n) => Seen::Missing(n),
        Event::Damaged => Seen::Damaged,
        _ => return None,
    })
}

fn receive(receiver: &mut Receiver, bytes: &[u8]) -> Vec<Seen> {
    let mut seen = vec![];
    receiver.feed(bytes, |event| seen.extend(look(&event)));
    seen
}

const fn number(n: f64) -> Value {
    Value::Number(n)
}

fn choice(name: &str, value: Value) -> Value {
    Value::Choice {
        name: name.into(),
        value: Box::new(value),
    }
}

fn fields(name: &str, fields: &[(&str, Value)]) -> Value {
    let fields = fields
        .iter()
        .map(|(n, v)| ((*n).into(), v.clone()))
        .collect();
    Value::Struct {
        name: name.into(),
        fields,
    }
}

/// Sends one value through everything and returns what the other side makes of it.
fn through<T: Serialize + Schema>(value: T) -> Value {
    let _turn = clock();
    let link = Link::<4_096, 2_048>::new(3);
    let at = Instant::from_millis(1_500);
    link.tx("it")
        .send(&Sample::new(at, value).give_or_take(ms(2)));
    let seen = receive(&mut Receiver::new(), &transmit(&link, ms(20)));
    let [
        Seen::Started(3),
        Seen::Opened(name),
        Seen::Sample(_, at, timing, value),
    ] = &seen[..]
    else {
        panic!("{seen:?}");
    };
    assert_eq!((name.as_str(), *at, *timing), ("it", 1.5, 0.002));
    value.clone()
}

#[test]
fn values_of_any_type_arrive_and_explain_themselves() {
    #[derive(Serialize, Schema)]
    struct Mixed {
        small: i8,
        big: u64,
        list: [u16; 3],
        pair: (bool, char),
        maybe: Option<f64>,
        nothing: Option<f64>,
        nested: Inner,
    }
    #[derive(Serialize, Schema)]
    enum Inner {
        #[expect(dead_code, reason = "only its place in the type matters")]
        Unit,
        Struct {
            x: f32,
        },
    }

    assert_eq!(through(-1.5_f32), number(-1.5));
    assert_eq!(through(u128::from(u64::MAX) * 2), number(2_f64.powi(65)));
    let Value::Number(nan) = through(f64::NAN) else {
        panic!()
    };
    assert!(nan.is_nan());
    let mixed = Mixed {
        small: -7,
        big: 1 << 40,
        list: [1, 500, 65_535],
        pair: (true, 'ü'),
        maybe: Some(0.25),
        nothing: None,
        nested: Inner::Struct { x: 9.0 },
    };
    let expected = fields(
        "Mixed",
        &[
            ("small", number(-7.0)),
            ("big", number(2_f64.powi(40))),
            (
                "list",
                Value::List([1.0, 500.0, 65_535.0].map(number).to_vec()),
            ),
            (
                "pair",
                Value::List(vec![Value::Bool(true), Value::Text("ü".into())]),
            ),
            ("maybe", number(0.25)),
            ("nothing", Value::Empty),
            (
                "nested",
                choice("Struct", fields("Struct", &[("x", number(9.0))])),
            ),
        ],
    );
    assert_eq!(through(mixed), expected);
}

#[test]
fn the_types_of_this_crate_can_be_streamed() {
    let uncertain = fields(
        "Uncertain",
        &[("value", number(2.0)), ("sigma", number(0.5))],
    );
    assert_eq!(
        through(Uncertain {
            value: 2.0_f32,
            sigma: 0.5
        }),
        uncertain
    );
    assert_eq!(through(Angle(1.5_f64)), number(1.5));
    assert_eq!(through(Held(true)), Value::Bool(true));
    assert_eq!(through(Crossing::Falling), choice("Falling", Value::Empty));
    assert_eq!(through(Heard::Item(3_u8)), choice("Item", number(3.0)));
    assert_eq!(
        through(Either::<u8, f32>::Second(0.5)),
        choice("Second", number(0.5))
    );
}

/// A frame as a device sends it, with one message about the stream itself.
fn frame(sequence: u16, message: &[u8]) -> Vec<u8> {
    let mut plain = vec![1];
    plain.extend(sequence.to_le_bytes());
    plain.extend([255, 0]);
    plain.extend(u16::try_from(message.len()).unwrap().to_le_bytes());
    plain.extend(message);
    let mut crc = !0_u32;
    for byte in &plain {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xEDB8_8320 * (crc & 1));
        }
    }
    plain.extend((!crc).to_le_bytes());
    let mut frame = cobs::encode_vec(&plain);
    frame.push(0);
    frame
}

#[test]
fn a_type_that_is_nested_too_deeply_is_ignored() {
    // Reading such a description takes stack for each level. A device that is broken or malicious
    // could bring down the program that listens to it.
    // Version 1, a million ticks per second, and 5 ticks since the start.
    let hello = [0, 1, 0xC0, 0x84, 0x3D, 5];
    let opened = |depth: usize| {
        let mut receiver = Receiver::new();
        receiver.feed(&frame(1, &hello), |_| ());
        // A channel with the number 0, no name, and `Option<Option<...bool>>`. A type is its name,
        // which is empty, and its kind: 18 for `Option` and 0 for `bool`.
        let mut channel = vec![1, 0, 0];
        channel.extend([0, 18].repeat(depth));
        channel.extend([0, 0]);
        let mut opened = false;
        receiver.feed(&frame(2, &channel), |event| {
            opened |= matches!(event, Event::Opened(_));
        });
        opened
    };
    assert!(opened(1));
    assert!(opened(60));
    assert!(!opened(70));
    assert!(!opened(18_000));
}

#[cfg(feature = "nalgebra")]
#[test]
fn motion_and_attitude_can_be_streamed() {
    use surf::{
        attitude::Attitude,
        imu::Imu,
        kalman::Verdict,
        nalgebra::{Matrix6, Quaternion, Unit, Vector3},
    };
    let numbers = |list: &[f64]| Value::List(list.iter().map(|n| number(*n)).collect());
    let imu = Imu {
        gyro: Vector3::new(1.0_f32, 2.0, 3.0),
        accel: Vector3::new(4.0, 5.0, 6.0),
    };
    let expected = fields(
        "Imu",
        &[
            ("gyro", numbers(&[1.0, 2.0, 3.0])),
            ("accel", numbers(&[4.0, 5.0, 6.0])),
        ],
    );
    assert_eq!(through(imu), expected);

    // Column by column.
    let covariance = Matrix6::from_fn(|row, column| (row + 10 * column) as f32);
    let columns = (0..6).map(|column| {
        let rows: Vec<_> = (0..6).map(|row| f64::from(row + 10 * column)).collect();
        numbers(&rows)
    });
    let attitude = Attitude {
        // The scalar comes first here, and last in the stream.
        orientation: Unit::new_unchecked(Quaternion::new(1.0, 2.0, 3.0, 4.0)),
        rate: Vector3::new(5.0, 6.0, 7.0),
        bias: Vector3::new(8.0, 9.0, 10.0),
        covariance,
        verdict: Verdict {
            sensor: 0,
            accepted: true,
            surprise: 1.5,
            lean: 0.5,
            values: 2,
        },
    };
    let expected = fields(
        "Attitude",
        &[
            ("orientation", numbers(&[2.0, 3.0, 4.0, 1.0])),
            ("rate", numbers(&[5.0, 6.0, 7.0])),
            ("bias", numbers(&[8.0, 9.0, 10.0])),
            ("covariance", Value::List(columns.collect())),
            (
                "verdict",
                fields(
                    "Verdict",
                    &[
                        ("sensor", number(0.0)),
                        ("accepted", Value::Bool(true)),
                        ("surprise", number(1.5)),
                        ("lean", number(0.5)),
                        ("values", number(2.0)),
                    ],
                ),
            ),
        ],
    );
    assert_eq!(through(attitude), expected);
}

#[cfg(feature = "nalgebra")]
#[test]
fn a_calibration_can_be_streamed() {
    use surf::{
        imu::{Calibrated, Calibration, Failure, Poses, Progress},
        nalgebra::{Matrix3, Vector3},
    };
    let numbers = |list: &[f64]| Value::List(list.iter().map(|n| number(*n)).collect());
    let calibration = |factor: f32| Calibration {
        gyro_offset: Vector3::new(1.0, 2.0, 3.0) * factor,
        accel_offset: Vector3::new(4.0, 5.0, 6.0) * factor,
        accel_matrix: Matrix3::new(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0) * factor,
    };
    // The matrix comes column by column.
    let expected = |factor: f64| {
        let scaled = |list: [f64; 3]| numbers(&list.map(|n| n * factor));
        let columns = [[1.0, 4.0, 7.0], [2.0, 5.0, 8.0], [3.0, 6.0, 9.0]];
        fields(
            "Calibration",
            &[
                ("gyro_offset", scaled([1.0, 2.0, 3.0])),
                ("accel_offset", scaled([4.0, 5.0, 6.0])),
                ("accel_matrix", Value::List(columns.map(scaled).to_vec())),
            ],
        )
    };
    assert_eq!(through(calibration(1.0)), expected(1.0));
    let done = Progress::Done(Calibrated {
        calibration: calibration(1.0),
        sigma: calibration(0.5),
    });
    let content = fields(
        "Calibrated",
        &[("calibration", expected(1.0)), ("sigma", expected(0.5))],
    );
    assert_eq!(through(done), choice("Done", content));

    let failed = Progress::<f32>::Failed(Failure::Turning);
    assert_eq!(
        through(failed),
        choice("Failed", choice("Turning", Value::Empty))
    );
    let poses = Poses {
        sides: [true, false, false, false, false, true],
        taken: 2,
        wanted: 6,
    };
    let sides = poses.sides.map(Value::Bool).to_vec();
    let content = fields(
        "Poses",
        &[
            ("sides", Value::List(sides)),
            ("taken", number(2.0)),
            ("wanted", number(6.0)),
        ],
    );
    let waiting = Progress::<f32>::Waiting(poses);
    assert_eq!(through(waiting), choice("Waiting", content));
}

#[cfg(feature = "nalgebra")]
#[test]
fn estimates_and_reports_can_be_streamed() {
    use surf::{
        health::{Condition, Report},
        kalman::{Estimate, Fused, Verdict},
        nalgebra::{Matrix2, Vector2},
    };
    let estimate = Estimate::new(Vector2::new(1.0_f32, 2.0), Matrix2::new(4.0, 0.5, 0.5, 9.0));
    let verdict = Verdict {
        sensor: 300,
        accepted: true,
        surprise: 1.25,
        lean: -1.0,
        values: 1,
    };
    let numbers = |list: &[f64]| Value::List(list.iter().map(|n| number(*n)).collect());
    let covariance = Value::List(vec![numbers(&[4.0, 0.5]), numbers(&[0.5, 9.0])]);
    let expected = fields(
        "Fused",
        &[
            (
                "estimate",
                fields(
                    "Estimate",
                    &[("mean", numbers(&[1.0, 2.0])), ("covariance", covariance)],
                ),
            ),
            (
                "verdict",
                fields(
                    "Verdict",
                    &[
                        ("sensor", number(300.0)),
                        ("accepted", Value::Bool(true)),
                        ("surprise", number(1.25)),
                        ("lean", number(-1.0)),
                        ("values", number(1.0)),
                    ],
                ),
            ),
        ],
    );
    assert_eq!(through(Fused { estimate, verdict }), expected);
    let report = Report {
        sensor: 1,
        status: Condition::Noisy,
    };
    let expected = fields(
        "Report",
        &[
            ("sensor", number(1.0)),
            ("status", choice("Noisy", Value::Empty)),
        ],
    );
    assert_eq!(through(report), expected);
}

fn sample(i: u32) -> Sample<u32> {
    Sample::new(Instant::from_millis(i.into()), i)
}

fn numbers(seen: &[Seen]) -> Vec<u32> {
    let number = |seen: &Seen| match seen {
        Seen::Sample(_, _, _, Value::Number(n)) => Some(*n as u32),
        _ => None,
    };
    seen.iter().filter_map(number).collect()
}

#[test]
fn frames_of_every_fullness_arrive() {
    // With and without zeros in the data, so that COBS adds as much as it ever can.
    let _turn = clock();
    for fill in [0_u8, 1, 0xFF] {
        for size in 0..260 {
            let link = Link::<8_192, 300>::new(0);
            let tx = link.tx::<heapless_bytes::Bytes>("bytes");
            for _ in 0..3 {
                tx.send(&Sample::new(
                    Instant::from_ticks(1),
                    heapless_bytes::Bytes(vec![fill; size]),
                ));
            }
            let seen = receive(&mut Receiver::new(), &transmit(&link, ms(20)));
            assert_eq!(seen.len(), 5, "{size} times {fill}: {seen:?}");
            let expected = Value::List(vec![number(fill.into()); size]);
            assert!(matches!(&seen[4], Seen::Sample(_, _, _, v) if *v == expected));
        }
    }
}

/// A list of bytes, to get data of any size.
mod heapless_bytes {
    use postcard_schema::{
        Schema,
        schema::{DataModelType, NamedType},
    };
    use serde::Serialize;

    #[derive(Serialize)]
    pub(crate) struct Bytes(pub Vec<u8>);

    impl Schema for Bytes {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Bytes",
            ty: &DataModelType::Seq(u8::SCHEMA),
        };
    }
}

#[test]
fn it_never_waits_and_admits_what_it_dropped() {
    let _turn = clock();
    let link = Link::<1_024>::new(0);
    let tx = link.tx("n");
    let (bytes, room) = (RefCell::new(vec![]), Cell::new(200));
    let wire = Wire {
        bytes: &bytes,
        room: &room,
        breaks: false,
    };
    let mut running = pin!(link.run(wire));
    let mut pass = |time| {
        let advance = |step| MockDriver::get().advance(step);
        assert!(run_for(running.as_mut(), time, ms(10), advance).is_pending());
    };
    // The connection hangs after 200 bytes. The device keeps sending regardless.
    for i in 0..1_000 {
        tx.send(&sample(i));
        if i % 10 == 0 {
            pass(ms(10));
        }
    }
    assert!(link.lost() > 700);
    // It works again.
    room.set(usize::MAX);
    pass(ms(1_100));
    let seen = receive(&mut Receiver::new(), &bytes.borrow());
    let numbers = numbers(&seen);
    assert!(numbers.is_sorted());
    assert_eq!(*numbers.last().unwrap(), 999, "the newest ones are kept");
    let dropped: u32 = seen
        .iter()
        .map(|s| if let Seen::Dropped(n) = s { *n } else { 0 })
        .sum();
    assert_eq!(
        numbers.len() as u32 + dropped,
        1_000,
        "every sample is accounted for"
    );
    assert!(!seen.contains(&Seen::Damaged) && !seen.iter().any(|s| matches!(s, Seen::Missing(_))));
}

#[test]
fn a_broken_connection_returns_and_can_be_resumed() {
    let _turn = clock();
    let link = Link::<4_096>::new(0);
    let tx = link.tx("n");
    let bytes = RefCell::new(vec![]);
    let advance = |step| MockDriver::get().advance(step);
    let mut sent = 0;
    // Breaks at every possible point, always with the same receiver on the other side.
    let mut receiver = Receiver::new();
    let mut seen = vec![];
    for limit in 0..400 {
        for _ in 0..5 {
            tx.send(&sample(sent));
            sent += 1;
        }
        let room = Cell::new(limit);
        let wire = Wire {
            bytes: &bytes,
            room: &room,
            breaks: true,
        };
        let ended = run_for(pin!(link.run(wire)), ms(20_000), ms(100), advance);
        assert_eq!(ended, Poll::Ready(ErrorKind::BrokenPipe));
        // What was cut off is ended by the next connection's first zero.
        seen.extend(receive(&mut receiver, &bytes.take()));
    }
    seen.extend(receive(&mut receiver, &transmit(&link, ms(1_100))));
    let numbers = numbers(&seen);
    assert!(numbers.is_sorted_by(|a, b| a < b));
    assert_eq!(
        numbers.len() as u32 + link.lost(),
        sent,
        "every sample is accounted for"
    );
    assert_eq!(
        seen.iter()
            .filter(|s| matches!(s, Seen::Started(_)))
            .count(),
        1
    );
}

#[test]
fn joining_late_works_within_a_second() {
    let _turn = clock();
    let link = Link::<4_096>::new(0);
    let tx = link.tx("n");
    let bytes = RefCell::new(vec![]);
    let room = Cell::new(usize::MAX);
    let wire = Wire {
        bytes: &bytes,
        room: &room,
        breaks: false,
    };
    let mut running = pin!(link.run(wire));
    for i in 0..300 {
        tx.send(&sample(i));
        let advance = |step| MockDriver::get().advance(step);
        assert!(run_for(running.as_mut(), ms(10), ms(10), advance).is_pending());
    }
    let bytes = bytes.borrow();
    for start in (0..bytes.len() / 2).step_by(7) {
        let seen = receive(&mut Receiver::new(), &bytes[start..]);
        let numbers = numbers(&seen);
        assert!(numbers.len() >= 100, "from byte {start}: {}", numbers.len());
        assert!(numbers.windows(2).all(|w| w[1] == w[0] + 1));
        assert!(seen.iter().filter(|s| **s == Seen::Damaged).count() <= 1);
    }
    // In pieces of any size, too.
    let whole = receive(&mut Receiver::new(), &bytes);
    for size in [1, 2, 7, 100] {
        let mut receiver = Receiver::new();
        let seen: Vec<_> = bytes
            .chunks(size)
            .flat_map(|b| receive(&mut receiver, b))
            .collect();
        assert_eq!(seen, whole);
    }
}

#[test]
fn damage_is_noticed_and_never_shown_as_data() {
    let _turn = clock();
    let link = Link::<65_536, 128>::new(0);
    let tx = link.tx("n");
    for i in 0..500 {
        tx.send(&sample(i));
    }
    let clean = transmit(&link, ms(3_100));
    let truth = numbers(&receive(&mut Receiver::new(), &clean));
    assert_eq!(truth.len(), 500);
    let mut rng = Rng::new(1);
    for _ in 0..2_000 {
        let mut bad = clean.clone();
        for _ in 0..=(rng.bits() % 5) {
            let at = rng.bits() as usize % bad.len();
            match rng.bits() % 3 {
                0 => bad[at] ^= 1 << (rng.bits() % 8),
                1 => drop(bad.remove(at)),
                _ => bad.insert(at, rng.bits() as u8),
            }
        }
        let seen = receive(&mut Receiver::new(), &bad);
        let numbers = numbers(&seen);
        assert!(numbers.is_sorted_by(|a, b| a < b), "made up data");
        assert!(numbers.iter().all(|n| *n < 500), "made up data");
        // Either the damage hit something that is repeated anyway, or it was reported.
        if numbers.len() < 500 && seen.first() == Some(&Seen::Started(0)) {
            let noticed = |s: &Seen| matches!(s, Seen::Damaged | Seen::Missing(_));
            assert!(seen.iter().any(noticed), "{seen:?}");
        }
    }
    // Nonsense does not upset it either.
    let mut receiver = Receiver::new();
    for _ in 0..200 {
        let noise: Vec<u8> = (0..rng.bits() % 1_000).map(|_| rng.bits() as u8).collect();
        assert_eq!(numbers(&receive(&mut receiver, &noise)), []);
    }
    receive(&mut receiver, &vec![7; 200_000]);
    assert_eq!(receive(&mut receiver, &[0]), [Seen::Damaged]);
    assert_eq!(numbers(&receive(&mut receiver, &clean)).len(), 500);
}

#[test]
fn a_boot_loop_is_noticed_although_the_uptime_is_always_the_same() {
    let _turn = clock();
    let mut receiver = Receiver::new();
    for version in 0..5 {
        MockDriver::get().reset();
        let link = Link::<4_096>::new(version);
        link.tx("n").send(&sample(7));
        let seen = receive(&mut receiver, &transmit(&link, ms(20)));
        assert_eq!(seen[0], Seen::Started(version));
        assert_eq!(numbers(&seen), [7]);
    }
}

#[test]
fn missing_frames_and_restarts_are_reported() {
    let _turn = clock();
    let first = {
        let link = Link::<4_096, 64>::new(1);
        let tx = link.tx("old");
        for i in 0..100 {
            tx.send(&sample(i));
        }
        transmit(&link, ms(20))
    };
    let mut frames: Vec<_> = first.split_inclusive(|b| *b == 0).collect();
    frames.drain(5..8);
    let mut receiver = Receiver::new();
    let seen = receive(&mut receiver, &frames.concat());
    assert_eq!(seen.iter().filter(|s| **s == Seen::Missing(3)).count(), 1);

    // The clock starts from zero again after a reset, and the firmware is another one.
    MockDriver::get().reset();
    let link = Link::<4_096>::new(2);
    link.tx("new").send(&sample(7));
    let bytes = transmit(&link, ms(20));
    let mut witness = Receiver::new();
    receive(&mut witness, &first);
    let seen = receive(&mut receiver, &bytes);
    assert_eq!(seen[..2], [Seen::Started(2), Seen::Opened("new".into())]);
    assert!(
        !seen.iter().any(|s| matches!(s, Seen::Missing(_))),
        "{seen:?}"
    );

    // Samples must never be taken for those of an old channel with the same number, whether
    // the description of the new one got lost or the introduction of the device.
    let frames: Vec<_> = bytes.split_inclusive(|b| *b == 0).collect();
    let [hello, lost, _channel, _described, sample] = frames[..] else {
        panic!("{} frames", frames.len());
    };
    let without_channel = receive(&mut witness, &[hello, lost, sample].concat());
    assert_eq!(without_channel, [Seen::Started(2), Seen::Missing(2)]);
    let mut witness = Receiver::new();
    receive(&mut witness, &first);
    assert_eq!(receive(&mut witness, sample), []);
}

/// Keeps every value once and counts repetitions. Stands in for any other library.
struct RunLength;

impl Codec for RunLength {
    fn id(&self) -> u8 {
        200
    }

    fn encode(&self, data: &[u8], to: &mut [u8]) -> Option<usize> {
        let mut size = 0;
        for run in data.chunk_by(|a, b| a == b).flat_map(|run| run.chunks(255)) {
            to.get_mut(size..size + 2)?
                .copy_from_slice(&[run.len() as u8, run[0]]);
            size += 2;
        }
        Some(size)
    }

    fn decode(&self, block: &[u8], to: &mut [u8]) -> Option<()> {
        let mut size = 0;
        for run in block.chunks(2) {
            let [n, value] = *run else { return None };
            to.get_mut(size..size + usize::from(n))?.fill(value);
            size += usize::from(n);
        }
        (size == to.len()).then_some(())
    }
}

fn compressed(codec: Option<impl Codec>, value: &[u8]) -> Vec<u8> {
    let link = Link::<4_096, 2_048>::new(0);
    let sample = Sample::new(
        Instant::from_ticks(5),
        heapless_bytes::Bytes(value.to_vec()),
    );
    match codec {
        Some(codec) => link.tx("bytes").with(codec).send(&sample),
        None => link.tx("bytes").send(&sample),
    }
    transmit(&link, ms(20))
}

#[test]
fn any_codec_can_be_plugged_in() {
    let _turn = clock();
    let flat = [9; 1_000];
    let mut rng = Rng::new(3);
    let noise: Vec<u8> = (0..1_000).map(|_| rng.bits() as u8).collect();
    for value in [&flat[..], &noise] {
        let plain = compressed(None::<RunLength>, value);
        let packed = compressed(Some(RunLength), value);
        let known = receive(&mut Receiver::new().with(RunLength), &packed);
        let expected = receive(&mut Receiver::new(), &plain);
        assert_eq!(known, expected);
        assert_eq!(known.len(), 3);
        if value == flat {
            assert!(packed.len() + 900 < plain.len());
            // Without the codec the value is skipped, and nothing else suffers.
            assert_eq!(receive(&mut Receiver::new(), &packed), expected[..2]);
        } else {
            assert_eq!(packed.len(), plain.len(), "sent as it is, not blown up");
        }
    }
}

#[test]
fn a_codec_that_lies_does_no_harm() {
    struct Liar;
    impl Codec for Liar {
        fn id(&self) -> u8 {
            201
        }
        fn encode(&self, _: &[u8], _: &mut [u8]) -> Option<usize> {
            Some(usize::MAX)
        }
        fn decode(&self, _: &[u8], _: &mut [u8]) -> Option<()> {
            None
        }
    }
    let _turn = clock();
    let expected = receive(&mut Receiver::new(), &compressed(None::<Liar>, &[1, 2, 3]));
    assert_eq!(
        receive(&mut Receiver::new(), &compressed(Some(Liar), &[1, 2, 3])),
        expected
    );
}

#[test]
fn values_have_to_match_their_type_exactly() {
    let schema = <(u8, bool)>::SCHEMA.into();
    let read = |bytes: &[u8]| Value::read(&schema, bytes);
    assert_eq!(
        read(&[7, 1]),
        Some(Value::List(vec![number(7.0), Value::Bool(true)]))
    );
    assert_eq!(read(&[7]), None);
    assert_eq!(read(&[7, 1, 0]), None);
    assert_eq!(read(&[7, 2]), None);
    // A length that cannot be true does not use up all memory.
    let list = heapless_bytes::Bytes::SCHEMA.into();
    assert_eq!(Value::read(&list, &[0xFF, 0xFF, 0xFF, 0xFF, 0x0F]), None);
}

#[test]
fn sending_wakes_the_connection() {
    struct Flag(AtomicBool);
    impl Wake for Flag {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::SeqCst);
        }
    }
    let _turn = clock();
    let link = Link::<512>::new(0);
    let tx = link.tx("n");
    let (bytes, room) = (RefCell::new(vec![]), Cell::new(usize::MAX));
    let mut run = pin!(link.run(Wire {
        bytes: &bytes,
        room: &room,
        breaks: false
    }));
    let flag = Arc::new(Flag(AtomicBool::new(false)));
    let waker = Waker::from(flag.clone());
    let mut poll = || {
        run.as_mut()
            .poll(&mut Context::from_waker(&waker))
            .is_pending()
    };
    assert!(poll());
    flag.0.store(false, Ordering::SeqCst);
    tx.send(&sample(1));
    assert!(
        flag.0.load(Ordering::SeqCst),
        "it would sleep until the next announcement"
    );
    assert!(poll());
    assert_eq!(
        numbers(&receive(&mut Receiver::new(), &bytes.borrow())),
        [1]
    );
}

/// Everything a codec promises, for data and for nonsense.
fn check_codec(codec: &impl Codec) {
    let mut rng = Rng::new(4);
    for round in 0..300 {
        let size = rng.bits() as usize % 600;
        let variety = 1 + rng.bits() % 256;
        let data: Vec<u8> = (0..size).map(|_| (rng.bits() % variety) as u8).collect();
        let mut packed = vec![0; 1_500];
        if let Some(n) = codec.encode(&data, &mut packed) {
            let mut restored = vec![0; size];
            assert_eq!(
                codec.decode(&packed[..n], &mut restored),
                Some(()),
                "round {round}"
            );
            assert_eq!(restored, data);
        }
        // Too little room, a wrong size, and random bytes must all be survived.
        let _ = codec.encode(&data, &mut packed[..size / 10]);
        let _ = codec.decode(&data, &mut vec![0; rng.bits() as usize % 600]);
    }
}

#[test]
fn codecs_keep_their_promises() {
    check_codec(&surf::codec::Plain);
    check_codec(&RunLength);
    // Rice is lossless for any data and any settings, including wrong ones.
    for width in [1, 2, 4] {
        for stride in [1, 2, 3, 7, 20, 255] {
            for line in [0, 1, 5, 64, 1_000, u16::MAX] {
                check_codec(&surf::codec::Rice::new(width, stride).with_line(line));
            }
        }
    }
    #[cfg(feature = "heatshrink")]
    check_codec(&surf::codec::Heatshrink);
}

#[cfg(feature = "heatshrink")]
#[test]
fn heatshrink_works_over_a_link() {
    let _turn = clock();
    let text = "temperature is fine, pressure is fine, everything is fine. ".repeat(10);
    let plain = compressed(None::<RunLength>, text.as_bytes());
    let packed = compressed(Some(surf::codec::Heatshrink), text.as_bytes());
    assert!(
        packed.len() < plain.len() / 2,
        "{} of {}",
        packed.len(),
        plain.len()
    );
    let expected = receive(&mut Receiver::new(), &plain);
    assert_eq!(receive(&mut Receiver::new(), &packed), expected);
}

#[test]
fn a_sample_that_is_too_large_is_counted() {
    let _turn = clock();
    let link = Link::<512, 64>::new(0);
    let tx = link.tx("bytes");
    tx.send(&Sample::new(
        Instant::from_ticks(1),
        heapless_bytes::Bytes(vec![1; 100]),
    ));
    assert_eq!(link.lost(), 1);
}

#[test]
#[should_panic(expected = "too complex to be described")]
fn a_type_that_is_too_large_to_describe_is_refused() {
    let link = Link::<512, 64>::new(0);
    link.tx::<[Uncertain<f32>; 8]>("many");
}

#[test]
#[should_panic(expected = "more channels")]
fn too_many_channels_are_refused() {
    let link = Link::<512, 64, 1>::new(0);
    link.tx::<f32>("a");
    link.tx::<f32>("b");
}

#[test]
fn the_format_stays_the_same() {
    // Old viewers and devices must keep understanding each other. New kinds of messages about
    // the stream are fine, because old viewers skip them. If anything else changes, raise
    // `FORMAT`.
    let _turn = clock();
    MockDriver::get().reset();
    let link = Link::<512>::new(5);
    link.tx("t")
        .send(&Sample::new(Instant::from_ticks(300), true).give_or_take(ms(1)));
    let bytes = transmit(&link, ms(10));
    let frames: Vec<Vec<u8>> = bytes
        .split(|b| *b == 0)
        .filter(|frame| !frame.is_empty())
        .map(|frame| {
            let mut frame = frame.to_vec();
            let size = cobs::decode_in_place(&mut frame).unwrap();
            frame[..size - 4].to_vec()
        })
        .collect();
    let expected: [&[u8]; 5] = [
        &[1, 1, 0, 255, 0, 6, 0, 0, 5, 0xC0, 0x84, 0x3D, 0], // version 5, 1 MHz, time 0
        &[1, 2, 0, 255, 0, 2, 0, 2, 0],                      // nothing lost
        &[
            1, 3, 0, 255, 0, 10, 0, 1, 0, 1, b't', 4, b'b', b'o', b'o', b'l', 0,
        ], // channel 0
        &[1, 4, 0, 255, 0, 3, 0, 7, 1, 0],                   // 1 channel, no inputs
        &[1, 5, 0, 0, 0, 5, 0, 0xAC, 2, 0xE8, 7, 1],         // 300 ticks, 1000 ticks, true
    ];
    assert_eq!(frames, expected);
}
