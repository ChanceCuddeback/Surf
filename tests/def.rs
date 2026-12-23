//! Shared definitions: both sides fit together, and it is noticed if they do not.
#![cfg(all(feature = "std", feature = "stream"))]

use std::{convert::Infallible, pin::pin, time::Instant as Host};

use embassy_time::{Duration, Instant};
use embedded_io_async::{ErrorType, Write};
use postcard_schema::Schema;
use serde::{Deserialize, Serialize};
use surf::{
    Sample,
    def::{self, Messages},
    link::{
        Commands, Difference, Event, InputKind, Link, Mismatch, Reading, Receiver, Remote,
        SendError, Setting,
    },
    replay::run_until_stalled,
};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
enum Shape {
    Point,
    Circle(f32),
    Box {
        size: [f32; 2],
        name: Option<String>,
    },
    Line(u8, Vec<i16>),
}

surf::messages! {
    /// All there is.
    pub PUMP: Pump {
        /// In degrees Celsius.
        temperature: Stream<f32>,
        /// With a name of its own.
        shape: Stream<Shape> = "pump/shape",
        /// How strongly it reacts.
        gain: Setting<f32>,
        /// A setting and the stream that shows it can share a name.
        gain_now: Stream<f32> = "gain",
        /// Answers whether it could.
        turns: Command<u16, Option<bool>>,
        /// Right away.
        stop: Command<()>,
    }
}

struct Wire<'a>(&'a mut Vec<u8>);

impl ErrorType for Wire<'_> {
    type Error = Infallible;
}

impl Write for Wire<'_> {
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Infallible> {
        self.0.extend(bytes);
        Ok(bytes.len())
    }

    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

type Pumps = Link<4_096>;

/// What a device sends right after connecting.
fn sent(link: &Pumps) -> Vec<u8> {
    let mut bytes = vec![];
    let _ = run_until_stalled(pin!(link.run(Wire(&mut bytes))));
    bytes
}

fn leak<T>(value: T) -> &'static T {
    Box::leak(Box::new(value))
}

fn hear(bytes: &[u8]) -> Remote {
    let mut remote = Remote::new();
    Receiver::new().feed(bytes, |event| remote.hear(&event, Host::now()));
    remote
}

/// A device with exactly what is defined.
fn pump() -> Pumps {
    let link = Pumps::new(1);
    link.tx(PUMP.temperature);
    link.tx(PUMP.shape);
    link.tx(PUMP.gain_now);
    link.rx(PUMP.gain, leak(Setting::<_>::new(1.0)));
    link.rx(PUMP.turns, leak(Commands::<_, _>::new()));
    link.rx(PUMP.stop, leak(Commands::<_>::new()));
    link
}

#[test]
fn definitions_know_their_names_and_types() {
    let mut names = vec![];
    PUMP.each(&mut |d| names.push((d.name, d.kind, d.schema.name, d.answer.name)));
    let expected = [
        ("temperature", def::MessageKind::Stream, "f32", "()"),
        ("pump/shape", def::MessageKind::Stream, "Shape", "()"),
        ("gain", def::MessageKind::Setting, "f32", "()"),
        ("gain", def::MessageKind::Stream, "f32", "()"),
        ("turns", def::MessageKind::Command, "u16", "Option<T>"),
        ("stop", def::MessageKind::Command, "()", "()"),
    ];
    assert_eq!(names, expected);
}

#[test]
fn streams_are_read_with_their_type() {
    let link = Pumps::new(1);
    let (temperature, shape) = (link.tx(PUMP.temperature), link.tx(PUMP.shape));
    let at = Instant::from_millis(1_500);
    let shapes = [
        Shape::Point,
        Shape::Circle(1.5),
        Shape::Box {
            size: [1.0, 2.0],
            name: Some("crate".into()),
        },
        Shape::Line(7, vec![-1, 2]),
    ];
    let sample = Sample::new(at, 20.5).give_or_take(Duration::from_millis(2));
    temperature.send(&sample);
    for value in &shapes {
        shape.send(&Sample::new(at, value.clone()));
    }

    let (mut temperatures, mut seen) = (vec![], vec![]);
    let mut others = 0;
    Receiver::new().feed(&sent(&link), |event| {
        temperatures.extend(PUMP.temperature.read(&event));
        seen.extend(PUMP.shape.read(&event).map(|reading| reading.value));
        // The same names with other types.
        others += u32::from(
            def::Stream::<f64>::new("temperature")
                .read(&event)
                .is_some(),
        );
        others += u32::from(
            def::Stream::<u32>::new("temperature")
                .read(&event)
                .is_some(),
        );
        others += u32::from(def::Stream::<f32>::new("pump/shape").read(&event).is_some());
        others += u32::from(PUMP.gain_now.read(&event).is_some());
    });
    let expected = Reading {
        at: 1.5,
        timing: 0.002,
        value: 20.5,
    };
    assert_eq!(temperatures, [expected]);
    assert_eq!(seen, shapes);
    assert_eq!(others, 0);
}

#[test]
fn the_same_version_fits() {
    let bytes = sent(&pump());
    assert_eq!(hear(&bytes).check(&PUMP), Some(vec![]));

    // What only the device has does not matter.
    let link = pump();
    link.tx::<u8>("more");
    link.rx("more", leak(Setting::<u8>::new(0)));
    assert_eq!(hear(&sent(&link)).check(&PUMP), Some(vec![]));
    // But without all descriptions, nobody can say.
    assert_eq!(Remote::new().check(&PUMP), None);
    let frames: Vec<&[u8]> = bytes.split_inclusive(|byte| *byte == 0).collect();
    for lost in 0..frames.len() {
        let some: Vec<_> = (0..frames.len()).filter(|i| *i != lost).collect();
        let some = some.into_iter().flat_map(|i| frames[i]).copied();
        let result = hear(&some.collect::<Vec<_>>()).check(&PUMP);
        // Only the number of lost records and the value of the setting can be missing.
        assert_eq!(
            result.is_some(),
            [1, 7].contains(&lost),
            "frame {lost}: {result:?}"
        );
    }
}

#[test]
fn another_version_is_explained() {
    let link = Pumps::new(1);
    link.tx::<f64>("temperature");
    link.tx::<Shape>("shape");
    link.tx(PUMP.gain_now);
    link.rx("gain", leak(Commands::<f32>::new()));
    link.rx("turns", leak(Commands::<u16, bool>::new()));
    link.rx("stop", leak(Commands::<u8>::new()));
    let mut remote = hear(&sent(&link));

    let differences = remote.check(&PUMP).unwrap();
    let texts: Vec<_> = differences.iter().map(ToString::to_string).collect();
    let expected = [
        "temperature: f64 on the device, f32 in this program",
        "pump/shape: the device does not have it",
        "gain: a command on the device, a setting in this program",
        "turns: answered with bool by the device, with Option<u8> in this program",
        "stop: u8 on the device, () in this program",
    ];
    let expected = expected.map(|text| text.replace("Option<u8>", "Option<bool>"));
    assert_eq!(texts, expected);

    // Nothing of this gets sent either.
    let (limit, now) = (std::time::Duration::from_secs(1), Host::now());
    let gain = remote.send(PUMP.gain, &1.0, limit, now);
    let difference = Difference {
        name: "gain".into(),
        what: Mismatch::Kind {
            device: InputKind::Command,
        },
    };
    assert_eq!(gain, Err(SendError::Different(difference)));
    assert!(remote.send(PUMP.turns, &1, limit, now).is_err());
    assert!(remote.send(PUMP.stop, &(), limit, now).is_err());
    assert!(!remote.is_waiting());
}

/// Two versions of a type with the same name, which must not be mixed up.
#[test]
fn small_changes_are_found() {
    /// Sends the first one, and says whether the second one can read it.
    fn mixed<A: Serialize + Schema, B: serde::de::DeserializeOwned + Schema>(value: A) -> bool {
        let link = Pumps::new(1);
        let tx = link.tx::<A>("x");
        tx.send(&Sample::new(Instant::from_ticks(1), value));
        let (mut read, mut samples) = (false, 0);
        Receiver::new().feed(&sent(&link), |event| {
            samples += u32::from(matches!(event, Event::Sample { .. }));
            read |= def::Stream::<B>::new("x").read(&event).is_some();
        });
        assert_eq!(samples, 1);
        read
    }

    macro_rules! version {
        ($($module:ident { $($type:item)* })*) => {
            $(mod $module {
                use super::*;
                $(#[derive(Serialize, Deserialize, Schema)] $type)*
            })*
        };
    }
    version! {
        old {
            pub(crate) struct Point { pub x: u8, pub y: u8 }
            pub(crate) struct Pair(pub u8, pub u8);
            pub(crate) struct Wrapper(pub u8);
            pub(crate) enum Mode { A, B(u8), C { n: u8 }, D(u8, u8) }
        }
        renamed_field {
            pub(crate) struct Point { pub x: u8, pub z: u8 }
            pub(crate) enum Mode { A, B(u8), C { m: u8 }, D(u8, u8) }
        }
        more {
            pub(crate) struct Point { pub x: u8, pub y: u8, pub z: () }
            pub(crate) struct Pair(pub u8, pub u8, pub u8);
            pub(crate) enum Mode { A, B(u8), C { n: u8 }, D(u8, u8), E }
        }
        other_type {
            pub(crate) struct Point { pub x: u8, pub y: i8 }
            pub(crate) struct Pair(pub u8, pub bool);
            pub(crate) struct Wrapper(pub i8);
            pub(crate) enum Mode { A, B(i8), C { n: u8 }, D(u8, u8) }
        }
        other_shape {
            pub(crate) enum Mode { A, B { n: u8 }, C { n: u8 }, D(u8, u8) }
        }
        other_order {
            pub(crate) enum Mode { B(u8), A, C { n: u8 }, D(u8, u8) }
        }
        other_tuple {
            pub(crate) enum Mode { A, B(u8), C { n: u8 }, D(u8, i8) }
        }
    }

    let point = || old::Point { x: 1, y: 1 };
    assert!(mixed::<_, old::Point>(point()));
    assert!(!mixed::<_, renamed_field::Point>(point()));
    assert!(!mixed::<_, other_type::Point>(point()));
    // Both have the same bytes, but one more field.
    assert!(!mixed::<_, more::Point>(point()));
    let more = more::Point { x: 1, y: 1, z: () };
    assert!(!mixed::<_, old::Point>(more));
    let pair = || old::Pair(1, 1);
    assert!(mixed::<_, old::Pair>(pair()));
    assert!(!mixed::<_, more::Pair>(pair()));
    assert!(!mixed::<_, other_type::Pair>(pair()));
    assert!(mixed::<_, old::Wrapper>(old::Wrapper(1)));
    assert!(!mixed::<_, other_type::Wrapper>(old::Wrapper(1)));
    for mode in [
        || old::Mode::A,
        || old::Mode::B(1),
        || old::Mode::C { n: 1 },
        || old::Mode::D(1, 1),
    ] {
        assert!(mixed::<_, old::Mode>(mode()));
        assert!(!mixed::<_, renamed_field::Mode>(mode()));
        assert!(!mixed::<_, more::Mode>(mode()));
        assert!(!mixed::<_, other_type::Mode>(mode()));
        assert!(!mixed::<_, other_shape::Mode>(mode()));
        assert!(!mixed::<_, other_order::Mode>(mode()));
        assert!(!mixed::<_, other_tuple::Mode>(mode()));
    }
    // Types without a name of their own.
    assert!(mixed::<_, Vec<u8>>(vec![1_u8]));
    assert!(!mixed::<_, Vec<i8>>(vec![1_u8]));
    assert!(mixed::<_, Option<u8>>(Some(1_u8)));
    assert!(!mixed::<_, Option<i8>>(Some(1_u8)));
    assert!(mixed::<_, (u8, i8)>((1_u8, 1_i8)));
    assert!(!mixed::<_, (u8, u8)>((1_u8, 1_i8)));
}

#[test]
#[should_panic = "two channels have the same name"]
fn a_channel_cannot_be_opened_twice() {
    let link = Pumps::new(1);
    link.tx(PUMP.temperature);
    link.tx(PUMP.temperature);
}

#[test]
#[should_panic = "two inputs have the same name"]
fn an_input_cannot_be_opened_twice() {
    let link = Pumps::new(1);
    link.rx(PUMP.gain, leak(Setting::<_>::new(1.0)));
    link.rx("gain", leak(Setting::<u8>::new(0)));
}
