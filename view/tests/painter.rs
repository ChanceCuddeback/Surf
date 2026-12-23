//! What gets drawn for each kind of value, without opening a window.

use crabsurf_view::{Canvas, Painter};
use embassy_time::{Duration, Instant};
use surf::{
    Sample, Uncertain,
    health::{Report, Status},
    kalman::{Estimate, Fused, Verdict},
    link::{Event, Receiver},
    nalgebra::{Matrix2, Vector2},
    ops::Crossing,
    pack::{Batch, Block},
    postcard_schema::Schema,
    serde::Serialize,
};

#[derive(Debug, Clone, PartialEq)]
enum Drawn {
    Time(f64),
    Number(String, f64),
    List(String, usize),
    Text(String, String, bool),
    Restart,
}

#[derive(Default)]
struct Paper(Vec<Drawn>);

impl Canvas for Paper {
    fn time(&mut self, seconds: f64) {
        self.0.push(Drawn::Time(seconds));
    }

    fn number(&mut self, path: &str, value: f64) {
        self.0.push(Drawn::Number(path.into(), value));
    }

    fn list(&mut self, path: &str, values: &[f64]) {
        self.0.push(Drawn::List(path.into(), values.len()));
    }

    fn text(&mut self, path: &str, text: &str, alarm: bool) {
        self.0.push(Drawn::Text(path.into(), text.into(), alarm));
    }

    fn restart(&mut self) {
        self.0.push(Drawn::Restart);
    }
}

fn number(path: &str, value: f64) -> Drawn {
    Drawn::Number(path.into(), value)
}

fn text(path: &str, text: &str, alarm: bool) -> Drawn {
    Drawn::Text(path.into(), text.into(), alarm)
}

/// Draws the values one second apart, starting at one second, and leaves out the times.
fn draw<T: Serialize + Schema>(values: impl IntoIterator<Item = T>) -> Vec<Drawn> {
    let mut painter = Painter::new(Paper::default());
    let sample = |(i, value)| Sample::new(Instant::from_secs(i), value);
    painter.samples("x", (1..).zip(values).map(sample)).unwrap();
    let drawn = painter.finish().0;
    let times = drawn.iter().filter(|d| matches!(d, Drawn::Time(_)));
    assert!(
        times.eq((1..)
            .map(|i| Drawn::Time(f64::from(i)))
            .take(times_in(&drawn))
            .collect::<Vec<_>>()
            .iter())
    );
    drawn
        .into_iter()
        .filter(|d| !matches!(d, Drawn::Time(_)))
        .collect()
}

fn times_in(drawn: &[Drawn]) -> usize {
    drawn.iter().filter(|d| matches!(d, Drawn::Time(_))).count()
}

#[test]
fn uncertain_values_get_a_band() {
    let expected = [
        number("x/value", 5.0),
        number("x/high", 6.0),
        number("x/low", 4.0),
    ];
    assert_eq!(
        draw([Uncertain {
            value: 5.0_f32,
            sigma: 0.5
        }]),
        expected
    );
}

#[test]
fn filters_show_their_state_and_every_sensor() {
    let estimate = Estimate::new(Vector2::new(1.0, 2.0), Matrix2::new(4.0, 0.5, 0.5, 0.25));
    let verdict = Verdict {
        sensor: 1,
        accepted: false,
        surprise: 9.0,
        lean: 3.0,
        values: 1,
    };
    let expected = [
        number("x/estimate/0/value", 1.0),
        number("x/estimate/0/high", 5.0),
        number("x/estimate/0/low", -3.0),
        number("x/estimate/1/value", 2.0),
        number("x/estimate/1/high", 3.0),
        number("x/estimate/1/low", 1.0),
        number("x/verdict/sensor_1/surprise", 9.0),
        number("x/verdict/sensor_1/lean", 3.0),
        text("x/verdict/sensor_1", "rejected", true),
    ];
    assert_eq!(draw([Fused { estimate, verdict }]), expected);
}

#[test]
fn bad_news_stands_out() {
    let report = |status| Report { sensor: 2, status };
    let expected = [
        text("x", "sensor 2: Healthy", false),
        text("x", "sensor 2: High", true),
    ];
    assert_eq!(
        draw([report(Status::Healthy), report(Status::High)]),
        expected
    );
}

#[test]
fn choices_are_shown_when_they_change() {
    let (up, down) = (Crossing::Rising, Crossing::Falling);
    let expected = ["Rising", "Falling", "Rising"].map(|t| text("x", t, false));
    assert_eq!(draw([up, up, up, down, up]), expected);
}

#[test]
fn unknown_types_are_taken_apart() {
    #[derive(Serialize, Schema)]
    #[serde(crate = "surf::serde")]
    struct Mine {
        speed: f32,
        on: bool,
        axes: [i16; 3],
        spectrum: [u8; 20],
        note: &'static str,
    }
    let mine = Mine {
        speed: 1.5,
        on: true,
        axes: [1, -2, 3],
        spectrum: [0; 20],
        note: "hi",
    };
    let expected = [
        number("x/speed", 1.5),
        number("x/on", 1.0),
        number("x/axes/0", 1.0),
        number("x/axes/1", -2.0),
        number("x/axes/2", 3.0),
        Drawn::List("x/spectrum".into(), 20),
        text("x/note", "hi", false),
    ];
    assert_eq!(draw([mine]), expected);
}

#[test]
fn batches_are_spread_over_time_in_real_units() {
    let mut batch = Batch::<[i16; 2], 4>::new(0.5);
    batch.push(Duration::from_ticks(0), [2, 4]);
    batch.push(Duration::from_millis(250), [6, -8]);
    let mut painter = Painter::new(Paper::default());
    painter
        .samples("x", [Sample::new(Instant::from_secs(3), batch)])
        .unwrap();
    let expected = [
        Drawn::Time(3.0),
        Drawn::Time(3.0),
        number("x/0", 1.0),
        number("x/1", 2.0),
        Drawn::Time(3.25),
        number("x/0", 3.0),
        number("x/1", -4.0),
    ];
    assert_eq!(painter.finish().0, expected);

    // Single numbers need no index, and long blocks become one picture.
    let mut batch = Batch::<u8, 4>::new(1.0);
    batch.push(Duration::from_ticks(0), 9);
    let mut painter = Painter::new(Paper::default());
    painter
        .samples("x", [Sample::new(Instant::from_secs(3), batch)])
        .unwrap();
    assert_eq!(painter.finish().0.last(), Some(&number("x", 9.0)));
    let block = Block::<u16, 100>::new(1.0, &[5; 100]).unwrap();
    assert_eq!(draw([block]), [Drawn::List("x".into(), 100)]);
}

#[test]
fn timing_errors_and_odd_names_are_handled() {
    let mut painter = Painter::new(Paper::default());
    let sample = Sample::new(Instant::from_millis(2_500), 7_u8);
    let sample = sample.give_or_take(Duration::from_millis(3));
    painter.samples("left wheel (rpm)", [sample]).unwrap();
    let expected = [
        Drawn::Time(2.5),
        number("left_wheel__rpm_", 7.0),
        number("timing_error_ms/left_wheel__rpm_", 3.0),
    ];
    assert_eq!(painter.finish().0, expected);
}

#[test]
fn trouble_with_the_link_is_shown() {
    let mut painter = Painter::new(Paper::default());
    let mut receiver = Receiver::new();
    // Joining in the middle of a frame is normal, more damage is not.
    receiver.feed(&[5, 5, 5, 0], |event| painter.event(&event));
    receiver.feed(&[5, 5, 5, 0], |event| painter.event(&event));
    painter.event(&Event::Missing(4));
    painter.event(&Event::Dropped(7));
    painter.event(&Event::Started { version: 1 });
    painter.event(&Event::Started { version: 2 });
    let expected = [
        text("link", "a frame was damaged", true),
        text("link", "4 frames got lost", true),
        text(
            "link",
            "the device dropped 7 records, the link is too slow",
            true,
        ),
        Drawn::Time(0.0),
        text("link", "firmware version 1 started", false),
        Drawn::Restart,
        Drawn::Time(0.0),
        text("link", "firmware version 2 started", true),
    ];
    assert_eq!(painter.finish().0, expected);
}
