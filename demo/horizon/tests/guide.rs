//! What the screen shows while the sensor is calibrated.

use embassy_time::Instant;
use embedded_graphics::{pixelcolor::Rgb565, prelude::*};
use horizon::{Director, Frame, Mounting, News, Outcome, Picture};
use motion::{
    attitude::{Attitude, AttitudeFilter, Noise},
    imu::{Calibrated, Calibration, Failure, Imu, Poses, Progress, Side},
};
use surf::{Either, Ride, Sample, control::Timed, nalgebra::Vector3, time::Heard};

const STRAIGHT: Mounting = Mounting::new([[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
/// The sensor's y axis points right, its z axis to the near edge, and its x axis into the board.
const TURNED: Mounting = Mounting::new([[0, 1, 0], [0, 0, -1], [-1, 0, 0]]);

fn level(ms: u64) -> Sample<Attitude<f32>> {
    let reading = Imu::from_dps_and_g([0.0; 3], [0.0, 0.0, 1.0]);
    let sample = Sample::new(Instant::from_millis(ms), reading);
    Timed::new(AttitudeFilter::new(Noise::default()))
        .ride(sample)
        .unwrap()
}

fn poses(seen: &[Side]) -> Poses {
    Poses {
        sides: Side::ALL.map(|side| seen.contains(&side)),
        taken: seen.len() as u8,
        wanted: 6,
    }
}

const fn news(ms: u64, progress: Progress<f32>) -> Heard<News> {
    Heard::Item(Either::Second(Sample::new(
        Instant::from_millis(ms),
        progress,
    )))
}

fn frame(picture: &Picture) -> Frame {
    let mut frame = Frame::new();
    picture.draw(&mut frame);
    frame
}

fn is_green(frame: &Frame, x: usize, y: usize) -> bool {
    let color = frame.pixel(x, y).unwrap();
    color.g() > 40 && color.r() < 10 && color.b() < 10
}

#[test]
fn a_reading_is_turned_with_the_sensor() {
    // The right edge points up, so the sensor feels gravity along y.
    let raw = Imu::from_dps_and_g([1.0, 2.0, 3.0], [0.0, 1.0, 0.0]);
    let turned = TURNED.turn(raw);
    assert!((turned.accel.normalize() - Vector3::x()).norm() < 1e-6);
    let degrees = turned.gyro.map(f32::to_degrees);
    assert!((degrees - Vector3::new(2.0, -3.0, -1.0)).norm() < 1e-5);
}

#[test]
#[should_panic(expected = "a sign is wrong")]
fn a_mirrored_sensor_is_refused() {
    let _ = Mounting::new([[1, 0, 0], [0, 1, 0], [0, 0, -1]]);
}

#[test]
#[should_panic(expected = "each row")]
fn a_crooked_sensor_is_refused() {
    let _ = Mounting::new([[1, 1, 0], [0, 1, 0], [0, 0, 1]]);
}

#[test]
fn each_side_lights_up_its_own_mark() {
    // In the device's order: right, left, far, near, screen up, screen down.
    let marks = [
        (228, 119),
        (10, 119),
        (119, 10),
        (119, 228),
        (62, 108),
        (62, 136),
    ];
    let straight = Side::ALL;
    // By hand, from the comment at `TURNED`.
    let turned = [
        Side::YUp,
        Side::YDown,
        Side::ZDown,
        Side::ZUp,
        Side::XDown,
        Side::XUp,
    ];
    for (mounting, sides) in [(STRAIGHT, straight), (TURNED, turned)] {
        for (i, side) in sides.into_iter().enumerate() {
            let mut director = Director::new(mounting);
            let picture = director.ride(news(0, Progress::Waiting(poses(&[side]))));
            let frame = frame(&picture.unwrap());
            for (j, (x, y)) in marks.into_iter().enumerate() {
                assert_eq!(is_green(&frame, x, y), i == j, "{side:?}, mark {j}");
            }
        }
    }
}

#[test]
fn it_goes_back_to_the_horizon() {
    let mut director = Director::new(STRAIGHT);
    let mut seen = |ms| {
        director
            .ride(Heard::Item(Either::First(level(ms))))
            .unwrap()
    };
    assert!(matches!(seen(0), Picture::Horizon(_)));

    let guide = director
        .ride(news(10, Progress::Waiting(poses(&[]))))
        .unwrap();
    assert!(matches!(guide, Picture::Guide(_)));
    let mut seen = |ms| {
        director
            .ride(Heard::Item(Either::First(level(ms))))
            .unwrap()
    };
    // As long as it takes.
    assert_eq!(seen(20), guide);
    assert_eq!(seen(60_000), guide);

    let mut calibration = Calibration::none();
    calibration.gyro_offset = Vector3::new(0.0, -2.0_f32.to_radians(), 0.0);
    calibration.accel_offset = Vector3::new(0.5, 0.0, -0.25);
    let done = Progress::Done(Calibrated {
        calibration,
        sigma: Calibration::none(),
    });
    let outcome = director.ride(news(70_000, done)).unwrap();
    let Picture::Outcome(Outcome::Done { turn, push }) = outcome else {
        panic!("{outcome:?}");
    };
    assert!((turn - 2.0).abs() < 1e-5 && (push - 0.5).abs() < 1e-6);
    let mut seen = |ms| {
        director
            .ride(Heard::Item(Either::First(level(ms))))
            .unwrap()
    };
    assert_eq!(seen(73_999), outcome);
    assert!(matches!(seen(74_000), Picture::Horizon(_)));
    assert!(matches!(seen(74_005), Picture::Horizon(_)));
}

#[test]
fn starting_again_replaces_the_outcome() {
    let mut director = Director::new(STRAIGHT);
    director.ride(news(0, Progress::Failed(Failure::TooSlow)));
    let guide = director
        .ride(news(1_000, Progress::Waiting(poses(&[]))))
        .unwrap();
    let later = director.ride(Heard::Item(Either::First(level(5_000))));
    assert_eq!(later, Some(guide));
}

#[test]
fn without_a_sensor_nothing_else_counts() {
    let mut director = Director::new(STRAIGHT);
    director.ride(news(0, Progress::Waiting(poses(&[]))));
    assert_eq!(director.ride(Heard::Silent), Some(Picture::NoSignal));
}

#[test]
fn all_outcomes_can_be_told_apart() {
    let mut pictures = vec![Picture::NoSignal];
    for failure in [Failure::TooSlow, Failure::Turning, Failure::NotGravity] {
        pictures.push(Picture::Outcome(Outcome::Failed(failure)));
    }
    let (turn, push) = (-999.9, 99.99);
    pictures.push(Picture::Outcome(Outcome::Done { turn, push }));
    let frames: Vec<_> = pictures.iter().map(frame).collect();
    for (i, a) in frames.iter().enumerate() {
        for b in &frames[..i] {
            assert_ne!(a.bytes(), b.bytes());
        }
    }
    // Red means bad.
    assert_eq!(frames[1].pixel(60, 66), Some(Rgb565::RED));
    assert!(is_green(&frames[4], 60, 66));
}
