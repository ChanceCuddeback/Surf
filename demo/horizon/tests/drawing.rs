//! The picture, compared with where sky and ground have to be.

use embassy_time::Instant;
use embedded_graphics::{pixelcolor::Rgb565, prelude::*};
use horizon::{Frame, SIZE, View, draw_no_signal};
use motion::{
    attitude::{AttitudeFilter, Noise},
    imu::Imu,
};
use surf::{Ride, Sample, control::Timed, nalgebra::Vector3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Seen {
    Sky,
    Ground,
    Other,
}

/// What a pixel shows, counted from the middle with y to the top.
fn seen(frame: &Frame, right: i32, above: i32) -> Seen {
    let half = i32::try_from(SIZE / 2).unwrap();
    let (x, y) = (
        usize::try_from(half + right).unwrap(),
        usize::try_from(half - above).unwrap(),
    );
    let color = frame.pixel(x, y).unwrap();
    let (r, b) = (color.r(), color.b());
    // The instruments are white, yellow or black.
    if b > 20 && r < 8 {
        Seen::Sky
    } else if r > 10 && b < 8 && (10..30).contains(&color.g()) {
        Seen::Ground
    } else {
        Seen::Other
    }
}

/// The picture for a reading of the accelerometer in multiples of gravity.
fn lying_still(accel: [f32; 3]) -> (View, Frame) {
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    let reading = Imu::from_dps_and_g([0.0; 3], accel);
    let attitude = filter.ride(Sample::new(Instant::from_millis(0), reading));
    let view = View::new(attitude.unwrap().value.up());
    let mut frame = Frame::new();
    view.draw(&mut frame);
    (view, frame)
}

#[test]
fn flat_on_the_table_is_level() {
    let (view, frame) = lying_still([0.0, 0.0, 1.0]);
    assert!(view.pitch.abs() < 1e-3 && view.roll.unwrap().abs() < 1e-3);
    for right in [-100, -50, 50, 100] {
        assert_eq!(seen(&frame, right, 10), Seen::Sky);
        assert_eq!(seen(&frame, right, -10), Seen::Ground);
    }
}

#[test]
fn raising_the_far_edge_shows_more_sky() {
    // The y axis points up a bit, so it feels part of gravity: sin and cos of 20 degrees.
    let (view, frame) = lying_still([0.0, 0.342, 0.94]);
    assert!((view.pitch - 20.0).abs() < 0.1, "{view:?}");
    // The horizon is 60 pixels below the middle.
    for right in [-90, 90] {
        assert_eq!(seen(&frame, right, -50), Seen::Sky);
        assert_eq!(seen(&frame, right, -70), Seen::Ground);
    }
}

#[test]
fn lowering_the_right_side_lets_the_ground_rise_there() {
    // The x axis points down a bit, so it feels gravity with the other sign.
    let (view, frame) = lying_still([-0.5, 0.0, 0.866]);
    assert!((view.roll.unwrap() - 30.0).abs() < 0.1, "{view:?}");
    // At 100 pixels to the side, the horizon is 100 * tan(30°) = 58 pixels higher or lower.
    for (right, above, expected) in [
        (100, 45, Seen::Ground),
        (90, 65, Seen::Sky),
        (-100, -45, Seen::Sky),
        (-90, -65, Seen::Ground),
    ] {
        assert_eq!(seen(&frame, right, above), expected, "{right} {above}");
    }
}

#[test]
fn upside_down_the_ground_is_on_top() {
    let (view, frame) = lying_still([0.0, 0.0, -1.0]);
    assert!((view.roll.unwrap().abs() - 180.0).abs() < 0.1, "{view:?}");
    assert_eq!(seen(&frame, 50, 40), Seen::Ground);
    assert_eq!(seen(&frame, 50, -40), Seen::Sky);
}

#[test]
fn standing_up_there_is_no_roll() {
    let (view, frame) = lying_still([0.0, 1.0, 0.0]);
    assert!(
        (view.pitch - 90.0).abs() < 0.1 && view.roll.is_none(),
        "{view:?}"
    );
    assert_eq!(seen(&frame, 50, -40), Seen::Sky);
}

#[test]
fn every_direction_matches_the_formula() {
    let mut frame = Frame::new();
    for i in 0..500_u16 {
        // Spread evenly over a sphere.
        let z = 1.0 - (f32::from(i) + 0.5) / 250.0;
        let around = f32::from(i) * 2.399_963;
        let size = (1.0 - z * z).sqrt();
        let view = View::new(Vector3::new(size * around.cos(), size * around.sin(), z));
        view.draw(&mut frame);
        let Some(roll) = view.roll else { continue };
        let (sin, cos) = roll.to_radians().sin_cos();
        for right in (-100..=100_i16).step_by(7) {
            for above in (-60..=60_i16).step_by(7) {
                // Rolling to the right turns the world to the left.
                let height = -sin * f32::from(right) + cos * f32::from(above) + 3.0 * view.pitch;
                let expected = match height {
                    h if h > 3.0 => Seen::Sky,
                    h if h < -3.0 => Seen::Ground,
                    _ => continue,
                };
                let seen = seen(&frame, right.into(), above.into());
                assert!(
                    seen == expected || seen == Seen::Other,
                    "{view:?} at {right} {above} shows {seen:?}"
                );
            }
        }
    }
}

#[test]
fn nonsense_does_not_crash_it() {
    let mut frame = Frame::new();
    for bad in [f32::NAN, f32::INFINITY, 0.0, 1e30] {
        View::new(Vector3::repeat(bad)).draw(&mut frame);
    }
}

#[test]
fn an_old_horizon_does_not_stay() {
    let (_, mut frame) = lying_still([0.0, 0.0, 1.0]);
    draw_no_signal(&mut frame);
    for right in (-119..119).step_by(3) {
        for above in (-119..119).step_by(3) {
            assert_eq!(seen(&frame, right, above), Seen::Other);
        }
    }
    assert_eq!(frame.pixel(60, 60), Some(Rgb565::RED));
}

#[test]
fn pixels_are_sent_with_the_high_byte_first() {
    let mut frame = Frame::new();
    let Ok(()) = frame.draw_iter([
        Pixel(Point::new(1, 2), Rgb565::RED),
        Pixel(Point::new(-1, 0), Rgb565::RED),
        Pixel(Point::new(240, 0), Rgb565::RED),
    ]);
    let start = (2 * SIZE + 1) * 2;
    assert_eq!(frame.bytes()[start..start + 2], [0xF8, 0x00]);
    assert_eq!(frame.bytes().iter().filter(|b| **b != 0).count(), 1);
    assert_eq!(frame.bytes().len(), 115_200);
}
