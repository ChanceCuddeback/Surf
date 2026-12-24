use core::{convert::Infallible, fmt::Write as _};

use embassy_time::{Duration, Instant};
use embedded_graphics::{
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle, Triangle},
};
use motion::{
    attitude::Attitude,
    imu::{Failure, Progress},
};
use surf::{Either, Ride, Sample, time::Heard};

use crate::{Frame, Mounting, SIZE, View, centered, draw_no_signal};

const DONE: Rgb565 = Rgb565::new(4, 45, 6);
const MISSING: Rgb565 = Rgb565::new(9, 18, 9);

/// One picture for the screen.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Picture {
    /// How the device is held.
    Horizon(View),
    /// What is left to do for a calibration.
    Guide(Guide),
    /// How a calibration ended.
    Outcome(Outcome),
    /// Nobody knows how the device is held.
    NoSignal,
}

impl Picture {
    /// Draws over the whole frame.
    pub fn draw(&self, frame: &mut Frame) {
        // Drawing into memory cannot fail.
        let Ok(()) = match self {
            Self::Horizon(view) => {
                view.draw(frame);
                Ok(())
            }
            Self::Guide(guide) => guide.draw(frame),
            Self::Outcome(outcome) => outcome.draw(frame),
            Self::NoSignal => {
                draw_no_signal(frame);
                Ok(())
            }
        };
    }
}

/// Shows which sides of the device still have to point up for a calibration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Guide {
    /// Right, left, far edge, near edge, screen up, screen down.
    sides: [bool; 6],
    taken: u8,
    wanted: u8,
}

impl Guide {
    fn draw(self, frame: &mut Frame) -> Result<(), Infallible> {
        clear(frame);
        centered("HOLD EACH SIDE", Point::new(119, 62), Rgb565::WHITE, frame)?;
        centered("UP AND STILL", Point::new(119, 84), Rgb565::WHITE, frame)?;

        let [right, left, far, near, up, down] = self.sides;
        let color = |done| if done { DONE } else { MISSING };
        for (label, y, done) in [("SCREEN UP", 116, up), ("SCREEN DOWN", 144, down)] {
            let at = Point::new(119, y);
            Rectangle::with_center(at, Size::new(124, 24))
                .into_styled(PrimitiveStyle::with_fill(color(done)))
                .draw(frame)?;
            centered(label, at, Rgb565::WHITE, frame)?;
        }
        // An arrow at each edge.
        for (out, done) in [
            (Point::new(1, 0), right),
            (Point::new(-1, 0), left),
            (Point::new(0, -1), far),
            (Point::new(0, 1), near),
        ] {
            let middle = Point::new(119, 119);
            let along = Point::new(out.y, out.x);
            Triangle::new(
                middle + out * 116,
                middle + out * 88 + along * 24,
                middle + out * 88 - along * 24,
            )
            .into_styled(PrimitiveStyle::with_fill(color(done)))
            .draw(frame)?;
        }

        let mut text = heapless::String::<16>::new();
        // Always short enough.
        let _ = write!(text, "{} OF {}", self.taken, self.wanted);
        centered(&text, Point::new(119, 176), Rgb565::WHITE, frame)
    }
}

/// How a calibration ended.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outcome {
    /// It worked. These are the largest offsets of the two sensors, in °/s and m/s².
    Done {
        /// Of the gyroscope.
        turn: f32,
        /// Of the accelerometer.
        push: f32,
    },
    /// It did not work, and what was there before still counts.
    Failed(Failure),
}

impl Outcome {
    fn draw(&self, frame: &mut Frame) -> Result<(), Infallible> {
        clear(frame);
        let mut second = heapless::String::<20>::new();
        let mut third = heapless::String::<20>::new();
        // They are always short enough.
        let (color, first) = match self {
            Self::Done { turn, push } => {
                let _ = write!(second, "GYRO {turn:.1}°/s");
                let _ = write!(third, "ACCEL {push:.2}m/s²");
                (DONE, "CALIBRATED")
            }
            Self::Failed(failure) => {
                let _ = second.push_str(match failure {
                    Failure::TooSlow => "TOOK TOO LONG",
                    Failure::Turning => "IT WAS TURNING",
                    Failure::NotGravity => "IT WAS PUSHED",
                    _ => "TRY AGAIN",
                });
                let _ = third.push_str("NOTHING CHANGED");
                (Rgb565::RED, "FAILED")
            }
        };
        let at = |y| Point::new(119, y);
        Rectangle::with_center(at(78), Size::new(130, 32))
            .into_styled(PrimitiveStyle::with_fill(color))
            .draw(frame)?;
        centered(first, at(78), Rgb565::WHITE, frame)?;
        centered(&second, at(118), Rgb565::WHITE, frame)?;
        centered(&third, at(146), Rgb565::WHITE, frame)
    }
}

fn clear(frame: &mut Frame) {
    frame.split_rows(|_| (SIZE, Rgb565::BLACK, Rgb565::BLACK));
}

/// How long the outcome of a calibration stays on the screen.
const OUTCOME: Duration = Duration::from_secs(4);

/// Anything that can change what the screen shows: how the device is held, or how a calibration is
/// going.
pub type News = Either<Sample<Attitude<f32>>, Sample<Progress<f32>>>;

/// Decides what to show, as logic for the rider of the screen.
///
/// The input is a `Timeout` around a `Merge` of the attitude and of the calibration's progress.
/// Silence means that the sensor is gone, whatever else is going on.
#[derive(Clone, Copy, Debug)]
pub struct Director {
    mounting: Mounting,
    calibration: Option<Picture>,
    until: Option<Instant>,
}

impl Director {
    /// `mounting` translates between the sensor's sides and those of the device.
    #[must_use]
    pub const fn new(mounting: Mounting) -> Self {
        Self {
            mounting,
            calibration: None,
            until: None,
        }
    }
}

impl Ride<Heard<News>> for Director {
    type Out = Picture;

    fn ride(&mut self, heard: Heard<News>) -> Option<Picture> {
        Some(match heard {
            Heard::Silent => Picture::NoSignal,
            Heard::Item(Either::First(attitude)) => {
                if self.until.is_some_and(|until| attitude.at >= until) {
                    self.calibration = None;
                    self.until = None;
                }
                let horizon = || Picture::Horizon(View::new(attitude.value.up()));
                self.calibration.unwrap_or_else(horizon)
            }
            Heard::Item(Either::Second(progress)) => {
                let picture = match progress.value {
                    Progress::Waiting(poses) => Picture::Guide(Guide {
                        sides: self.mounting.sides(&poses),
                        taken: poses.taken,
                        wanted: poses.wanted,
                    }),
                    Progress::Done(found) => Picture::Outcome(Outcome::Done {
                        turn: found.calibration.gyro_offset.amax().to_degrees(),
                        push: found.calibration.accel_offset.amax(),
                    }),
                    Progress::Failed(failure) => Picture::Outcome(Outcome::Failed(failure)),
                };
                let ended = matches!(picture, Picture::Outcome(_));
                self.until = ended.then(|| progress.at + OUTCOME);
                self.calibration = Some(picture);
                picture
            }
        })
    }
}
