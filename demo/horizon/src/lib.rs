//! An artificial horizon for a round screen of 240 × 240 pixels.
//!
//! It draws into memory and knows nothing about hardware, so that you can look at it and test it
//! on a computer. `boards/esp32-s3-lcd-1.28` shows it on a real screen.
//!
//! The device's axes are x to the right, y away from you and z out of the screen, when it lies on
//! a table in front of you. Lying flat is level.
//!
//! [`Director`] decides what to show: the horizon, a guide while the sensor is calibrated, or a red
//! cross if there is nothing to show.

#![no_std]

mod guide;
mod mounting;

pub use guide::{Director, Guide, News, Outcome, Picture};
pub use mounting::Mounting;

use core::{convert::Infallible, fmt::Write as _};

use embedded_graphics::{
    mono_font::{MonoTextStyle, iso_8859_1::FONT_10X20},
    pixelcolor::{Rgb565, raw::ToBytes as _},
    prelude::*,
    primitives::{Line, PrimitiveStyle, PrimitiveStyleBuilder, Rectangle, Triangle},
    text::{Alignment, Baseline, Text, TextStyleBuilder},
};
use surf::nalgebra::{ComplexField, RealField, Vector2, Vector3};

/// The width and height of the screen in pixels.
pub const SIZE: usize = 240;

/// The middle lies between four pixels.
const MIDDLE: f32 = (SIZE as f32 - 1.0) / 2.0;

/// How far the horizon moves for each degree.
const PIXELS_PER_DEGREE: f32 = 3.0;

const SKY: Rgb565 = Rgb565::new(4, 28, 25);
const GROUND: Rgb565 = Rgb565::new(15, 18, 3);
const PLANE: Rgb565 = Rgb565::YELLOW;

/// A picture in the format that the screen expects: 2 bytes per pixel, row by row.
#[derive(Clone, Debug)]
pub struct Frame {
    bytes: [u8; SIZE * SIZE * 2],
}

impl Default for Frame {
    fn default() -> Self {
        Self::new()
    }
}

impl Frame {
    /// A black picture. It takes 115 kB, so keep it in a `static`.
    #[must_use]
    #[expect(
        clippy::large_stack_arrays,
        reason = "in a `static`, it never is on the stack"
    )]
    pub const fn new() -> Self {
        Self {
            bytes: [0; SIZE * SIZE * 2],
        }
    }

    /// What to send to the screen.
    #[must_use]
    pub const fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// The color at a position, or `None` outside of the picture.
    #[must_use]
    pub fn pixel(&self, x: usize, y: usize) -> Option<Rgb565> {
        let start = (y * SIZE + x) * 2;
        let bytes = self.bytes.get(start..start + 2).filter(|_| x < SIZE)?;
        let raw = u16::from_be_bytes([bytes[0], bytes[1]]);
        Some(embedded_graphics::pixelcolor::raw::RawU16::new(raw).into())
    }

    /// Fills everything. For each row, `split` gives a column and the colors left and right of it.
    ///
    /// Row by row this takes a fraction of the time that single pixels would, which matters
    /// because nothing else runs meanwhile.
    fn split_rows(&mut self, split: impl Fn(usize) -> (usize, Rgb565, Rgb565)) {
        let (rows, _) = self.bytes.as_chunks_mut::<{ SIZE * 2 }>();
        for (y, row) in rows.iter_mut().enumerate() {
            let (column, left, right) = split(y);
            let (before, after) = row.split_at_mut(column.min(SIZE) * 2);
            for (part, color) in [(before, left), (after, right)] {
                let color = color.to_be_bytes();
                part.as_chunks_mut().0.fill(color);
            }
        }
    }
}

impl OriginDimensions for Frame {
    fn size(&self) -> Size {
        Size::new(SIZE as u32, SIZE as u32)
    }
}

impl DrawTarget for Frame {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Infallible>
    where
        I: IntoIterator<Item = Pixel<Rgb565>>,
    {
        for Pixel(at, color) in pixels {
            let (Ok(x), Ok(y)) = (usize::try_from(at.x), usize::try_from(at.y)) else {
                continue;
            };
            if x < SIZE && y < SIZE {
                let start = (y * SIZE + x) * 2;
                self.bytes[start..start + 2].copy_from_slice(&color.to_be_bytes());
            }
        }
        Ok(())
    }
}

/// The pixel at a position. Chips have no rounding in `core`, so it comes from `nalgebra`.
fn nearest(x: f32, y: f32) -> Point {
    let round = |n| ComplexField::round(n) as i32;
    Point::new(round(x), round(y))
}

/// What the horizon has to show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    /// How far the far edge is raised, in degrees.
    pub pitch: f32,
    /// How far the right side is lowered, in degrees. `None` if the device stands so steeply that
    /// this means nothing.
    pub roll: Option<f32>,
    /// Up in the room as seen on the screen, with y to the top. Its length is 1.
    up: Vector2<f32>,
}

impl View {
    /// `up` is the direction of up in the device's axes, with a length of 1.
    #[must_use]
    pub fn new(up: Vector3<f32>) -> Self {
        let across = Vector2::new(up.x, up.z);
        let size = across.norm();
        let steep = size < 0.1;
        Self {
            pitch: RealField::atan2(up.y, size).to_degrees(),
            roll: (!steep).then(|| RealField::atan2(-up.x, up.z).to_degrees()),
            // Any direction will do if there is none.
            up: across.try_normalize(1e-6).unwrap_or_else(Vector2::y),
        }
    }

    /// Draws the horizon over the whole picture.
    pub fn draw(&self, frame: &mut Frame) {
        // How far a pixel is above the horizon, in pixels: a straight line over the screen.
        let raised = self.pitch * PIXELS_PER_DEGREE;
        frame.split_rows(|y| {
            let left = -MIDDLE * self.up.x + (MIDDLE - y as f32) * self.up.y + raised;
            if self.up.x.abs() < 1e-3 {
                let color = if left > 0.0 { SKY } else { GROUND };
                return (SIZE, color, color);
            }
            // `as` limits it to 0 or more.
            let column = ComplexField::ceil(-left / self.up.x) as usize;
            if self.up.x > 0.0 {
                (column, GROUND, SKY)
            } else {
                (column, SKY, GROUND)
            }
        });

        // Drawing into memory cannot fail.
        let Ok(()) = self.draw_ladder(frame);
        let Ok(()) = self.draw_bank(frame);
        let Ok(()) = draw_plane(frame);
        let Ok(()) = self.draw_numbers(frame);
    }

    /// The position of something `along` the horizon and `above` it, in pixels from the middle.
    fn place(&self, along: f32, above: f32) -> Point {
        let right = Vector2::new(self.up.y, -self.up.x);
        let at = right * along + self.up * above;
        nearest(MIDDLE + at.x, MIDDLE - at.y)
    }

    /// The horizon, and a line for every 10 degrees above and below.
    fn draw_ladder(&self, frame: &mut Frame) -> Result<(), Infallible> {
        for tens in -9_i32..=9 {
            let above = (tens as f32 * 10.0 - self.pitch) * PIXELS_PER_DEGREE;
            let (half, width) = match tens {
                0 => (120.0, 3),
                _ if tens % 3 == 0 => (32.0, 2),
                _ => (18.0, 2),
            };
            // Leave room for the scale at the edge and for the numbers.
            if tens != 0 && above.abs() > 66.0 {
                continue;
            }
            Line::new(self.place(-half, above), self.place(half, above))
                .into_styled(PrimitiveStyle::with_stroke(Rgb565::WHITE, width))
                .draw(frame)?;
        }
        Ok(())
    }

    /// A scale for the roll at the edge, and an arrow that stays up.
    fn draw_bank(&self, frame: &mut Frame) -> Result<(), Infallible> {
        for degrees in [
            -60.0_f32, -45.0, -30.0, -20.0, -10.0, 0.0, 10.0, 20.0, 30.0, 45.0, 60.0,
        ] {
            let long = degrees % 30.0 == 0.0;
            let (sin, cos) = ComplexField::sin_cos(degrees.to_radians());
            let at = |radius: f32| nearest(MIDDLE + sin * radius, MIDDLE - cos * radius);
            Line::new(at(119.0), at(if long { 106.0 } else { 111.0 }))
                .into_styled(PrimitiveStyle::with_stroke(Rgb565::WHITE, 2))
                .draw(frame)?;
        }
        if self.roll.is_some() {
            Triangle::new(
                self.place(0.0, 104.0),
                self.place(-8.0, 90.0),
                self.place(8.0, 90.0),
            )
            .into_styled(PrimitiveStyle::with_fill(PLANE))
            .draw(frame)?;
        }
        Ok(())
    }

    fn draw_numbers(&self, frame: &mut Frame) -> Result<(), Infallible> {
        let mut text = heapless::String::<24>::new();
        // It is always short enough.
        // Adding 0 turns "-0" into "+0".
        let whole = |degrees| ComplexField::round(degrees) + 0.0;
        let _ = write!(text, "P{:+4.0}°  ", whole(self.pitch));
        let _ = match self.roll {
            Some(roll) => write!(text, "R{:+4.0}°", whole(roll)),
            None => write!(text, "R ---°"),
        };
        let place = Point::new(MIDDLE as i32, 204);
        Rectangle::with_center(place, Size::new(146, 22))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::BLACK))
            .draw(frame)?;
        centered(&text, place, Rgb565::WHITE, frame)
    }
}

/// The device itself: two wings and a dot, always in the middle.
fn draw_plane(frame: &mut Frame) -> Result<(), Infallible> {
    let style = PrimitiveStyleBuilder::new().fill_color(PLANE).build();
    let edge = PrimitiveStyleBuilder::new()
        .fill_color(Rgb565::BLACK)
        .build();
    let parts = [
        (Point::new(60, 120), Size::new(44, 5)),
        (Point::new(180, 120), Size::new(44, 5)),
        (Point::new(120, 120), Size::new(7, 7)),
    ];
    // All edges first, so that the horizon does not blend with them.
    for (at, size) in parts {
        Rectangle::with_center(at, size + Size::new(4, 4))
            .into_styled(edge)
            .draw(frame)?;
        Rectangle::with_center(at, size)
            .into_styled(style)
            .draw(frame)?;
    }
    Ok(())
}

fn centered(text: &str, at: Point, color: Rgb565, frame: &mut Frame) -> Result<(), Infallible> {
    let style = TextStyleBuilder::new()
        .alignment(Alignment::Center)
        .baseline(Baseline::Middle)
        .build();
    let font = MonoTextStyle::new(&FONT_10X20, color);
    Text::with_text_style(text, at, font, style).draw(frame)?;
    Ok(())
}

/// Draws a red cross over the whole picture, for when nobody knows where up is.
///
/// A horizon that stands still looks the same as one that is right, so never leave an old one.
pub fn draw_no_signal(frame: &mut Frame) {
    frame.split_rows(|_| (SIZE, Rgb565::BLACK, Rgb565::BLACK));
    let end = 204;
    let style = PrimitiveStyle::with_stroke(Rgb565::RED, 6);
    let lines = [
        Line::new(Point::new(36, 36), Point::new(end, end)),
        Line::new(Point::new(36, end), Point::new(end, 36)),
    ];
    for line in lines {
        let Ok(()) = line.into_styled(style).draw(frame);
    }
    let middle = Point::new(MIDDLE as i32, MIDDLE as i32);
    let Ok(()) = Rectangle::with_center(middle, Size::new(120, 28))
        .into_styled(PrimitiveStyle::with_fill(Rgb565::BLACK))
        .draw(frame);
    let Ok(()) = centered("NO SENSOR", middle, Rgb565::WHITE, frame);
}
