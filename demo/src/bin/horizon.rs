//! Shows what the board's screen would show, without the board.
//!
//! `cargo run --bin horizon` moves a simulated board around for 14 seconds, feeds its
//! noisy sensors to the attitude filter, and writes six moments of the screen to `horizon.png`.

use std::{f64::consts::TAU, fs::File, io::BufWriter};

use embassy_time::Instant;
use embedded_graphics::pixelcolor::RgbColor as _;
use horizon::{Frame, SIZE, View, draw_no_signal};
use surf::{
    Ride, Sample,
    attitude::{AttitudeFilter, Noise},
    imu::{GRAVITY, Imu},
    nalgebra::{Rotation3, Vector3},
};

/// Readings per second, as on the board.
const RATE: u32 = 200;

/// How the board is held at some time in seconds: how far the far edge is raised, and how far the
/// right side is lowered, in rad.
fn held(t: f64) -> (f64, f64) {
    let ramp = |from: f64, to: f64| ((t - from) / (to - from)).clamp(0.0, 1.0);
    // Smooth at both ends.
    let smooth = |part: f64| part * part * (3.0 - 2.0 * part);
    let pitch = 15.0 * smooth(ramp(2.0, 4.0)) - 35.0 * smooth(ramp(7.0, 9.0));
    let roll = 30.0 * smooth(ramp(4.5, 6.5)) - 75.0 * smooth(ramp(9.5, 11.5));
    (pitch.to_radians(), roll.to_radians())
}

/// Turns directions as the board sees them into directions in the room.
fn turned(t: f64) -> Rotation3<f64> {
    let (pitch, roll) = held(t);
    Rotation3::from_axis_angle(&Vector3::x_axis(), pitch)
        * Rotation3::from_axis_angle(&Vector3::y_axis(), roll)
}

/// Noise that looks random but is the same every time.
struct Rng(u64);

impl Rng {
    /// Standard normal, as the sum of twelve uniform numbers.
    fn normal(&mut self) -> f64 {
        let mut sum = -6.0;
        for _ in 0..12 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            sum += (self.0 >> 11) as f64 / (1_u64 << 53) as f64;
        }
        sum
    }

    fn vector(&mut self, sigma: f64) -> Vector3<f64> {
        Vector3::new(self.normal(), self.normal(), self.normal()) * sigma
    }
}

/// What the sensor would report, with the noise and offsets of a cheap one and a shaking hand.
fn reading(t: f64, rng: &mut Rng) -> Imu<f32> {
    let step = 1e-4;
    let turn = turned(t - step).inverse() * turned(t + step);
    let gyro = turn.scaled_axis() / (2.0 * step);
    let bias = Vector3::new(2.0_f64, -3.0, 1.0).map(f64::to_radians);
    let shaking = Vector3::new((9.0 * TAU * t).sin(), (7.0 * TAU * t).sin(), 0.0) * 0.8;
    let accel = turned(t).inverse() * (Vector3::z() * GRAVITY + shaking);
    Imu {
        gyro: (gyro + bias + rng.vector(0.004)).cast(),
        accel: (accel + rng.vector(0.05)).cast(),
    }
}

/// Puts a frame into a picture of several, cut to the round screen.
fn paste(frame: &Frame, sheet: &mut [u8], width: usize, left: usize, top: usize) {
    let middle = (SIZE as f32 - 1.0) / 2.0;
    for y in 0..SIZE {
        for x in 0..SIZE {
            let away = (x as f32 - middle).hypot(y as f32 - middle);
            let Some(color) = frame.pixel(x, y).filter(|_| away < SIZE as f32 / 2.0) else {
                continue;
            };
            let at = ((top + y) * width + left + x) * 3;
            // From 5, 6 and 5 bits to 8 each.
            let wide = |part: u8, most: u8| (u16::from(part) * 255 / u16::from(most)) as u8;
            sheet[at] = wide(color.r(), 31);
            sheet[at + 1] = wide(color.g(), 63);
            sheet[at + 2] = wide(color.b(), 31);
        }
    }
}

fn main() -> anyhow::Result<()> {
    let mut filter = AttitudeFilter::new(Noise::default());
    let mut rng = Rng(0x1234_5678_9ABC_DEF1);
    let mut frame = Frame::new();
    let gap = 16;
    let (width, height) = (3 * (SIZE + gap) + gap, 2 * (SIZE + gap) + gap);
    let mut sheet = vec![40; width * height * 3];
    let mut shown = 0;
    let mut paste_next = |frame: &Frame| {
        let (column, row) = (shown % 3, shown / 3);
        let place = |n: usize| gap + n * (SIZE + gap);
        paste(frame, &mut sheet, width, place(column), place(row));
        shown += 1;
    };

    println!("  time   pitch (true)    roll (true)");
    for i in 0..14 * RATE {
        let t = f64::from(i) / f64::from(RATE);
        let at = Instant::from_micros(u64::from(i) * 1_000_000 / u64::from(RATE));
        let Some(seen) = filter.ride(Sample::new(at, reading(t, &mut rng))) else {
            continue;
        };
        if [1, 5, 7, 10, 13].map(|s| s * RATE).contains(&i) {
            let view = View::new(seen.value.up());
            let (pitch, roll) = held(t);
            println!(
                "{t:5.1} s  {:5.1}° ({:5.1}°)  {:5.1}° ({:5.1}°)",
                view.pitch,
                pitch.to_degrees(),
                view.roll.unwrap_or(f32::NAN),
                roll.to_degrees()
            );
            view.draw(&mut frame);
            paste_next(&frame);
        }
    }
    draw_no_signal(&mut frame);
    paste_next(&frame);

    let file = BufWriter::new(File::create("horizon.png")?);
    let mut encoder = png::Encoder::new(file, width as u32, height as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.write_header()?.write_image_data(&sheet)?;
    println!("Look at horizon.png.");
    Ok(())
}
