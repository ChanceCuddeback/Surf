//! Shows what the board's screen would show, without the board.
//!
//! `cargo run --bin horizon` moves a simulated board around, feeds its noisy sensors to the attitude
//! filter, and writes six moments of the screen to `horizon.png`. Then it gives the sensors larger
//! errors and calibrates them. That is in `calibration.png`.

use std::{
    f64::consts::{PI, TAU},
    fs::File,
    io::BufWriter,
};

use embassy_time::Instant;
use embedded_graphics::pixelcolor::RgbColor as _;
use horizon::{Director, Frame, Mounting, News, Picture, SIZE, View};
use motion::{
    Calibrate, Compensate, Leveler, Start,
    attitude::{AttitudeFilter, Noise},
    imu::{Calibration, Calibrator, GRAVITY, Imu, Progress, Side},
};
use surf::{
    Either, Ride, Sample,
    control::Timed,
    nalgebra::{Rotation3, Vector3},
    time::Heard,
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

/// A picture with six screens.
struct Sheet {
    pixels: Vec<u8>,
    shown: usize,
}

impl Sheet {
    const GAP: usize = 16;
    const WIDTH: usize = 3 * (SIZE + Self::GAP) + Self::GAP;
    const HEIGHT: usize = 2 * (SIZE + Self::GAP) + Self::GAP;

    fn new() -> Self {
        Self {
            pixels: vec![40; Self::WIDTH * Self::HEIGHT * 3],
            shown: 0,
        }
    }

    /// Adds the next one, cut to the round screen.
    fn add(&mut self, picture: &Picture) {
        let mut frame = Box::new(Frame::new());
        picture.draw(&mut frame);
        let place = |n: usize| Self::GAP + n * (SIZE + Self::GAP);
        let (left, top) = (place(self.shown % 3), place(self.shown / 3));
        self.shown += 1;
        let middle = (SIZE as f32 - 1.0) / 2.0;
        for y in 0..SIZE {
            for x in 0..SIZE {
                let away = (x as f32 - middle).hypot(y as f32 - middle);
                let Some(color) = frame.pixel(x, y).filter(|_| away < SIZE as f32 / 2.0) else {
                    continue;
                };
                let at = ((top + y) * Self::WIDTH + left + x) * 3;
                // From 5, 6 and 5 bits to 8 each.
                let wide = |part: u8, most: u8| (u16::from(part) * 255 / u16::from(most)) as u8;
                self.pixels[at] = wide(color.r(), 31);
                self.pixels[at + 1] = wide(color.g(), 63);
                self.pixels[at + 2] = wide(color.b(), 31);
            }
        }
    }

    fn save(&self, name: &str) -> anyhow::Result<()> {
        let file = BufWriter::new(File::create(name)?);
        let mut encoder = png::Encoder::new(file, Self::WIDTH as u32, Self::HEIGHT as u32);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        encoder.write_header()?.write_image_data(&self.pixels)?;
        println!("Look at {name}.\n");
        Ok(())
    }
}

fn fly() -> anyhow::Result<()> {
    let mut filter = Timed::new(AttitudeFilter::new(Noise::default()));
    let mut rng = Rng(0x1234_5678_9ABC_DEF1);
    let mut sheet = Sheet::new();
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
            sheet.add(&Picture::Horizon(view));
        }
    }
    sheet.add(&Picture::NoSignal);
    sheet.save("horizon.png")
}

/// The same riders as on the board, but called one after the other.
struct Board {
    calibrator: Calibrate<f32>,
    compensate: Compensate<f32>,
    filter: Leveler<f32>,
    director: Director,
    rng: Rng,
    readings: u64,
    up: Vector3<f64>,
    picture: Picture,
}

impl Board {
    /// Turns within a second until `up` points up, and lies still for a while.
    fn hold(&mut self, up: Vector3<f64>, seconds: u64) {
        let from = self.up;
        // Any axis will do for half a turn.
        let whole = Rotation3::rotation_between(&from, &up)
            .unwrap_or_else(|| Rotation3::from_axis_angle(&Vector3::x_axis(), PI))
            .scaled_axis();
        for i in 1..=(1 + seconds) * u64::from(RATE) {
            self.readings += 1;
            let part = i as f64 / f64::from(RATE);
            self.up = Rotation3::new(whole * part.min(1.0)) * from;
            // If the board turns one way, up turns the other way for it.
            let rate = if part <= 1.0 {
                -whole
            } else {
                Vector3::zeros()
            };
            // Errors that a cheap sensor can have.
            let accel = self.up.component_mul(&Vector3::new(1.02, 0.985, 1.01)) * GRAVITY
                + Vector3::new(0.9, -0.7, 0.4);
            let gyro = rate + Vector3::new(0.03, -0.05, 0.02);
            let raw = Imu {
                gyro: (gyro + self.rng.vector(0.004)).cast(),
                accel: (accel + self.rng.vector(0.02)).cast(),
            };
            let raw = Sample::new(self.now(), raw);
            if let Some(progress) = self.calibrator.ride(Either::First(raw)) {
                if let Progress::Done(found) = progress.value {
                    let new = progress.map(|_| found.calibration);
                    self.compensate.ride(Either::Second(new));
                    self.filter.ride(Either::Second(new));
                }
                self.show(Either::Second(progress));
            }
            let better = self.compensate.ride(Either::First(raw));
            if let Some(seen) = better.and_then(|better| self.filter.ride(Either::First(better))) {
                self.show(Either::First(seen));
            }
        }
    }

    fn start(&mut self) {
        let start = Sample::new(self.now(), Start);
        if let Some(progress) = self.calibrator.ride(Either::Second(start)) {
            self.show(Either::Second(progress));
        }
    }

    fn now(&self) -> Instant {
        Instant::from_micros(self.readings * 1_000_000 / u64::from(RATE))
    }

    fn show(&mut self, news: News) {
        if let Some(picture) = self.director.ride(Heard::Item(news)) {
            self.picture = picture;
        }
    }
}

fn calibrate() -> anyhow::Result<()> {
    let mounting = Mounting::new([[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
    let mut board = Board {
        calibrator: Calibrate::new(Calibrator::new()),
        compensate: Compensate::new(Calibration::none()),
        filter: Leveler::new(Timed::new(AttitudeFilter::new(Noise::default()))),
        director: Director::new(mounting),
        rng: Rng(0x1234_5678_9ABC_DEF1),
        readings: 0,
        up: Vector3::z(),
        picture: Picture::NoSignal,
    };
    let mut sheet = Sheet::new();
    // Flat on the table, but the sensor does not see it like that.
    board.hold(Vector3::z(), 10);
    sheet.add(&board.picture);
    board.start();
    sheet.add(&board.picture);
    for (i, side) in Side::ALL.into_iter().enumerate() {
        // Nobody holds it exactly right.
        let up = side.up::<f64>() + board.rng.vector(0.06);
        board.hold(up.normalize(), 2);
        if i == 2 || i == 5 {
            sheet.add(&board.picture);
        }
    }
    board.hold(Vector3::z(), 10);
    sheet.add(&board.picture);
    // Once more, but then the phone rings.
    board.start();
    board.hold(Vector3::z(), 62);
    sheet.add(&board.picture);
    sheet.save("calibration.png")
}

fn main() -> anyhow::Result<()> {
    fly()?;
    calibrate()
}
