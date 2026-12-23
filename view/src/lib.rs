//! Shows streams and recordings from `crabsurf` devices in the Rerun viewer.
//!
//! The program in this package does it for live streams, without knowing the firmware. Use the
//! library to show other things, such as a black box recording whose types your program
//! knows:
//!
//! ```no_run
//! # fn main() -> anyhow::Result<()> {
//! use crabsurf_view::{Painter, RerunCanvas, Target};
//! use surf::{Sample, black_box::Recording};
//!
//! let bytes = std::fs::read("fault.bin")?;
//! let recording = Recording::parse(&bytes)?;
//! let mut painter = Painter::new(RerunCanvas::new("fault", Target::Spawn)?);
//! painter.samples("temperature", recording.items::<Sample<f32>>(0))?;
//! # Ok(())
//! # }
//! ```

mod film;
mod rerun_canvas;
mod space;
mod words;

use std::collections::HashMap;

use surf::link::{Event, Value};
use surf::nalgebra::Isometry3;
use surf::{Sample, postcard_schema::Schema, serde::Serialize};

pub use film::Image;
pub use rerun_canvas::{RerunCanvas, Target};
pub use words::{describe, describe_input, parse};

/// How far the lines around an uncertain value are from it, in standard deviations. The true
/// value is between them about 95% of the time.
const BAND: f64 = 2.0;

/// Lists that are longer become one picture instead of one line per element.
const LINES: usize = 16;

/// How long before a change the old value is drawn, in seconds, if ticks are not known.
const MOMENT: f64 = 1e-6;

/// Where things get drawn.
pub trait Canvas {
    /// Everything after this happened at `seconds` since the device started.
    fn time(&mut self, seconds: f64);

    /// Adds a point to the line called `path`. Slashes group lines that belong together.
    fn number(&mut self, path: &str, value: f64);

    /// Replaces the list of numbers called `path`.
    fn list(&mut self, path: &str, values: &[f64]);

    /// Replaces the points called `path`, in meters. `brightness` is from 0 to 1. Without any
    /// points, the old ones go away.
    fn points(&mut self, path: &str, points: &[[f32; 3]], brightness: Option<&[f32]>);

    /// Moves the thing called `path` in the same space.
    fn pose(&mut self, path: &str, pose: &Isometry3<f64>);

    /// Replaces the image called `path`.
    fn image(&mut self, path: &str, image: Image);

    /// Adds a line of text. `alarm` marks bad news.
    fn text(&mut self, path: &str, text: &str, alarm: bool);

    /// The device restarted, so time starts again.
    fn restart(&mut self);
}

/// Decides how each kind of value is drawn.
#[derive(Debug)]
pub struct Painter<C> {
    canvas: C,
    /// The last text of each path, to show only changes.
    texts: HashMap<String, String>,
    /// The last value of everything that holds until it changes.
    held: HashMap<String, Value>,
    space: space::Space,
    film: film::Film,
    started: bool,
    damaged: u32,
}

impl<C: Canvas> Painter<C> {
    /// Draws on `canvas`.
    pub fn new(canvas: C) -> Self {
        Self {
            canvas,
            texts: HashMap::new(),
            held: HashMap::new(),
            space: space::Space::default(),
            film: film::Film::default(),
            started: false,
            damaged: 0,
        }
    }

    /// Draws what is left, and gives back the canvas.
    pub fn finish(mut self) -> C {
        self.end();
        self.canvas
    }

    /// Draws something that came through a link.
    pub fn event(&mut self, event: &Event<'_>) {
        match event {
            Event::Started { version } => {
                if self.started {
                    self.end();
                    self.space = space::Space::default();
                    self.canvas.restart();
                    self.texts.clear();
                    self.held.clear();
                }
                self.canvas.time(0.0);
                let text = format!("firmware version {version} started");
                self.canvas.text("link", &text, self.started);
                self.started = true;
            }
            Event::Opened(channel) => {
                let text = format!("channel {}: {}", channel.name, channel.schema);
                self.canvas.text("link", &text, false);
            }
            Event::Sample {
                channel,
                at,
                timing,
                tick,
                ..
            } => {
                let Some(value) = event.value() else {
                    let text = format!("channel {}: cannot read this value", channel.name);
                    self.change("link", &text, true);
                    return;
                };
                self.step(&channel.name, *at, *tick, &value);
                self.sample(&channel.name, *at, *timing, *tick, &value);
            }
            Event::Setting { input, at, .. } => {
                if let Some(value) = event.value() {
                    let name = format!("settings/{}", input.name);
                    self.step(&name, *at, MOMENT, &value);
                    self.sample(&name, *at, 0.0, MOMENT, &value);
                }
            }
            Event::Unchanged {
                name, setting, now, ..
            } => {
                if let Some(value) = event.value() {
                    let name = if *setting {
                        format!("settings/{name}")
                    } else {
                        (*name).to_owned()
                    };
                    self.sample(&name, *now, 0.0, MOMENT, &value);
                    self.held.insert(name, value);
                }
            }
            Event::Accepts(input) => {
                let text = format!("the device takes {}", describe_input(input));
                self.canvas.text("link", &text, false);
            }
            Event::Dropped(records) => {
                let text = format!("the device dropped {records} records, the link is too slow");
                self.canvas.text("link", &text, true);
            }
            Event::Missing(frames) => {
                self.canvas
                    .text("link", &format!("{frames} frames got lost"), true);
            }
            Event::Damaged => {
                // One is normal when joining in the middle.
                self.damaged += 1;
                if self.damaged > 1 {
                    self.canvas.text("link", "a frame was damaged", true);
                }
            }
            // The others are for whoever sends messages.
            _ => {}
        }
    }

    /// Draws samples whose type is known to this program, such as those of a recording.
    ///
    /// Begin with the poses, because scans need to know where the scanner was.
    ///
    /// # Errors
    ///
    /// If a sample cannot be serialized.
    pub fn samples<T: Serialize + Schema>(
        &mut self,
        name: &str,
        samples: impl IntoIterator<Item = Sample<T>>,
    ) -> anyhow::Result<()> {
        let schema = T::SCHEMA.into();
        for sample in samples {
            let bytes = surf::postcard::to_allocvec(&sample.value)?;
            let value = Value::read(&schema, &bytes)
                .ok_or_else(|| anyhow::anyhow!("{name}: the type does not match its schema"))?;
            let seconds = |micros: u64| micros as f64 / 1e6;
            let timing = seconds(sample.timing.as_duration().as_micros());
            let tick = 1.0 / surf::TICK_HZ as f64;
            self.sample(name, seconds(sample.at.as_micros()), timing, tick, &value);
        }
        Ok(())
    }

    /// Draws the old value of something that holds once more, right before the new one. Otherwise
    /// the line would look as if it had changed slowly.
    fn step(&mut self, name: &str, at: f64, tick: f64, value: &Value) {
        if let Some(held) = self.held.get_mut(name) {
            let old = std::mem::replace(held, value.clone());
            self.sample(name, at - tick, 0.0, tick, &old);
        }
    }

    fn sample(&mut self, name: &str, at: f64, timing: f64, tick: f64, value: &Value) {
        let path = clean(name);
        if let Some(pose) = space::pose(value) {
            let pose = self.space.moved(&path, at, pose);
            self.place(at);
            self.canvas.time(at);
            self.canvas.pose(&path, &pose);
        } else if let Some(old) = self.space.seen(&path, at, tick, value) {
            self.canvas.time(at);
            for sector in old {
                self.canvas.points(&sector, &[], None);
            }
            self.place(at);
            self.canvas.time(at);
        } else if let Some(images) = self.film.exposed(&path, at, value) {
            self.show(images);
            self.canvas.time(at);
        } else {
            self.canvas.time(at);
            if self.batch(&path, at, tick, value).is_none() {
                self.draw(&path, value);
            }
        }
        if timing > 0.0 {
            // Next to the others, since it is about time and not about the value.
            self.canvas
                .number(&format!("timing_error_ms/{path}"), timing * 1e3);
        }
    }

    /// Draws the points whose place in space is known by now.
    fn place(&mut self, now: f64) {
        for picture in self.space.ready(now) {
            self.canvas.time(picture.time);
            let brightness = picture.brightness.as_deref();
            self.canvas
                .points(&picture.path, &picture.points, brightness);
        }
    }

    /// Draws what waits for more, because nothing more will come.
    fn end(&mut self) {
        self.place(f64::INFINITY);
        let images = self.film.end();
        self.show(images);
    }

    fn show(&mut self, images: Vec<film::Picture>) {
        for film::Picture {
            path,
            time,
            image,
            complete,
        } in images
        {
            self.canvas.time(time);
            if !complete {
                self.change(&path, "parts of the images are missing", true);
            } else if self.texts.contains_key(&path) {
                self.change(&path, "the images are complete again", false);
            }
            if let Some(image) = image {
                self.canvas.image(&path, image);
            }
        }
    }

    /// Draws every reading of a batch at its own time. `None` if it is something else.
    fn batch(&mut self, path: &str, start: f64, tick: f64, value: &Value) -> Option<()> {
        let Value::Struct { name, fields } = value else {
            return None;
        };
        let ("Batch", [(_, Value::List(after)), (_, Value::List(rows))]) =
            (name.as_str(), &fields[..])
        else {
            return None;
        };
        let mut ticks = 0.0;
        for (i, (after, row)) in numbers(after)?.iter().zip(rows).enumerate() {
            if i > 0 {
                ticks += after;
            }
            self.canvas.time(start + ticks * tick);
            match row {
                Value::List(row) if row.len() == 1 => self.draw(path, &row[0]),
                row => self.draw(path, row),
            }
        }
        Some(())
    }

    /// Adds a line of text if it differs from the last one.
    fn change(&mut self, path: &str, text: &str, alarm: bool) {
        if self.texts.get(path).is_none_or(|last| last != text) {
            self.canvas.text(path, text, alarm);
            self.texts.insert(path.into(), text.into());
        }
    }

    fn band(&mut self, path: &str, value: f64, sigma: f64) {
        self.canvas.number(&format!("{path}/value"), value);
        self.canvas
            .number(&format!("{path}/high"), value + BAND * sigma);
        self.canvas
            .number(&format!("{path}/low"), value - BAND * sigma);
    }

    fn draw(&mut self, path: &str, value: &Value) {
        match value {
            Value::Empty => {}
            Value::Number(n) => self.canvas.number(path, *n),
            Value::Bool(on) => self.canvas.number(path, f64::from(u8::from(*on))),
            Value::Text(text) => self.change(path, text, false),
            Value::Choice { name, value } => {
                self.change(path, name, false);
                self.draw(&format!("{path}/{}", clean(name)), value);
            }
            Value::Bytes(bytes) if bytes.len() > LINES => {
                let numbers: Vec<_> = bytes.iter().map(|b| f64::from(*b)).collect();
                self.canvas.list(path, &numbers);
            }
            Value::Bytes(bytes) => {
                for (i, byte) in bytes.iter().enumerate() {
                    self.canvas.number(&format!("{path}/{i}"), f64::from(*byte));
                }
            }
            Value::List(items) => match numbers(items) {
                Some(numbers) if numbers.len() > LINES => self.canvas.list(path, &numbers),
                _ => {
                    for (i, item) in items.iter().enumerate() {
                        self.draw(&format!("{path}/{i}"), item);
                    }
                }
            },
            Value::Struct { name, fields } => {
                if self.known(path, name, fields).is_none() {
                    for (field, value) in fields {
                        self.draw(&format!("{path}/{}", clean(field)), value);
                    }
                }
            }
        }
    }

    /// Draws types from `crabsurf` in a way that suits them. `None` if it is another one.
    fn known(&mut self, path: &str, name: &str, fields: &[(String, Value)]) -> Option<()> {
        match (name, fields) {
            ("Uncertain", [(_, value), (_, sigma)]) => {
                self.band(path, number(value)?, number(sigma)?);
            }
            ("Estimate", [(_, Value::List(mean)), (_, Value::List(covariance))]) => {
                let mean = numbers(mean)?;
                let variance = |(i, column): (usize, &Value)| match column {
                    Value::List(column) => number(column.get(i)?),
                    _ => None,
                };
                let variances = covariance.iter().enumerate().map(variance);
                let variances: Vec<f64> = variances.collect::<Option<_>>()?;
                for (i, (mean, variance)) in mean.iter().zip(variances).enumerate() {
                    self.band(&format!("{path}/{i}"), *mean, variance.max(0.0).sqrt());
                }
            }
            (
                "Verdict",
                [
                    (_, sensor),
                    (_, Value::Bool(accepted)),
                    (_, surprise),
                    (_, lean),
                    _,
                ],
            ) => {
                let path = format!("{path}/sensor_{}", number(sensor)?);
                self.canvas
                    .number(&format!("{path}/surprise"), number(surprise)?);
                self.canvas.number(&format!("{path}/lean"), number(lean)?);
                let text = if *accepted { "accepted" } else { "rejected" };
                self.change(&path, text, !accepted);
            }
            ("Report", [(_, sensor), (_, Value::Choice { name, .. })]) => {
                let sensor = number(sensor)?;
                let text = format!("sensor {sensor}: {name}");
                self.canvas.text(path, &text, name != "Healthy");
            }
            (
                "Warning",
                [
                    (_, Value::Text(source)),
                    (_, Value::Choice { name: check, .. }),
                    (_, axis),
                    (_, Value::Bool(active)),
                    (_, value),
                    (_, limit),
                ],
            ) => {
                let (axis, value, limit) = (number(axis)?, number(value)?, number(limit)?);
                let axis = if axis > 0.0 {
                    format!("[{axis}]")
                } else {
                    String::new()
                };
                let text = if *active {
                    format!("{source}{axis}: {check} is {value:.3}, limit {limit:.3}")
                } else {
                    format!("{source}{axis}: {check} is fine again")
                };
                self.canvas.text(path, &text, *active);
            }
            ("Block", [(_, list)]) => self.draw(path, list),
            _ => return None,
        }
        Some(())
    }
}

const fn number(value: &Value) -> Option<f64> {
    match value {
        Value::Number(n) => Some(*n),
        _ => None,
    }
}

fn numbers(values: &[Value]) -> Option<Vec<f64>> {
    values.iter().map(number).collect()
}

/// Makes a name safe to be used in a path.
fn clean(name: &str) -> String {
    let allowed = |c: char| c.is_alphanumeric() || matches!(c, '_' | '-' | '.' | '/');
    name.chars()
        .map(|c| if allowed(c) { c } else { '_' })
        .collect()
}
