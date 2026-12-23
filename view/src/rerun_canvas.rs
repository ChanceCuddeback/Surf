use std::{collections::HashSet, fmt, path::PathBuf};

use anyhow::Context;
use rerun::{RecordingStream, RecordingStreamBuilder};

use surf::nalgebra::Isometry3;

use crate::{Canvas, Image};

/// Everything that has a place in space is below this, so that it shares one 3D view.
const SPACE: &str = "space";

/// Where the pictures go.
#[derive(Clone, Debug)]
pub enum Target {
    /// Starts the Rerun viewer, which has to be installed.
    Spawn,
    /// Writes a file that the Rerun viewer can open. After a restart of the device, the next
    /// file gets a number.
    Save(PathBuf),
}

/// Draws in the Rerun viewer.
pub struct RerunCanvas {
    name: &'static str,
    target: Target,
    runs: u32,
    stream: RecordingStream,
    styled: HashSet<String>,
}

impl fmt::Debug for RerunCanvas {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RerunCanvas")
            .field("name", &self.name)
            .field("target", &self.target)
            .field("runs", &self.runs)
            .finish_non_exhaustive()
    }
}

fn open(name: &'static str, target: &Target, run: u32) -> anyhow::Result<RecordingStream> {
    let builder = RecordingStreamBuilder::new(name);
    match target {
        Target::Spawn => builder.spawn().context(
            "could not start the viewer. Install it with \
             `cargo install rerun-cli@0.40.0 --locked` or `pip install rerun-sdk==0.40.0`",
        ),
        Target::Save(path) => {
            let mut path = path.clone();
            if run > 1 {
                let stem = path.file_stem().unwrap_or_default().to_string_lossy();
                path.set_file_name(format!("{stem}-{run}.rrd"));
            }
            let saved = builder.save(&path);
            saved.with_context(|| format!("could not write {}", path.display()))
        }
    }
}

impl RerunCanvas {
    /// Opens a picture called `name`.
    ///
    /// # Errors
    ///
    /// If the viewer cannot be started, or the file cannot be written.
    pub fn new(name: &'static str, target: Target) -> anyhow::Result<Self> {
        Ok(Self {
            name,
            stream: open(name, &target, 1)?,
            target,
            runs: 1,
            styled: HashSet::new(),
        })
    }

    /// Makes sure that everything has arrived.
    ///
    /// # Errors
    ///
    /// If the viewer is gone, or the file cannot be written.
    pub fn flush(&self) -> anyhow::Result<()> {
        Ok(self.stream.flush_blocking()?)
    }

    /// Tells the viewer which way is up.
    fn upright(&mut self) {
        if self.styled.insert(SPACE.into()) {
            let up = rerun::ViewCoordinates::RIGHT_HAND_Z_UP();
            if let Err(error) = self.stream.log_static(SPACE, &up) {
                eprintln!("could not set the directions: {error}");
            }
        }
    }

    fn log(&self, path: &str, what: &impl rerun::AsComponents) {
        if let Err(error) = self.stream.log(path, what) {
            eprintln!("could not draw {path}: {error}");
        }
    }
}

impl Canvas for RerunCanvas {
    fn time(&mut self, seconds: f64) {
        self.stream.set_duration_secs("device", seconds);
    }

    fn number(&mut self, path: &str, value: f64) {
        let edge = path.ends_with("/high") || path.ends_with("/low");
        if edge && self.styled.insert(path.to_owned()) {
            let thin = rerun::SeriesLines::new()
                .with_widths([0.5])
                .with_colors([0x80_80_80_FF]);
            if let Err(error) = self.stream.log_static(path, &thin) {
                eprintln!("could not style {path}: {error}");
            }
        }
        self.log(path, &rerun::Scalars::single(value));
    }

    fn list(&mut self, path: &str, values: &[f64]) {
        self.log(path, &rerun::BarChart::new(values.to_vec()));
    }

    fn points(&mut self, path: &str, points: &[[f32; 3]], brightness: Option<&[f32]>) {
        self.upright();
        // Not below the pose, since they are already where they belong.
        let path = format!("{SPACE}/points/{path}");
        if points.is_empty() {
            return self.log(&path, &rerun::Clear::flat());
        }
        let gray = |b: &f32| {
            // Dark ones should be visible too.
            let b = (55.0 + 200.0 * b) as u8;
            rerun::Color::from_rgb(b, b, b)
        };
        // One screen unit is a pixel, more or less.
        let mut cloud = rerun::Points3D::new(points.iter().copied())
            .with_radii([rerun::Radius::new_ui_points(1.5)]);
        if let Some(brightness) = brightness {
            cloud = cloud.with_colors(brightness.iter().map(gray));
        }
        self.log(&path, &cloud);
    }

    fn pose(&mut self, path: &str, pose: &Isometry3<f64>) {
        self.upright();
        let path = format!("{SPACE}/poses/{path}");
        let [x, y, z] = pose.translation.vector.cast::<f32>().into();
        let [i, j, k, w] = pose.rotation.coords.cast::<f32>().into();
        let turned = rerun::Quaternion::from_xyzw([i, j, k, w]);
        let moved = rerun::Transform3D::from_translation_rotation([x, y, z], turned);
        self.log(&path, &moved);
        if self.styled.insert(path.clone()) {
            // Red points forward, green to the left, blue up.
            let axes =
                rerun::Arrows3D::from_vectors([[0.3, 0.0, 0.0], [0.0, 0.3, 0.0], [0.0, 0.0, 0.3]])
                    .with_colors([0xE0_30_30_FF, 0x30_B0_30_FF, 0x30_60_E0_FF]);
            if let Err(error) = self.stream.log_static(path.as_str(), &axes) {
                eprintln!("could not draw {path}: {error}");
            }
        }
    }

    fn image(&mut self, path: &str, image: Image) {
        match image {
            Image::Gray { size, pixels } => {
                self.log(path, &rerun::Image::from_l8(pixels, size));
            }
            Image::Color { size, pixels } => {
                self.log(path, &rerun::Image::from_rgb24(pixels, size));
            }
            Image::Jpeg(file) => {
                let image = rerun::EncodedImage::from_file_contents(file);
                self.log(path, &image.with_media_type(rerun::MediaType::JPEG));
            }
        }
    }

    fn text(&mut self, path: &str, text: &str, alarm: bool) {
        let level = if alarm { "WARN" } else { "INFO" };
        self.log(path, &rerun::TextLog::new(text).with_level(level));
    }

    fn restart(&mut self) {
        let _ = self.stream.flush_blocking();
        self.runs += 1;
        match open(self.name, &self.target, self.runs) {
            Ok(stream) => {
                self.stream = stream;
                self.styled.clear();
            }
            Err(error) => eprintln!("{error:#}"),
        }
    }
}
