use std::{collections::HashSet, path::PathBuf};

use anyhow::Context;
use rerun::{RecordingStream, RecordingStreamBuilder};

use crate::Canvas;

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
    pub fn flush(&self) -> anyhow::Result<()> {
        Ok(self.stream.flush_blocking()?)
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
