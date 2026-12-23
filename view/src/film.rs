//! Puts images together from strips.

use std::collections::HashMap;

use surf::{camera::Pixels, link::Value};

use crate::number;

/// Larger images are a mistake, and so are empty ones.
const MOST: usize = 1 << 28;

/// A whole image.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Image {
    /// One byte per pixel, line by line.
    Gray {
        /// Pixels per line and number of lines.
        size: [u32; 2],
        /// The brightness of each.
        pixels: Vec<u8>,
    },
    /// Red, green and blue for every pixel, line by line.
    Color {
        /// Pixels per line and number of lines.
        size: [u32; 2],
        /// Three bytes for each.
        pixels: Vec<u8>,
    },
    /// The contents of a JPEG file.
    Jpeg(Vec<u8>),
}

/// An image that is ready to be drawn.
pub(crate) struct Picture {
    pub path: String,
    /// The time of the first strip.
    pub time: f64,
    /// `None` if too much is missing to show it.
    pub image: Option<Image>,
    pub complete: bool,
}

struct Strip<'a> {
    image: f64,
    size: [u32; 2],
    pixels: Pixels,
    offset: usize,
    last: bool,
    data: &'a [u8],
}

/// An image that is still arriving.
#[derive(Debug)]
struct Exposure {
    image: f64,
    time: f64,
    size: [u32; 2],
    pixels: Pixels,
    data: Vec<u8>,
    /// Bytes that have arrived.
    seen: usize,
    /// How many there are, once that is known.
    total: Option<usize>,
    /// The start was missed, because the stream began in the middle of it.
    joined: bool,
}

#[derive(Debug, Default)]
pub(crate) struct Film {
    /// The image that each channel is sending, or `None` after it is complete.
    exposures: HashMap<String, Option<Exposure>>,
}

fn strip(value: &Value) -> Option<Strip<'_>> {
    let Value::Struct { name, fields } = value else {
        return None;
    };
    let (
        "Strip",
        [
            (_, image),
            (_, width),
            (_, height),
            (_, Value::Choice { name: pixels, .. }),
            (_, offset),
            (_, Value::Bool(last)),
            (_, Value::Bytes(data)),
        ],
    ) = (name.as_str(), &fields[..])
    else {
        return None;
    };
    let pixels = match pixels.as_str() {
        "Gray" => Pixels::Gray,
        "Rgb" => Pixels::Rgb,
        "Rgb565" => Pixels::Rgb565,
        "Yuyv" => Pixels::Yuyv,
        "Jpeg" => Pixels::Jpeg,
        _ => return None,
    };
    Some(Strip {
        image: number(image)?,
        size: [number(width)? as u32, number(height)? as u32],
        pixels,
        offset: number(offset)? as usize,
        last: *last,
        data,
    })
}

impl Exposure {
    fn new(strip: &Strip<'_>, time: f64, first: bool) -> Self {
        let [width, height] = strip.size.map(|n| n as usize);
        let bytes = |(bytes, pixels)| width / pixels * bytes * height;
        let total = strip.pixels.group().map(bytes);
        let mut data = vec![0; total.unwrap_or(0)];
        if strip.pixels == Pixels::Yuyv {
            // Zero is black, but only without a color.
            for [_, color] in data.as_chunks_mut().0 {
                *color = 128;
            }
        }
        Self {
            image: strip.image,
            time,
            size: strip.size,
            pixels: strip.pixels,
            data,
            seen: 0,
            total,
            joined: first && strip.offset > 0,
        }
    }

    fn add(&mut self, strip: &Strip<'_>) {
        let end = strip.offset + strip.data.len();
        if self.pixels == Pixels::Jpeg {
            if self.data.len() < end {
                self.data.resize(end, 0);
            }
            if strip.last {
                self.total = Some(end);
            }
        }
        // Anything beyond the end contradicts the size of the image.
        if let Some(to) = self.data.get_mut(strip.offset..end) {
            to.copy_from_slice(strip.data);
            self.seen += strip.data.len();
        }
    }

    fn complete(&self) -> bool {
        self.total == Some(self.seen)
    }

    /// `None` if it is not worth to mention.
    fn finish(self, path: &str) -> Option<Picture> {
        let complete = self.complete();
        if self.joined {
            return None;
        }
        let size = self.size;
        let color = |pixels| Image::Color { size, pixels };
        let image = match self.pixels {
            Pixels::Gray => Some(Image::Gray {
                size,
                pixels: self.data,
            }),
            Pixels::Rgb => Some(color(self.data)),
            Pixels::Rgb565 => Some(color(rgb565(&self.data))),
            Pixels::Yuyv => Some(color(yuyv(&self.data))),
            // Half a file is of no use.
            Pixels::Jpeg => complete.then_some(Image::Jpeg(self.data)),
            // From a newer library.
            _ => None,
        };
        Some(Picture {
            path: path.into(),
            time: self.time,
            image,
            complete,
        })
    }
}

fn rgb565(data: &[u8]) -> Vec<u8> {
    let wide = |n: u32, bits: u32| {
        let most = (1 << bits) - 1;
        ((n & most) * 255 + most / 2).div_euclid(most) as u8
    };
    let pixel = |two: &[u8; 2]| {
        let n = u32::from(two[0]) << 8 | u32::from(two[1]);
        [wide(n >> 11, 5), wide(n >> 5, 6), wide(n, 5)]
    };
    data.as_chunks().0.iter().flat_map(pixel).collect()
}

/// With the full range from 0 to 255, like JPEG and most small cameras.
fn yuyv(data: &[u8]) -> Vec<u8> {
    let pair = |four: &[u8; 4]| {
        let [a, u, b, v] = four.map(f32::from);
        let (u, v) = (u - 128.0, v - 128.0);
        [a, b].map(|y| {
            let color = [y + 1.402 * v, y - 0.344 * u - 0.714 * v, y + 1.772 * u];
            color.map(|c| c.round() as u8)
        })
    };
    data.as_chunks().0.iter().flat_map(pair).flatten().collect()
}

impl Film {
    /// The images that are not complete and never will be, because the stream ends.
    pub(crate) fn end(&mut self) -> Vec<Picture> {
        let left = self.exposures.drain();
        let finish = |(path, left): (String, Option<Exposure>)| left?.finish(&path);
        left.filter_map(finish).collect()
    }

    /// Takes a `Strip`, and returns the images that end with it: one that is complete, or one
    /// that is not and will never be. `None` if it is something else.
    pub(crate) fn exposed(&mut self, path: &str, time: f64, value: &Value) -> Option<Vec<Picture>> {
        let strip = strip(value)?;
        let mut done = Vec::new();
        let [width, height] = strip.size.map(|n| n as usize);
        let end = strip.offset.saturating_add(strip.data.len());
        let size = width * height * 3;
        if size == 0 || size > MOST || end > MOST {
            return Some(done);
        }
        let first = !self.exposures.contains_key(path);
        let current = self.exposures.entry(path.into()).or_default();
        let same = |e: &Exposure| {
            let known = (e.image, e.size, e.pixels);
            known == (strip.image, strip.size, strip.pixels) && strip.offset >= e.seen
        };
        if !current.as_ref().is_some_and(same) {
            let old = current.replace(Exposure::new(&strip, time, first));
            done.extend(old.and_then(|old| old.finish(path)));
        }
        if let Some(exposure) = current {
            exposure.add(&strip);
        }
        if let Some(whole) = current.take_if(|e| e.complete()) {
            done.extend(whole.finish(path));
        }
        Some(done)
    }
}
