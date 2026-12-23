//! Images, sent in strips.
//!
//! An image rarely fits into one frame of a [`Link`](crate::link::Link), and often not even into the memory of a
//! chip. So it travels in strips of a few lines, and the viewer puts them together.
//!
//! ```no_run
//! # use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
//! # use embassy_time::{Duration, Instant};
//! # use surf::{Sample, camera::{Pixels, Shot, Strip}, link::Link};
//! # struct Camera;
//! # impl Camera { async fn capture(&mut self, _: &mut [u8]) -> Instant { Instant::now() } }
//! # async fn film(mut camera: Camera, mut buffer: [u8; 320 * 240]) {
//! // `Link<M, BYTES, FRAME>`: larger frames mean more lines per strip, which compress better.
//! static LINK: Link<CriticalSectionRawMutex, 16_384, 3_072> = Link::new(1);
//!
//! let shot = Shot::new(320, 240, Pixels::Gray).with_line_time(Duration::from_micros(60));
//! let tx = LINK.tx::<Strip>("camera").with(shot.codec());
//! let mut number = 0_u32;
//! loop {
//!     let start = camera.capture(&mut buffer).await;
//!     shot.send(number, &Sample::new(start, &buffer[..]), &tx, Duration::from_millis(50)).await;
//!     number = number.wrapping_add(1);
//! }
//! # }
//! ```
//!
//! # It does not push out other data
//!
//! Everything on a link shares one buffer, and an image would push out all the rest. So
//! [`Shot::send`] waits for room, and gives up on the image if there is none for too long.
//! Only the task that calls it waits.
//!
//! # Without a buffer for the whole image
//!
//! If the camera delivers a few lines at a time, make a [`Strip`] of each piece and use
//! [`LinkTx::offer`].
//!
//! # Every line has its own time
//!
//! Most small cameras have a rolling shutter: they expose one line after the other, so the last
//! one is often 10 to 50 ms younger than the first. State the [time per
//! line](Shot::with_line_time), and every strip gets the time of its first line.

use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_time::Duration;
use postcard_schema::{
    Schema,
    schema::{DataModelType, NamedType, NamedValue},
};
use serde::{Deserialize, Serialize, Serializer};

use crate::{
    Sample,
    codec::{Codec, Rice},
    link::LinkTx,
    narrow,
};

/// What the bytes of an image mean. New kinds go at the end.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Pixels {
    /// Brightness, 1 byte per pixel.
    Gray,
    /// Red, green and blue, 1 byte each.
    Rgb,
    /// Red, green and blue in 2 bytes, the one with red first, as most cameras send it.
    Rgb565,
    /// Two pixels in 4 bytes: brightness, blue, brightness, red. Also called YUV 4:2:2.
    Yuyv,
    /// A JPEG file. Some cameras compress images by themselves.
    Jpeg,
}

impl Pixels {
    /// The size of the smallest piece that makes sense, and how many pixels it has. `None` for
    /// JPEG.
    #[must_use]
    pub const fn group(self) -> Option<(usize, usize)> {
        match self {
            Self::Gray => Some((1, 1)),
            Self::Rgb => Some((3, 1)),
            Self::Rgb565 => Some((2, 1)),
            Self::Yuyv => Some((4, 2)),
            Self::Jpeg => None,
        }
    }
}

/// A piece of an image.
///
/// As a [`Sample`], its timestamp is that of its first line.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Strip<'a> {
    /// The number of the image. The next one needs another number.
    pub image: u32,
    /// Pixels per line of the image.
    pub width: u16,
    /// Lines of the image.
    pub height: u16,
    /// What the bytes mean.
    pub pixels: Pixels,
    /// Where the data belongs, in bytes from the start of the image.
    pub offset: u32,
    /// Whether the image ends here.
    pub last: bool,
    /// A piece of the image.
    #[serde(borrow, serialize_with = "raw")]
    pub data: &'a [u8],
}

/// Not one by one. `serde` wants the reference.
fn raw<S: Serializer>(data: &&[u8], to: S) -> Result<S::Ok, S::Error> {
    to.serialize_bytes(data)
}

impl Schema for Strip<'_> {
    const SCHEMA: &'static NamedType = {
        const fn field(name: &'static str, ty: &'static NamedType) -> NamedValue {
            NamedValue { name, ty }
        }
        &NamedType {
            name: "Strip",
            ty: &DataModelType::Struct(&[
                &field("image", u32::SCHEMA),
                &field("width", u16::SCHEMA),
                &field("height", u16::SCHEMA),
                &field("pixels", Pixels::SCHEMA),
                &field("offset", u32::SCHEMA),
                &field("last", bool::SCHEMA),
                &field(
                    "data",
                    &NamedType {
                        name: "bytes",
                        ty: &DataModelType::ByteArray,
                    },
                ),
            ]),
        }
    };
}

/// The most that a sample of a strip has in front of its data.
const HEAD: usize = 41;

/// What the images of a camera look like.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Shot {
    width: u16,
    height: u16,
    pixels: Pixels,
    line_time: Duration,
}

impl Shot {
    /// Images of `width` by `height` pixels.
    ///
    /// # Panics
    ///
    /// If one of them is zero, or if the width is odd although the pixels come in pairs.
    #[must_use]
    pub const fn new(width: u16, height: u16, pixels: Pixels) -> Self {
        assert!(width > 0 && height > 0, "an image needs some pixels");
        if let Some((_, group)) = pixels.group() {
            assert!((width as usize).is_multiple_of(group), "the width is odd");
        }
        Self {
            width,
            height,
            pixels,
            line_time: Duration::from_ticks(0),
        }
    }

    /// States how much later each line is measured than the one before. It is in the data
    /// sheet of the camera. Leave it out for a global shutter.
    #[must_use]
    pub const fn with_line_time(mut self, line_time: Duration) -> Self {
        self.line_time = line_time;
        self
    }

    /// Bytes per line. `None` for JPEG.
    #[must_use]
    pub const fn line(&self) -> Option<usize> {
        match self.pixels.group() {
            Some((bytes, pixels)) => Some(self.width as usize / pixels * bytes),
            None => None,
        }
    }

    /// The right settings to compress it without losing anything.
    ///
    /// Leave it out for JPEG, which cannot be made smaller.
    #[must_use]
    #[expect(
        clippy::cast_possible_truncation,
        reason = "a group has up to 4 bytes, and the length of a line is checked"
    )]
    pub const fn codec(&self) -> Rice {
        let (stride, line) = match (self.pixels.group(), self.line()) {
            (Some((bytes, _)), Some(line)) => (bytes, line),
            _ => (1, 0),
        };
        // Lines of more bytes are compared with their left neighbors only.
        let line = if line <= u16::MAX as usize { line } else { 0 };
        Rice::new(1, stride as u8)
            .with_line(line as u16)
            .with_before(HEAD as u16)
    }

    /// Cuts an image into strips with at most `size` bytes of data.
    ///
    /// They consist of whole lines if those fit, and of whole pixels otherwise.
    ///
    /// # Panics
    ///
    /// If `size` is less than 4.
    pub fn strips<'a>(
        &self,
        number: u32,
        image: &Sample<&'a [u8]>,
        size: usize,
    ) -> impl Iterator<Item = Sample<Strip<'a>>> + use<'a> {
        assert!(size >= 4, "a strip needs room for a pixel");
        let shot = *self;
        let unit = match (shot.line(), shot.pixels.group()) {
            (Some(line), _) if line <= size => line,
            (_, Some((group, _))) => group,
            _ => 1,
        };
        let size = size - size % unit;
        let (at, timing, data) = (image.at, image.timing, image.value);
        data.chunks(size).enumerate().map(move |(i, piece)| {
            let offset = i * size;
            let line = shot.line().map_or(0, |line| offset / line);
            let strip = Strip {
                image: number,
                width: shot.width,
                height: shot.height,
                pixels: shot.pixels,
                offset: narrow::to_u32(offset),
                last: offset + piece.len() == data.len(),
                data: piece,
            };
            Sample::new(at + shot.line_time * narrow::to_u32(line), strip).give_or_take(timing)
        })
    }

    /// Sends an image in strips that are as large as the link allows.
    ///
    /// `image` has the time of the first line. Each strip waits up to `patience` for room. If
    /// that is not enough, the rest of the image is left out, and it returns `false`.
    pub async fn send<
        C: Codec,
        M: RawMutex,
        const BYTES: usize,
        const FRAME: usize,
        const CHANNELS: usize,
    >(
        &self,
        number: u32,
        image: &Sample<&[u8]>,
        to: &LinkTx<'_, Strip<'_>, C, M, BYTES, FRAME, CHANNELS>,
        patience: Duration,
    ) -> bool {
        const { assert!(FRAME >= 128, "strips need larger frames") };
        for strip in self.strips(number, image, to.most() - HEAD) {
            if !to.offer(&strip, patience).await {
                return false;
            }
        }
        true
    }
}
