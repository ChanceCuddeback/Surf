use std::{boxed::Box, collections::BTreeMap, string::String, vec, vec::Vec};

use postcard_schema::schema::owned::OwnedNamedType;
use serde::Deserialize;

use super::{CHECK, CONTROL, FORMAT, HEAD, InputKind, Outcome, RECORD_HEAD, Value, shape};
use crate::opaque::opaque;
use crate::{black_box::CHECKSUM, codec::Codec};

/// The receiving side of the messages in the parent module.
///
/// Descriptions of types always come last, so they are left out here and read by [`shape::read`].
#[derive(Deserialize)]
enum Control {
    Hello {
        version: u32,
        hz: u64,
        now: u64,
    },
    Channel {
        channel: u8,
        name: String,
    },
    Lost(u32),
    Answers {
        input: u8,
    },
    Input {
        input: u8,
        name: String,
        kind: InputKind,
    },
    Welcome {
        client: u32,
        since: u64,
        now: u64,
        room: u32,
    },
    Answer {
        client: u32,
        input: u8,
        number: u32,
        outcome: Outcome,
    },
    Described {
        channels: u8,
        inputs: u8,
    },
    State {
        channel: u8,
    },
    Setting {
        input: u8,
    },
}

/// What a device said about one of its channels.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Channel {
    /// The name given to [`Link::tx`](super::Link::tx).
    pub name: String,
    /// The type of its values.
    pub schema: OwnedNamedType,
}

/// What a device said about one of its inputs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Input {
    /// The name given to [`Link::rx`](super::Link::rx).
    pub name: String,
    /// How it treats messages.
    pub kind: InputKind,
    /// The type of the messages.
    pub schema: OwnedNamedType,
    /// The type of the answers.
    pub answer: OwnedNamedType,
    pub(super) number: u8,
}

/// Something that came in. See [`Receiver`].
#[derive(Debug)]
#[non_exhaustive]
pub enum Event<'a> {
    /// A device started talking, or restarted. What was known about channels is void.
    Started {
        /// The version of its firmware.
        version: u32,
    },
    /// A channel was described for the first time.
    Opened(&'a Channel),
    /// A sample arrived.
    Sample {
        /// Where it came from.
        channel: &'a Channel,
        /// When it was taken, in seconds since the device started.
        at: f64,
        /// How far off that may be, in seconds.
        timing: f64,
        /// How long a tick of the device's clock takes, in seconds.
        tick: f64,
        /// The value in the `postcard` format. Read it with [`Value::read`], or with
        /// `postcard` if you know its type.
        value: &'a [u8],
    },
    /// A setting has this value now. Comes when it changes, and once after connecting.
    Setting {
        /// Which one.
        input: &'a Input,
        /// When the device got it, in seconds since it started. The default has 0.
        at: f64,
        /// The value in the `postcard` format.
        value: &'a [u8],
    },
    /// A [`State`](super::State) or a setting still has the value that was reported last. Comes
    /// about once per second for each of them.
    Unchanged {
        /// The name of the channel or the input.
        name: &'a str,
        /// Whether it is a setting. The names of settings and channels can be the same.
        setting: bool,
        /// The type of the value.
        schema: &'a OwnedNamedType,
        /// The time on the device, in seconds since it started.
        now: f64,
        /// The value in the `postcard` format.
        value: &'a [u8],
    },
    /// The device takes messages for this input. See [`Remote`](super::Remote).
    Accepts(&'a Input),
    /// The device has described all its channels and inputs, and nothing of that got lost. Comes
    /// about once per second.
    Described,
    /// What the clock of the device showed when it sent this, about once per second.
    Clock {
        /// In ticks since the start.
        now: u64,
        /// Ticks per second.
        hz: u64,
    },
    /// The device allows a computer to send messages.
    Welcome {
        /// Which computer.
        client: u32,
        /// Has to be part of every message.
        since: u64,
        /// The longest frame that the device can receive.
        room: usize,
    },
    /// What became of a message to the device.
    Answer {
        /// The computer that sent it.
        client: u32,
        /// The number of the input.
        input: u8,
        /// The number of the message.
        number: u32,
        /// How it went.
        outcome: Outcome,
        /// The answer in the `postcard` format, if the outcome is `Done`.
        answer: &'a [u8],
    },
    /// The device dropped this many records, because the connection was too slow.
    Dropped(u32),
    /// This many frames got lost on the way.
    Missing(u16),
    /// Bytes arrived that are not a valid frame. The rest of the stream is not affected. One
    /// is normal when joining in the middle.
    Damaged,
}

/// Makes sense of the bytes from a [`Link`](super::Link).
pub struct Receiver {
    codecs: Vec<Box<dyn Codec + Send>>,
    buffer: Vec<u8>,
    /// The current frame is too long to be one.
    overlong: bool,
    sequence: Option<u16>,
    /// The sequence jumped backwards, so what comes next is from a device that restarted.
    restarted: bool,
    device: Option<Device>,
    channels: BTreeMap<u8, Channel>,
    inputs: BTreeMap<u8, Input>,
    /// The types of answers of inputs that will follow.
    answers: BTreeMap<u8, OwnedNamedType>,
    /// The last sample of each channel, to tell news from what is only repeated.
    samples: BTreeMap<u8, Vec<u8>>,
    /// The same for the settings.
    settings: BTreeMap<u8, Vec<u8>>,
}

opaque!([] Receiver as "Receiver", channels, inputs);

struct Device {
    hz: u64,
    now: u64,
    lost: u32,
}

impl Device {
    fn seconds(&self, ticks: u64) -> f64 {
        ticks as f64 / self.hz as f64
    }

    fn sample<'a>(&self, channel: &'a Channel, data: &'a [u8]) -> Option<Event<'a>> {
        let (at, timing, value) = split(data)?;
        Some(Event::Sample {
            channel,
            at: self.seconds(at),
            timing: self.seconds(timing.into()),
            tick: self.seconds(1),
            value,
        })
    }
}

/// Takes a sample apart: its time and how far off that may be, both in ticks, and the value.
fn split(sample: &[u8]) -> Option<(u64, u32, &[u8])> {
    let (at, rest) = postcard::take_from_bytes(sample).ok()?;
    let (timing, value) = postcard::take_from_bytes(rest).ok()?;
    Some((at, timing, value))
}

fn remember(samples: &mut BTreeMap<u8, Vec<u8>>, number: u8, data: &[u8]) {
    let last = samples.entry(number).or_default();
    last.clear();
    last.extend(data);
}

/// What a repeated value means to someone who knows an earlier one.
enum News {
    New,
    Same,
    /// Something newer has arrived already.
    Old,
}

impl News {
    /// `None` if the sample cannot be read.
    fn compare(last: Option<&Vec<u8>>, sample: &[u8]) -> Option<Self> {
        let (at, ..) = split(sample)?;
        Some(match last {
            Some(last) if last == sample => Self::Same,
            Some(last) if split(last)?.0 > at => Self::Old,
            _ => Self::New,
        })
    }
}

/// Longer than any frame that a `Link` can send.
const LONGEST: usize = 40_000;

impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver {
    /// Knows the codecs of this crate that are enabled.
    #[must_use]
    pub fn new() -> Self {
        let receiver = Self {
            codecs: Vec::new(),
            buffer: Vec::new(),
            overlong: false,
            sequence: None,
            restarted: false,
            device: None,
            channels: BTreeMap::new(),
            inputs: BTreeMap::new(),
            answers: BTreeMap::new(),
            samples: BTreeMap::new(),
            settings: BTreeMap::new(),
        };
        // The settings do not matter for decoding.
        let receiver = receiver.with(crate::codec::Rice::new(1, 1));
        #[cfg(feature = "heatshrink")]
        let receiver = receiver.with(crate::codec::Heatshrink);
        receiver
    }

    /// Adds a codec.
    #[must_use]
    pub fn with(mut self, codec: impl Codec + Send + 'static) -> Self {
        self.codecs.push(Box::new(codec));
        self
    }

    /// Takes in bytes as they arrive, in pieces of any size, and reports what they meant.
    ///
    /// Samples of channels that have not been described yet are skipped. That lasts for up
    /// to a second after joining.
    pub fn feed(&mut self, mut bytes: &[u8], mut each: impl FnMut(Event<'_>)) {
        while let Some(end) = bytes.iter().position(|b| *b == 0) {
            self.gather(&bytes[..end]);
            bytes = &bytes[end + 1..];
            let mut frame = core::mem::take(&mut self.buffer);
            let overlong = core::mem::take(&mut self.overlong);
            let empty = frame.is_empty() && !overlong;
            if !empty && (overlong || self.frame(&mut frame, &mut each).is_none()) {
                each(Event::Damaged);
            }
            frame.clear();
            self.buffer = frame;
        }
        self.gather(bytes);
    }

    fn gather(&mut self, bytes: &[u8]) {
        if self.overlong || self.buffer.len() + bytes.len() > LONGEST {
            self.overlong = true;
            self.buffer.clear();
        } else {
            self.buffer.extend(bytes);
        }
    }

    /// Returns `None` if the frame is damaged.
    fn frame(&mut self, encoded: &mut [u8], each: &mut impl FnMut(Event<'_>)) -> Option<()> {
        let size = cobs::decode_in_place(encoded).ok()?;
        let (frame, sum) = encoded.get(..size)?.split_last_chunk::<CHECK>()?;
        if CHECKSUM.checksum(frame) != u32::from_le_bytes(*sum) {
            return None;
        }
        let (&[format, a, b], mut records) = frame.split_first_chunk::<HEAD>()?;
        if format != FORMAT {
            return None;
        }
        let sequence = u16::from_le_bytes([a, b]);
        let skipped = self
            .sequence
            .map_or(0, |last| sequence.wrapping_sub(last).wrapping_sub(1));
        self.sequence = Some(sequence);
        if skipped >= 1 << 15 {
            self.restarted = true;
        } else if skipped > 0 {
            each(Event::Missing(skipped));
        }
        while let Some((&[channel, codec, a, b], rest)) = records.split_first_chunk::<RECORD_HEAD>()
        {
            let size = usize::from(u16::from_le_bytes([a, b]));
            let (data, rest) = rest.split_at_checked(size)?;
            records = rest;
            // A record that nobody understands does not harm the others.
            let _ = self.record(channel, codec, data, each);
        }
        Some(())
    }

    fn record(
        &mut self,
        channel: u8,
        codec: u8,
        data: &[u8],
        each: &mut impl FnMut(Event<'_>),
    ) -> Option<()> {
        let restored;
        let data = if codec == 0 {
            data
        } else {
            let codec = self.codecs.iter().find(|c| c.id() == codec)?;
            let (size, block) = data.split_first_chunk()?;
            let mut to = vec![0; usize::from(u16::from_le_bytes(*size))];
            codec.decode(block, &mut to)?;
            restored = to;
            &restored
        };
        if channel == CONTROL {
            let (message, rest) = postcard::take_from_bytes(data).ok()?;
            return self.control(message, rest, each);
        }
        // Until a restarted device has introduced itself, its channels are unknown.
        let device = self.device.as_ref().filter(|_| !self.restarted)?;
        let event = device.sample(self.channels.get(&channel)?, data)?;
        remember(&mut self.samples, channel, data);
        each(event);
        Some(())
    }

    /// Reports a value that the device repeats, if it is news, or that it is still the same.
    fn state(&mut self, number: u8, data: &[u8], each: &mut impl FnMut(Event<'_>)) -> Option<()> {
        let device = self.device.as_ref()?;
        let channel = self.channels.get(&number)?;
        match News::compare(self.samples.get(&number), data)? {
            News::New => {
                let event = device.sample(channel, data)?;
                remember(&mut self.samples, number, data);
                each(event);
            }
            News::Same => {
                let (at, _, value) = split(data)?;
                each(Event::Unchanged {
                    name: &channel.name,
                    setting: false,
                    schema: &channel.schema,
                    now: device.seconds(device.now.max(at)),
                    value,
                });
            }
            News::Old => {}
        }
        Some(())
    }

    fn setting(&mut self, number: u8, data: &[u8], each: &mut impl FnMut(Event<'_>)) -> Option<()> {
        let device = self.device.as_ref()?;
        let input = self.inputs.get(&number)?;
        let (at, _, value) = split(data)?;
        match News::compare(self.settings.get(&number), data)? {
            News::New => {
                remember(&mut self.settings, number, data);
                each(Event::Setting {
                    input,
                    at: device.seconds(at),
                    value,
                });
            }
            News::Same => each(Event::Unchanged {
                name: &input.name,
                setting: true,
                schema: &input.schema,
                now: device.seconds(device.now.max(at)),
                value,
            }),
            News::Old => {}
        }
        Some(())
    }

    fn hello(&mut self, version: u32, hz: u64, now: u64, each: &mut impl FnMut(Event<'_>)) {
        // Neither is enough. A device in a boot loop always has the same uptime, and one
        // that lost its first frames can have any sequence number.
        let restarted = core::mem::take(&mut self.restarted);
        let same = |device: &Device| device.hz == hz && device.now <= now;
        if restarted || !self.device.as_ref().is_some_and(same) {
            self.channels.clear();
            self.inputs.clear();
            self.answers.clear();
            self.samples.clear();
            self.settings.clear();
            self.device = Some(Device {
                hz: hz.max(1),
                now,
                lost: 0,
            });
            each(Event::Started { version });
        } else if let Some(device) = &mut self.device {
            device.now = now;
        }
        each(Event::Clock { now, hz: hz.max(1) });
    }

    /// `None` if something is missing or makes no sense, which harms nothing else.
    fn control(
        &mut self,
        message: Control,
        rest: &[u8],
        each: &mut impl FnMut(Event<'_>),
    ) -> Option<()> {
        match message {
            Control::Hello { version, hz, now } => self.hello(version, hz, now, each),
            Control::Channel { channel, name } => {
                let schema = shape::read(rest)?;
                let described = Channel { name, schema };
                if self.channels.get(&channel) != Some(&described) {
                    self.channels.insert(channel, described);
                    each(Event::Opened(&self.channels[&channel]));
                }
            }
            // Until a restarted device has introduced itself, this could be about the last run.
            _ if self.restarted => {}
            Control::Answers { input } => {
                self.answers.insert(input, shape::read(rest)?);
            }
            Control::Input { input, name, kind } => {
                let schema = shape::read(rest)?;
                // Without the first half, wait for the next time.
                let answer = self.answers.get(&input).cloned()?;
                let described = Input {
                    name,
                    kind,
                    schema,
                    answer,
                    number: input,
                };
                if self.inputs.get(&input) != Some(&described) {
                    self.inputs.insert(input, described);
                    each(Event::Accepts(&self.inputs[&input]));
                }
            }
            Control::Welcome {
                client,
                since,
                now,
                room,
            } => {
                if let Some(device) = &self.device {
                    each(Event::Clock { now, hz: device.hz });
                    let room = usize::try_from(room).unwrap_or(usize::MAX);
                    each(Event::Welcome {
                        client,
                        since,
                        room,
                    });
                }
            }
            Control::Answer {
                client,
                input,
                number,
                outcome,
            } => each(Event::Answer {
                client,
                input,
                number,
                outcome,
                answer: rest,
            }),
            Control::Described { channels, inputs } => {
                let known = (self.channels.len(), self.inputs.len());
                if self.device.is_some() && known == (channels.into(), inputs.into()) {
                    each(Event::Described);
                }
            }
            // Without its description, wait for the next time.
            Control::State { channel } => {
                self.state(channel, rest, each)?;
            }
            Control::Setting { input } => {
                self.setting(input, rest, each)?;
            }
            Control::Lost(total) => {
                if let Some(device) = &mut self.device {
                    let new = total.saturating_sub(device.lost);
                    device.lost = total;
                    if new > 0 {
                        each(Event::Dropped(new));
                    }
                }
            }
        }
        Some(())
    }
}

impl Event<'_> {
    /// The value of a sample, a state or a setting, taken apart according to its type.
    #[must_use]
    pub fn value(&self) -> Option<Value> {
        match self {
            Self::Sample { channel, value, .. } => Value::read(&channel.schema, value),
            Self::Setting { input, value, .. } => Value::read(&input.schema, value),
            Self::Unchanged { schema, value, .. } => Value::read(schema, value),
            _ => None,
        }
    }
}
