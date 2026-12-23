//! What a computer does to get a message to the device.

use std::{
    collections::{BTreeMap, VecDeque},
    fmt,
    hash::{BuildHasher, Hasher, RandomState},
    string::{String, ToString},
    time::{Duration, Instant},
    vec,
    vec::Vec,
};

use postcard_schema::{Schema, schema::owned::OwnedNamedType};
use serde::{Serialize, de::DeserializeOwned};

use super::{
    CHECK, CONTROL, Event, FORMAT, HEAD, Input, Kind, Outcome, RECORD_HEAD, Request, Value,
    inbox::Envelope,
};
use crate::black_box::CHECKSUM;

/// The longest time limit for a message.
const LONGEST: Duration = Duration::from_secs(10);
/// How long to wait before something is sent again. It doubles every time, up to the second one.
const AGAIN: Duration = Duration::from_millis(100);
const LATER: Duration = Duration::from_millis(500);
/// How long to ask for the answer after the time limit.
const GRACE: Duration = Duration::from_secs(1);
/// How long a device that works on a command may be silent, although it is asked.
const SILENCE: Duration = Duration::from_secs(3);
/// How many looks at the device's clock to remember.
const LOOKS: usize = 10;

/// Sends messages to a device.
///
/// It does no input or output by itself, so it works with any kind of connection:
///
/// ```ignore
/// let (mut receiver, mut remote) = (Receiver::new(), Remote::new());
/// loop {
///     // With a timeout of about 20 ms.
///     let size = port.read(&mut buffer)?;
///     let now = Instant::now();
///     receiver.feed(&buffer[..size], |event| remote.hear(&event, now));
///     if start {
///         valve = remote.send("valve", &Valve::Open, Duration::from_millis(500), now)?;
///     }
///     port.write_all(&remote.due(now))?;
///     while let Some((receipt, answer)) = remote.answer() {
///         println!("{answer}");
///     }
/// }
/// ```
///
/// # What an answer means
///
/// - [`Answer::Done`]: it was carried out, once. For a setting: it was accepted.
/// - [`Answer::Refused`]: it was not carried out, and it will not be.
/// - [`Answer::Dropped`]: it was started, and nobody knows how far it got.
/// - [`Answer::Unknown`]: the connection broke at a bad moment, or the device restarted. It
///   was carried out once or not at all. Look at the device before you send it again.
pub struct Remote {
    client: u32,
    sequence: u16,
    hz: u64,
    /// What the device's clock showed, and when that arrived.
    looks: VecDeque<(Instant, u64)>,
    welcome: Option<Welcome>,
    /// When to ask to join next.
    join: Option<Instant>,
    inputs: BTreeMap<String, Input>,
    lines: BTreeMap<u8, Line>,
    answers: VecDeque<(Receipt, Answer)>,
    receipts: u64,
}

#[derive(Clone, Copy)]
struct Welcome {
    since: u64,
    room: usize,
}

/// The messages for one input. Only the first one is on its way.
#[derive(Default)]
struct Line {
    number: u32,
    letters: VecDeque<Letter>,
    answer: Option<OwnedNamedType>,
}

struct Letter {
    receipt: Receipt,
    data: Vec<u8>,
    /// It must not be started after this.
    limit: Instant,
    /// The number and the limit by the device's clock, once it was sent.
    sent_as: Option<(u32, u64)>,
    /// How many copies were sent.
    copies: u32,
    /// When the device last said that it works on it.
    working: Option<Instant>,
    next: Option<Instant>,
}

impl Letter {
    /// What to say if nothing more will come.
    const fn give_up(&self, why: Refusal) -> Answer {
        if self.copies == 0 {
            Answer::Refused(why)
        } else {
            Answer::Unknown
        }
    }

    /// When to give up.
    fn end(&self) -> Instant {
        match self.working {
            Some(working) => working + SILENCE,
            None if self.copies == 0 => self.limit,
            None => self.limit + GRACE,
        }
    }
}

/// Stands for a message that was sent. The answer has the same one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Receipt(u64);

/// What became of a message. See [`Remote`].
#[derive(Clone, Debug, PartialEq)]
pub enum Answer {
    /// Carried out, with this result.
    Done(Reply),
    /// Certainly not carried out.
    Refused(Refusal),
    /// Started, but there was no answer.
    Dropped,
    /// Carried out once or not at all.
    Unknown,
}

/// Why a message was not carried out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The time limit was over before it was started.
    TooLate,
    /// The device cannot make sense of it.
    Invalid,
    /// The setting does not allow this value.
    NotAllowed,
    /// It is larger than the buffer that the device receives with.
    TooLarge,
    /// A newer value of the same setting took its place before it was sent.
    Replaced,
    /// The device restarted before it was sent.
    Restarted,
}

/// The result of a command.
#[derive(Clone, Debug, PartialEq)]
pub struct Reply {
    bytes: Vec<u8>,
    schema: OwnedNamedType,
}

impl Reply {
    /// The result, if it has this type.
    pub fn read<R: DeserializeOwned + Schema>(&self) -> Option<R> {
        let same = self.schema == R::SCHEMA.into();
        same.then(|| postcard::from_bytes(&self.bytes).ok())?
    }

    /// The result, taken apart according to its type.
    pub fn value(&self) -> Option<Value> {
        Value::read(&self.schema, &self.bytes)
    }
}

impl fmt::Display for Answer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Done(_) => "done",
            Self::Refused(why) => match why {
                Refusal::TooLate => "not done, because the time limit was over",
                Refusal::Invalid => "not done, because the device cannot make sense of it",
                Refusal::NotAllowed => "not done, because the device does not allow this value",
                Refusal::TooLarge => "not done, because it is too large for the device",
                Refusal::Replaced => "not done, because a newer value took its place",
                Refusal::Restarted => "not done, because the device restarted",
            },
            Self::Dropped => "started, but nobody knows how far it got",
            Self::Unknown => "unknown: it was done once or not at all",
        })
    }
}

/// Why a message cannot be sent at all.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SendError {
    /// The device has not described an input with this name. That can take a second after
    /// connecting.
    NoSuchInput,
    /// The device expects another type.
    WrongType {
        /// What it expects.
        expected: String,
        /// What you gave.
        given: String,
    },
    /// The time limit has to be more than zero and at most 10 seconds.
    BadLimit,
    /// The value cannot be written in the `postcard` format.
    NotSerializable,
}

impl fmt::Display for SendError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoSuchInput => f.write_str("the device has no input with this name"),
            Self::WrongType { expected, given } => {
                write!(f, "the device expects {expected}, not {given}")
            }
            Self::BadLimit => f.write_str("the time limit has to be between 0 and 10 seconds"),
            Self::NotSerializable => f.write_str("the value cannot be written"),
        }
    }
}

impl std::error::Error for SendError {}

impl Default for Remote {
    fn default() -> Self {
        Self::new()
    }
}

impl Remote {
    /// Sends nothing until there is a message.
    pub fn new() -> Self {
        Self {
            client: random(),
            sequence: 0,
            hz: 1,
            looks: VecDeque::new(),
            welcome: None,
            join: None,
            inputs: BTreeMap::new(),
            lines: BTreeMap::new(),
            answers: VecDeque::new(),
            receipts: 0,
        }
    }

    /// What the device takes, by name.
    pub fn inputs(&self) -> impl Iterator<Item = &Input> {
        self.inputs.values()
    }

    /// Sends `value` to the input called `name`.
    ///
    /// The device must not start with it after `limit`, which can be up to 10 seconds. A
    /// setting replaces older ones that have not been sent. Commands wait for the ones before
    /// them, and their time runs meanwhile.
    pub fn send<T: Serialize + Schema>(
        &mut self,
        name: &str,
        value: &T,
        limit: Duration,
        now: Instant,
    ) -> Result<Receipt, SendError> {
        let input = self.inputs.get(name).ok_or(SendError::NoSuchInput)?;
        let given = T::SCHEMA.into();
        if input.schema != given {
            return Err(SendError::WrongType {
                expected: input.schema.to_string(),
                given: given.to_string(),
            });
        }
        let bytes = postcard::to_allocvec(value).map_err(|_| SendError::NotSerializable)?;
        self.send_bytes(name, bytes, limit, now)
    }

    /// Like [`send`](Self::send) for a value that is already in the `postcard` format. It is
    /// up to you that the type is right. The device refuses only what it cannot read.
    pub fn send_bytes(
        &mut self,
        name: &str,
        bytes: Vec<u8>,
        limit: Duration,
        now: Instant,
    ) -> Result<Receipt, SendError> {
        let input = self.inputs.get(name).ok_or(SendError::NoSuchInput)?;
        if limit.is_zero() || limit > LONGEST {
            return Err(SendError::BadLimit);
        }
        self.receipts += 1;
        let receipt = Receipt(self.receipts);
        let line = self.lines.entry(input.number).or_default();
        line.answer = Some(input.answer.clone());
        if input.kind == Kind::Setting {
            for old in line.letters.drain(..) {
                let answer = old.give_up(Refusal::Replaced);
                self.answers.push_back((old.receipt, answer));
            }
        }
        line.letters.push_back(Letter {
            receipt,
            data: bytes,
            limit: now + limit,
            sent_as: None,
            copies: 0,
            working: None,
            next: None,
        });
        Ok(receipt)
    }

    /// The next answer that has come in.
    pub fn answer(&mut self) -> Option<(Receipt, Answer)> {
        self.answers.pop_front()
    }

    /// Whether some messages have no answer yet.
    pub fn is_waiting(&self) -> bool {
        self.lines.values().any(|line| !line.letters.is_empty())
    }

    /// What the device's clock shows at least. It can be ahead of this by as long as its last
    /// messages took to get here.
    fn clock(&self, now: Instant) -> Option<u64> {
        let show = |(at, ticks): &(Instant, u64)| {
            let passed = now.saturating_duration_since(*at).as_secs_f64();
            ticks + (passed * self.hz as f64) as u64
        };
        self.looks.iter().map(show).max()
    }

    /// Takes note of what the device says. Pass on every [`Event`] of the
    /// [`Receiver`](super::Receiver).
    pub fn hear(&mut self, event: &Event<'_>, now: Instant) {
        match *event {
            Event::Started { .. } => {
                for letter in self.lines.values_mut().flat_map(|l| l.letters.drain(..)) {
                    let answer = letter.give_up(Refusal::Restarted);
                    self.answers.push_back((letter.receipt, answer));
                }
                self.inputs.clear();
                self.lines.clear();
                self.looks.clear();
                // The numbers start again, and it may not have restarted after all.
                self.rejoin();
            }
            Event::Clock { now: ticks, hz } => {
                self.hz = hz;
                if self.looks.len() == LOOKS {
                    // Clocks drift, so old ones are of no use.
                    self.looks.pop_front();
                }
                self.looks.push_back((now, ticks));
            }
            Event::Accepts(input) => {
                self.inputs.insert(input.name.clone(), input.clone());
            }
            Event::Welcome {
                client,
                since,
                room,
            } if client == self.client => {
                if self.welcome.is_some_and(|old| old.since != since) {
                    // It restarted, although nothing else has shown that.
                    self.rejoin();
                    return;
                }
                self.welcome = Some(Welcome { since, room });
            }
            Event::Answer {
                client,
                input,
                number,
                outcome,
                answer,
            } if client == self.client => self.outcome(input, number, outcome, answer, now),
            _ => {}
        }
    }

    /// Joins again, because the device has restarted or has forgotten this computer. What was on
    /// its way may have been carried out before that, so it must not be sent again.
    fn rejoin(&mut self) {
        // The device must not take new messages for copies of old ones.
        self.client = random();
        (self.welcome, self.join) = (None, None);
        for line in self.lines.values_mut() {
            if let Some(letter) = line.letters.pop_front_if(|l| l.copies > 0) {
                self.answers.push_back((letter.receipt, Answer::Unknown));
            }
        }
    }

    fn outcome(&mut self, input: u8, number: u32, outcome: Outcome, bytes: &[u8], now: Instant) {
        let Some(line) = self.lines.get_mut(&input) else {
            return;
        };
        let current = |l: &&mut Letter| l.sent_as.is_some_and(|(n, _)| n == number);
        let Some(letter) = line.letters.front_mut().filter(current) else {
            return;
        };
        let refused = |why| Some(Answer::Refused(why));
        let answer = match outcome {
            Outcome::Done => line.answer.clone().map(|schema| {
                let bytes = bytes.to_vec();
                Answer::Done(Reply { bytes, schema })
            }),
            Outcome::Dropped => Some(Answer::Dropped),
            // The device knows for sure that these were never started, and never will be.
            Outcome::TooLate | Outcome::Expired => refused(Refusal::TooLate),
            Outcome::Invalid => refused(Refusal::Invalid),
            Outcome::NotAllowed => refused(Refusal::NotAllowed),
            Outcome::Working => {
                letter.working = Some(now);
                letter.next = Some(now + LATER);
                None
            }
            // Ask again later. After the time limit, the device will say `Expired`.
            Outcome::Busy => None,
            Outcome::Forgotten | Outcome::Unwelcome => return self.rejoin(),
        };
        if let Some(answer) = answer {
            self.answers.push_back((letter.receipt, answer));
            line.letters.pop_front();
        }
    }

    /// Returns what has to be written to the connection now. Call it about every 20 ms, and
    /// after [`send`](Self::send).
    pub fn due(&mut self, now: Instant) -> Vec<u8> {
        let clock = self.clock(now);
        let mut out = vec![];
        let (welcome, client) = (self.welcome, self.client);
        for (input, line) in &mut self.lines {
            while let Some(letter) = line.letters.front_mut() {
                if letter.end() <= now {
                    let answer = letter.give_up(Refusal::TooLate);
                    self.answers.push_back((letter.receipt, answer));
                    line.letters.pop_front();
                    continue;
                }
                let (Some(welcome), Some(clock)) = (welcome, clock) else {
                    break;
                };
                if letter.next.is_some_and(|next| now < next) {
                    break;
                }
                let (number, deadline) = *letter.sent_as.get_or_insert_with(|| {
                    line.number += 1;
                    let left = letter.limit.saturating_duration_since(now).as_secs_f64();
                    (line.number, clock + (left * self.hz as f64) as u64)
                });
                let envelope = Envelope {
                    client,
                    since: welcome.since,
                    number,
                    deadline,
                };
                let mut data = postcard::to_allocvec(&envelope).unwrap_or_default();
                data.extend(&letter.data);
                let frame = frame(&mut self.sequence, *input, &data);
                // Zeros at both ends do not count.
                let Some(frame) = frame.filter(|frame| frame.len() - 2 <= welcome.room) else {
                    let answer = letter.give_up(Refusal::TooLarge);
                    self.answers.push_back((letter.receipt, answer));
                    line.letters.pop_front();
                    continue;
                };
                out.extend(frame);
                let wait = AGAIN * (1 << letter.copies.min(3));
                letter.next = Some(now + wait.min(LATER));
                letter.copies += 1;
                break;
            }
        }
        let wanted = self.welcome.is_none() && clock.is_some() && self.is_waiting();
        if wanted && self.join.is_none_or(|at| at <= now) {
            let join = postcard::to_allocvec(&Request::Join { client });
            out.extend(
                frame(&mut self.sequence, CONTROL, &join.unwrap_or_default())
                    .into_iter()
                    .flatten(),
            );
            self.join = Some(now + 2 * AGAIN);
        }
        out
    }
}

fn random() -> u32 {
    // The keys of every hasher are random.
    RandomState::new().build_hasher().finish() as u32
}

/// A frame with one record. It starts with a zero too, so that garbage from before does not
/// harm it. `None` if it is too large.
fn frame(sequence: &mut u16, channel: u8, data: &[u8]) -> Option<Vec<u8>> {
    *sequence = sequence.wrapping_add(1);
    let mut plain = Vec::with_capacity(HEAD + RECORD_HEAD + data.len() + CHECK);
    plain.push(FORMAT);
    plain.extend(sequence.to_le_bytes());
    plain.extend([channel, 0]);
    plain.extend(u16::try_from(data.len()).ok()?.to_le_bytes());
    plain.extend(data);
    plain.extend(CHECKSUM.checksum(&plain).to_le_bytes());
    let mut frame = vec![0];
    frame.resize(1 + cobs::max_encoding_length(plain.len()), 0);
    let size = cobs::encode(&plain, &mut frame[1..]);
    frame.truncate(1 + size);
    frame.push(0);
    Some(frame)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_clock_goes_by_the_fastest_message() {
        let start = Instant::now();
        let at = |ms| start + Duration::from_millis(ms);
        let mut remote = Remote::new();
        let mut look = |arrived, now| remote.hear(&Event::Clock { now, hz: 1_000 }, at(arrived));
        // They took 300, 20 and 500 ms.
        look(1_300, 1_000);
        look(2_020, 2_000);
        look(3_500, 3_000);
        assert_eq!(remote.clock(at(4_000)), Some(3_980));
        // Old ones do not count, because clocks drift.
        for i in 0..10 {
            remote.hear(
                &Event::Clock {
                    now: 5_000,
                    hz: 1_000,
                },
                at(5_400 + i),
            );
        }
        assert_eq!(remote.clock(at(6_000)), Some(5_600));
    }
}
