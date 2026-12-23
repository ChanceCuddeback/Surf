//! What a computer does to get a message to the device.

use std::{
    collections::{BTreeMap, VecDeque},
    fmt,
    hash::{BuildHasher, Hasher, RandomState},
    marker::PhantomData,
    string::{String, ToString},
    time::{Duration, Instant},
    vec,
    vec::Vec,
};

use postcard_schema::{
    Schema,
    schema::{
        DataModelType as Ty, DataModelVariant as Variant, NamedType, NamedValue,
        owned::{
            OwnedDataModelType as OwnedTy, OwnedDataModelVariant as OwnedVariant, OwnedNamedType,
            OwnedNamedValue,
        },
    },
};
use serde::{Serialize, de::DeserializeOwned};

use super::{
    CHECK, CONTROL, Event, FORMAT, HEAD, Input, InputKind, Outcome, RECORD_HEAD, Request, Value,
    inbox::Envelope,
};
use crate::{
    black_box::CHECKSUM,
    def::{self, Messages},
};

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
/// How many answers wait to be picked up. A program that is not interested leaves them.
const ANSWERS: usize = 1_000;

/// Sends messages to a device.
///
/// A [`Client`](super::Client) does all of this for you. This is for programs that cannot use
/// `Read` and `Write`: it does no input or output by itself, so it works with any connection.
///
/// ```no_run
/// # use std::{io::{Read, Write}, time::{Duration, Instant}};
/// # use surf::link::{Receiver, Remote};
/// # #[derive(serde::Serialize, serde::Deserialize, surf::postcard_schema::Schema)]
/// # pub enum Valve { Open, Closed }
/// # surf::messages! { pub PUMP: Pump { valve: Command<Valve, bool> } }
/// # fn talk(mut port: impl Read + Write, start: bool) -> Result<(), Box<dyn std::error::Error>> {
/// # let (mut valve, mut buffer) = (None, [0; 1_024]);
/// let (mut receiver, mut remote) = (Receiver::new(), Remote::new());
/// loop {
///     // With a timeout of about 20 ms.
///     let size = port.read(&mut buffer)?;
///     let now = Instant::now();
///     receiver.feed(&buffer[..size], |event| remote.hear(&event, now));
///     if start {
///         valve = Some(remote.send(PUMP.valve, &Valve::Open, Duration::from_millis(500), now)?);
///     }
///     port.write_all(&remote.due(now))?;
///     if let Some(answer) = valve.and_then(|valve| remote.answer_to(valve)) {
///         println!("{answer}");
///     }
/// }
/// # }
/// ```
///
/// # What an answer means
///
/// - [`Answer::Done`]: it was carried out, once. For a setting: it was accepted.
/// - [`Answer::Refused`]: it was not carried out, and it will not be.
/// - [`Answer::Dropped`]: it was started, and nobody knows how far it got.
/// - [`Answer::Unknown`]: the connection broke at a bad moment, or the device restarted. It
///   was carried out once or not at all. Look at the device before you send it again.
#[derive(Debug)]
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
    channels: BTreeMap<String, OwnedNamedType>,
    /// Nothing is missing in the two above.
    described: bool,
    lines: BTreeMap<u8, Line>,
    answers: VecDeque<(u64, Answer<Reply>)>,
    receipts: u64,
}

#[derive(Clone, Copy, Debug)]
struct Welcome {
    since: u64,
    room: usize,
}

/// The messages for one input. Only the first one is on its way.
#[derive(Debug, Default)]
struct Line {
    number: u32,
    letters: VecDeque<Letter>,
    answer: Option<OwnedNamedType>,
}

#[derive(Debug)]
struct Letter {
    receipt: u64,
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
    const fn give_up(&self, why: Refusal) -> Answer<Reply> {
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

/// Stands for a message that was sent. `R` is the type of its answer.
pub struct Receipt<R = Reply> {
    number: u64,
    answer: PhantomData<fn() -> R>,
}

impl<R> Receipt<R> {
    const fn new(number: u64) -> Self {
        Self {
            number,
            answer: PhantomData,
        }
    }

    /// For [`Remote::answer`], which does not know the types.
    #[must_use]
    pub const fn untyped(self) -> Receipt {
        Receipt::new(self.number)
    }
}

impl<R> Clone for Receipt<R> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<R> Copy for Receipt<R> {}

impl<R> PartialEq for Receipt<R> {
    fn eq(&self, other: &Self) -> bool {
        self.number == other.number
    }
}

impl<R> Eq for Receipt<R> {}

impl<R> PartialOrd for Receipt<R> {
    fn partial_cmp(&self, other: &Self) -> Option<core::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

/// Later ones are larger.
impl<R> Ord for Receipt<R> {
    fn cmp(&self, other: &Self) -> core::cmp::Ordering {
        self.number.cmp(&other.number)
    }
}

impl<R> core::hash::Hash for Receipt<R> {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.number.hash(state);
    }
}

impl<R> fmt::Debug for Receipt<R> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Receipt").field(&self.number).finish()
    }
}

/// What became of a message. See [`Remote`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<R> {
    /// Carried out, with this result.
    Done(R),
    /// Certainly not carried out.
    Refused(Refusal),
    /// Started, but there was no answer.
    Dropped,
    /// Carried out once or not at all.
    Unknown,
}

/// Why a message was not carried out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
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

/// The result of a command whose type this program does not know.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Reply {
    bytes: Vec<u8>,
    schema: OwnedNamedType,
}

impl Reply {
    /// The result, if it has this type.
    #[must_use]
    pub fn read<R: DeserializeOwned + Schema>(&self) -> Option<R> {
        let same = self.schema == R::SCHEMA.into();
        same.then(|| postcard::from_bytes(&self.bytes).ok())?
    }

    /// The result, taken apart according to its type.
    #[must_use]
    pub fn value(&self) -> Option<Value> {
        Value::read(&self.schema, &self.bytes)
    }
}

impl<R> fmt::Display for Answer<R> {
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
#[derive(thiserror::Error, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SendError {
    /// The device has not described an input with this name. That can take a second after
    /// connecting.
    #[error("the device has no input with this name")]
    NoSuchInput,
    /// The device and this program have different definitions of this message.
    #[error(transparent)]
    Different(Difference),
    /// The time limit has to be more than zero and at most 10 seconds.
    #[error("the time limit has to be between 0 and 10 seconds")]
    BadLimit,
    /// The value cannot be written in the `postcard` format.
    #[error("the value cannot be written")]
    NotSerializable,
}

/// What the device and this program do not agree on. See [`Remote::check`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Difference {
    /// The name of the message.
    pub name: String,
    /// What is different.
    pub what: Mismatch,
}

/// A difference between two definitions of a message.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Mismatch {
    /// The device has no such message in this direction.
    Missing,
    /// One is a setting and the other one a command.
    Kind {
        /// What the device says.
        device: InputKind,
    },
    /// The values have another type.
    Type {
        /// What the device says.
        device: String,
        /// What this program says.
        program: String,
    },
    /// The answers have another type.
    Answer {
        /// What the device says.
        device: String,
        /// What this program says.
        program: String,
    },
}

impl std::error::Error for Difference {}

impl fmt::Display for Difference {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = &self.name;
        match &self.what {
            Mismatch::Missing => write!(f, "{name}: the device does not have it"),
            Mismatch::Kind { device } => {
                let (device, program) = match device {
                    InputKind::Setting => ("setting", "command"),
                    InputKind::Command => ("command", "setting"),
                };
                write!(
                    f,
                    "{name}: a {device} on the device, a {program} in this program"
                )
            }
            Mismatch::Type { device, program } => {
                write!(
                    f,
                    "{name}: {device} on the device, {program} in this program"
                )
            }
            Mismatch::Answer { device, program } => {
                write!(
                    f,
                    "{name}: answered with {device} by the device, with {program} in this program"
                )
            }
        }
    }
}

/// Whether two descriptions of a type are the same. This runs for every reading, so it does
/// not make copies.
fn same(a: &NamedType, b: &OwnedNamedType) -> bool {
    fn all(a: &[&NamedType], b: &[OwnedNamedType]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a, b))
    }
    fn fields(a: &[&NamedValue], b: &[OwnedNamedValue]) -> bool {
        let same = |(a, b): (&&NamedValue, &OwnedNamedValue)| a.name == b.name && same(a.ty, &b.ty);
        a.len() == b.len() && a.iter().zip(b).all(same)
    }

    a.name == b.name
        && match (a.ty, &b.ty) {
            (Ty::Option(a), OwnedTy::Option(b))
            | (Ty::NewtypeStruct(a), OwnedTy::NewtypeStruct(b))
            | (Ty::Seq(a), OwnedTy::Seq(b)) => same(a, b),
            (Ty::Tuple(a), OwnedTy::Tuple(b)) | (Ty::TupleStruct(a), OwnedTy::TupleStruct(b)) => {
                all(a, b)
            }
            (Ty::Struct(a), OwnedTy::Struct(b)) => fields(a, b),
            (Ty::Map { key, val }, OwnedTy::Map { key: k, val: v }) => same(key, k) && same(val, v),
            (Ty::Enum(a), OwnedTy::Enum(b)) => {
                a.len() == b.len()
                    && a.iter().zip(b).all(|(a, b)| {
                        a.name == b.name
                            && match (a.ty, &b.ty) {
                                (Variant::UnitVariant, OwnedVariant::UnitVariant) => true,
                                (Variant::NewtypeVariant(a), OwnedVariant::NewtypeVariant(b)) => {
                                    same(a, b)
                                }
                                (Variant::TupleVariant(a), OwnedVariant::TupleVariant(b)) => {
                                    all(a, b)
                                }
                                (Variant::StructVariant(a), OwnedVariant::StructVariant(b)) => {
                                    fields(a, b)
                                }
                                _ => false,
                            }
                    })
            }
            // The rest has nothing inside.
            (a, b) => OwnedTy::from(a) == *b,
        }
}

/// A value from the device.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading<T> {
    /// When it was taken, in seconds since the device started. For a [`State`](def::State) or a
    /// [`Setting`](def::Setting), since when it holds.
    pub at: f64,
    /// How far off that may be, in seconds.
    pub timing: f64,
    /// The value itself.
    pub value: T,
}

fn read<T: DeserializeOwned + Schema>(name: &str, event: &Event<'_>) -> Option<Reading<T>> {
    let Event::Sample {
        channel,
        at,
        timing,
        value,
        ..
    } = event
    else {
        return None;
    };
    let mine = channel.name == name && same(T::SCHEMA, &channel.schema);
    let value = mine.then(|| postcard::from_bytes(value).ok())??;
    Some(Reading {
        at: *at,
        timing: *timing,
        value,
    })
}

impl<T: DeserializeOwned + Schema> def::Stream<T> {
    /// The value, if this event is one of this stream.
    ///
    /// `None` for everything else, also if the device sends another type under this name.
    /// [`Remote::check`] finds that.
    #[must_use]
    pub fn read(&self, event: &Event<'_>) -> Option<Reading<T>> {
        read(self.name(), event)
    }
}

impl<T: DeserializeOwned + Schema> def::State<T> {
    /// The value, if this event says that it has changed, or tells it for the first time.
    #[must_use]
    pub fn read(&self, event: &Event<'_>) -> Option<Reading<T>> {
        read(self.name(), event)
    }
}

impl<T: DeserializeOwned + Schema> def::Setting<T> {
    /// The value, if this event says that it has changed, or tells it for the first time. It
    /// does not matter who has changed it.
    #[must_use]
    pub fn read(&self, event: &Event<'_>) -> Option<Reading<T>> {
        let Event::Setting { input, at, value } = event else {
            return None;
        };
        let mine = input.name == self.name() && same(T::SCHEMA, &input.schema);
        let value = mine.then(|| postcard::from_bytes(value).ok())??;
        Some(Reading {
            at: *at,
            timing: 0.0,
            value,
        })
    }
}

impl Default for Remote {
    fn default() -> Self {
        Self::new()
    }
}

impl Remote {
    /// Sends nothing until there is a message.
    #[must_use]
    pub fn new() -> Self {
        Self {
            client: random(),
            sequence: 0,
            hz: 1,
            looks: VecDeque::new(),
            welcome: None,
            join: None,
            inputs: BTreeMap::new(),
            channels: BTreeMap::new(),
            described: false,
            lines: BTreeMap::new(),
            answers: VecDeque::new(),
            receipts: 0,
        }
    }

    /// What the device takes, by name.
    pub fn inputs(&self) -> impl Iterator<Item = &Input> {
        self.inputs.values()
    }

    /// Compares definitions with what the device has. An empty list means that they fit.
    /// `None` if the device has not described everything yet, which takes up to a second after
    /// connecting.
    ///
    /// What only the device has does not matter.
    pub fn check(&self, messages: &impl Messages) -> Option<Vec<Difference>> {
        let mut differences = vec![];
        messages.each(&mut |definition| differences.extend(self.difference(&definition)));
        self.described.then_some(differences)
    }

    fn difference(&self, definition: &def::Description) -> Option<Difference> {
        let compare = |a: &NamedType, b: &OwnedNamedType| {
            let texts = || (b.to_string(), OwnedNamedType::from(a).to_string());
            (!same(a, b)).then(texts)
        };
        let types = |b| {
            let (device, program) = compare(definition.schema, b)?;
            Some(Mismatch::Type { device, program })
        };
        let answers = |b| {
            let (device, program) = compare(definition.answer, b)?;
            Some(Mismatch::Answer { device, program })
        };
        let kind = match definition.kind {
            def::MessageKind::Stream | def::MessageKind::State => None,
            def::MessageKind::Setting => Some(InputKind::Setting),
            def::MessageKind::Command => Some(InputKind::Command),
        };
        let what = if let Some(kind) = kind {
            match self.inputs.get(definition.name) {
                None => Some(Mismatch::Missing),
                Some(input) if input.kind != kind => Some(Mismatch::Kind { device: input.kind }),
                Some(input) => types(&input.schema).or_else(|| answers(&input.answer)),
            }
        } else {
            match self.channels.get(definition.name) {
                None => Some(Mismatch::Missing),
                Some(schema) => types(schema),
            }
        };
        what.map(|what| Difference {
            name: definition.name.into(),
            what,
        })
    }

    /// Sends `value` to a [`Setting`](def::Setting) or [`Command`](def::Command) of
    /// [`messages!`](crate::messages).
    ///
    /// The device must not start with it after `limit`, which can be up to 10 seconds. A
    /// setting replaces older ones that have not been sent. Commands wait for the ones before
    /// them, and their time runs meanwhile.
    ///
    /// # Errors
    ///
    /// [`SendError`] if the device has no such input, or if it defines it differently, or if
    /// `limit` is out of range. Then nothing is sent.
    #[expect(
        clippy::needless_pass_by_value,
        reason = "`to` is a type without data, so `&` would only be noise"
    )]
    pub fn send<D: def::ToDevice>(
        &mut self,
        to: D,
        value: &D::Value,
        limit: Duration,
        now: Instant,
    ) -> Result<Receipt<D::Answer>, SendError>
    where
        D::Value: Serialize,
    {
        let definition = to.describe();
        if let Some(difference) = self.difference(&definition) {
            return Err(match difference.what {
                Mismatch::Missing => SendError::NoSuchInput,
                _ => SendError::Different(difference),
            });
        }
        let bytes = postcard::to_allocvec(value).map_err(|_| SendError::NotSerializable)?;
        let receipt = self.send_bytes(definition.name, bytes, limit, now)?;
        Ok(Receipt::new(receipt.number))
    }

    /// Like [`send`](Self::send) for a value that is already in the `postcard` format. It is
    /// up to you that the type is right. The device refuses only what it cannot read.
    ///
    /// # Errors
    ///
    /// [`SendError`] if the device has no such input, or if `limit` is out of range.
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
        let receipt = self.receipts;
        let line = self.lines.entry(input.number).or_default();
        line.answer = Some(input.answer.clone());
        if input.kind == InputKind::Setting {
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
        Ok(Receipt::new(receipt))
    }

    /// The answer to this message, if it has come in. It is given only once.
    ///
    /// Up to 1000 answers are kept until someone asks for them.
    pub fn answer_to<R: DeserializeOwned>(&mut self, receipt: Receipt<R>) -> Option<Answer<R>> {
        let mine = |(number, _): &(u64, _)| *number == receipt.number;
        let (_, answer) = self.answers.remove(self.answers.iter().position(mine)?)?;
        Some(match answer {
            // `send` has compared the types, so this cannot fail.
            Answer::Done(reply) => {
                postcard::from_bytes(&reply.bytes).map_or(Answer::Dropped, Answer::Done)
            }
            Answer::Refused(why) => Answer::Refused(why),
            Answer::Dropped => Answer::Dropped,
            Answer::Unknown => Answer::Unknown,
        })
    }

    /// The next answer that has come in, to any message. This is for programs that do not know
    /// the types, and others use [`answer_to`](Self::answer_to).
    pub fn answer(&mut self) -> Option<(Receipt, Answer<Reply>)> {
        let (receipt, answer) = self.answers.pop_front()?;
        Some((Receipt::new(receipt), answer))
    }

    /// Whether some messages have no answer yet.
    #[must_use]
    pub fn is_waiting(&self) -> bool {
        self.lines.values().any(|line| !line.letters.is_empty())
    }

    /// What the device's clock shows at least. It can be ahead of this by as long as its last
    /// messages took to get here.
    fn clock(&self, now: Instant) -> Option<u64> {
        let show = |(at, ticks): &(Instant, u64)| {
            let passed = now.saturating_duration_since(*at);
            ticks + in_ticks(passed, self.hz)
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
                self.channels.clear();
                self.described = false;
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
            Event::Opened(channel) => {
                let schema = channel.schema.clone();
                self.channels.insert(channel.name.clone(), schema);
            }
            Event::Described => self.described = true,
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
        let old = self.answers.len().saturating_sub(ANSWERS);
        self.answers.drain(..old);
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
                    let left = letter.limit.saturating_duration_since(now);
                    (line.number, clock + in_ticks(left, self.hz))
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

/// How often a clock with `hz` ticks per second ticks in this time.
#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "times are not negative, and a fraction of a tick does not matter"
)]
fn in_ticks(time: Duration, hz: u64) -> u64 {
    (time.as_secs_f64() * hz as f64) as u64
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "half of the random bits are enough"
)]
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
