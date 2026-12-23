//! What the device does with messages from a computer.

use core::{cell::RefCell, future::poll_fn, task::Poll, task::Waker};

use embassy_sync::{
    blocking_mutex::{
        Mutex,
        raw::{CriticalSectionRawMutex, RawMutex},
    },
    waitqueue::WakerRegistration,
};
use embassy_time::{Duration, Instant};
use postcard_schema::{Schema, schema::NamedType};
use serde::{Deserialize, Serialize, de::DeserializeOwned};

use super::{Control, state::with_head};
use crate::opaque::opaque;
use crate::{
    Sample, Source,
    def::{self, Definition},
};

/// The longest time limit that a message can have, with some room for clocks that differ.
const LONGEST: Duration = Duration::from_secs(11);
/// How many computers an input remembers.
const CLIENTS: usize = 4;

/// How an input treats messages.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InputKind {
    /// Only the newest one counts. See [`Setting`].
    Setting,
    /// Each one counts once, in order. See [`Commands`].
    Command,
}

/// What became of a message. New ones go at the end.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Outcome {
    /// Carried out. The answer follows.
    Done,
    /// Someone took it, but did not answer.
    Dropped,
    /// It was accepted, but nobody took it in time. It will not be carried out.
    TooLate,
    /// It was accepted, and the answer comes later.
    Working,
    /// It came too late. It was never accepted, and it never will be.
    Expired,
    /// It was accepted once, or may have been, and nothing more is known. The sender has to join
    /// again as someone else.
    Forgotten,
    /// There is no room at the moment.
    Busy,
    /// The bytes do not match the type, or there is no such input.
    Invalid,
    /// The check of the setting did not allow this value.
    NotAllowed,
    /// The sender has to join first, because the device has restarted or has forgotten it.
    Unwelcome,
}

/// Where a message comes from and how long it is valid. The value comes behind it.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Envelope {
    /// Picked at random by the sender.
    pub client: u32,
    /// What the device said when the sender joined. It proves that both mean the same run.
    pub since: u64,
    /// Counts the messages of this client to this input.
    pub number: u32,
    /// Nothing is started after this, in ticks of the device's clock.
    pub deadline: u64,
}

impl Envelope {
    const fn deadline(&self) -> Instant {
        Instant::from_ticks(self.deadline)
    }

    /// Why it must not be accepted at `now`.
    fn refused(&self, now: Instant) -> Option<Outcome> {
        if self.deadline() < now {
            Some(Outcome::Expired)
        } else if self.deadline() > now + LONGEST {
            Some(Outcome::Invalid)
        } else {
            None
        }
    }
}

/// The highest number that was accepted from each computer.
///
/// This is what makes it safe to say that something was not carried out: a computer uses each
/// number once and counts up.
struct Memory {
    clients: [Option<Accepted>; CLIENTS],
    /// When the newest message was accepted whose computer is not remembered any more.
    forgotten: Option<Instant>,
}

#[derive(Clone, Copy)]
struct Accepted {
    client: u32,
    number: u32,
    at: Instant,
}

impl Memory {
    const fn new() -> Self {
        Self {
            clients: [None; CLIENTS],
            forgotten: None,
        }
    }

    /// Whether this message, or a newer one from the same computer, was accepted before. `None`
    /// if that is not certain. The computer then has to join again to be told apart from others.
    fn knows(&self, envelope: &Envelope) -> Option<bool> {
        let mut clients = self.clients.iter().flatten();
        if let Some(last) = clients.find(|c| c.client == envelope.client) {
            return Some(envelope.number <= last.number);
        }
        // Not if the computer joined after everything that was forgotten.
        let since = Instant::from_ticks(envelope.since);
        let doubt = self.forgotten.is_some_and(|at| at >= since);
        (!doubt).then_some(false)
    }

    fn accept(&mut self, envelope: &Envelope, at: Instant) {
        let known = |c: &Option<Accepted>| c.is_some_and(|c| c.client == envelope.client);
        // Otherwise an empty place, or that of whoever was silent for longest.
        let oldest = |(_, c): &(usize, &Option<Accepted>)| c.map(|c| c.at);
        let place = self.clients.iter().position(known);
        let place = place.or_else(|| {
            let places = self.clients.iter().enumerate();
            places.min_by_key(oldest).map(|(i, _)| i)
        });
        let Some(place) = place.and_then(|i| self.clients.get_mut(i)) else {
            return;
        };
        let new = Accepted {
            client: envelope.client,
            number: envelope.number,
            at,
        };
        if let Some(old) = place.replace(new).filter(|old| old.client != new.client) {
            self.forgotten = self.forgotten.max(Some(old.at));
        }
    }
}

/// A place for messages, whatever their type is. Sealed, because the link relies on it.
pub trait Inbox: Sync {
    #[doc(hidden)]
    fn describe(&self) -> Description;

    /// Takes a message. Returns what to tell the sender right now, if anything.
    #[doc(hidden)]
    fn take(&self, envelope: &Envelope, data: &[u8], now: Instant) -> Option<Outcome>;

    /// Writes an answer that is due, and returns its size.
    #[doc(hidden)]
    fn answer(&self, input: u8, to: &mut [u8]) -> Option<usize>;

    /// Whether an answer is due. Wakes `waker` when there is a new one.
    #[doc(hidden)]
    fn due(&self, waker: Option<&Waker>) -> bool;

    /// Writes the value that counts right now, if there is one, and returns its size.
    #[doc(hidden)]
    fn report(&self, input: u8, to: &mut [u8]) -> Option<usize> {
        let _ = (input, to);
        None
    }

    /// Panics if it was set up wrongly. `room` is as large as a message to the computer.
    #[doc(hidden)]
    fn verify(&self, room: &mut [u8]) {
        let _ = room;
    }
}

/// Which definition belongs to an inbox.
#[diagnostic::on_unimplemented(message = "this cannot take messages")]
pub trait Defined: Inbox {
    /// The kind of definition, with the same types.
    type Definition: From<&'static str> + Definition;
}

impl<T, M> Defined for Setting<T, M>
where
    M: RawMutex + Sync,
    T: Clone + Serialize + DeserializeOwned + Schema + Send,
{
    type Definition = def::Setting<T>;
}

impl<T, R, const CAP: usize, M> Defined for Commands<T, R, CAP, M>
where
    M: RawMutex + Sync,
    T: DeserializeOwned + Schema + Send,
    R: Serialize + Schema + Send,
{
    type Definition = def::Command<T, R>;
}

#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct Description {
    pub kind: InputKind,
    pub schema: &'static NamedType,
    pub answer: &'static NamedType,
}

/// Reads a value that has to fill `data` completely.
fn read<T: DeserializeOwned>(data: &[u8]) -> Option<T> {
    let (value, rest) = postcard::take_from_bytes(data).ok()?;
    rest.is_empty().then_some(value)
}

/// A value that a computer can change, such as a gain or a target temperature.
///
/// It starts with a default, and after a restart of the device it has that again. Only the
/// newest value counts. The [`Link`](super::Link) reports it to every computer when it
/// changes, and about once per second for those who connect late.
///
/// Read it with [`get`](Self::get) wherever you need it, or let it be the [`Source`] of one rider.
/// That gets every value that a computer sends, but not the default. So a guarded output stays
/// off until someone has asked for something.
///
/// ```no_run
/// # use surf::{Pass, Rider, Sample, launch, link::{Link, Setting}, wave::Latest};
/// # static LINK: Link<8_192> = Link::new(7);
/// # static CONTROLLER_GAIN: Latest<Sample<f32>, 1> = Latest::new();
/// # fn start(spawner: embassy_executor::Spawner) {
/// static GAIN: Setting<f32> =
///     Setting::new(0.5).checked(|gain| (0.0..=2.0).contains(gain));
///
/// launch!(spawner, tune = Rider::new(LINK.rx("gain", &GAIN), Pass, CONTROLLER_GAIN.tx()));
/// # }
/// ```
///
/// A rider also gets values that are the same as before. So a computer can send one regularly to
/// show that it is still there. With
/// [`trip_if_idle`](crate::halt::Guarded::trip_if_idle), the rider then stops when the computer
/// falls silent.
pub struct Setting<T, M: RawMutex = CriticalSectionRawMutex> {
    state: Mutex<M, RefCell<SettingState<T>>>,
    check: fn(&T) -> bool,
}

opaque!([T, M: RawMutex] Setting<T, M> as "Setting");

struct SettingState<T> {
    current: Sample<T>,
    /// The rider has not taken the current value yet.
    fresh: bool,
    /// The computers have not been told yet.
    news: bool,
    memory: Memory,
    rider: WakerRegistration,
}

impl<T, M: RawMutex> Setting<T, M> {
    /// Has the value `default` until a computer sends another one.
    ///
    /// If nothing is a good default, use an `Option` and start with `None`.
    pub const fn new(default: T) -> Self {
        const fn any<T>(_: &T) -> bool {
            true
        }
        Self {
            state: Mutex::new(RefCell::new(SettingState {
                current: Sample::new(Instant::MIN, default),
                fresh: false,
                news: false,
                memory: Memory::new(),
                rider: WakerRegistration::new(),
            })),
            check: any,
        }
    }

    /// Accepts only values that pass `check`. The sender is told if one does not.
    ///
    /// Floats can be NaN, which is not in any range, so a check for a range catches it.
    #[must_use]
    pub const fn checked(mut self, check: fn(&T) -> bool) -> Self {
        self.check = check;
        self
    }

    fn with<R>(&self, f: impl FnOnce(&mut SettingState<T>) -> R) -> R {
        self.state.lock(|state| f(&mut state.borrow_mut()))
    }

    /// The value that counts, and when it arrived. The default has the time 0.
    pub fn get(&self) -> Sample<T>
    where
        T: Clone,
    {
        self.with(|state| state.current.clone())
    }
}

impl<T: Clone, M: RawMutex> Source for &Setting<T, M> {
    type Item = Sample<T>;

    async fn next(&mut self) -> Sample<T> {
        poll_fn(|cx| {
            self.with(|state| {
                state.rider.register(cx.waker());
                if core::mem::take(&mut state.fresh) {
                    Poll::Ready(state.current.clone())
                } else {
                    Poll::Pending
                }
            })
        })
        .await
    }
}

impl<T, M> Inbox for Setting<T, M>
where
    M: RawMutex + Sync,
    T: Clone + Serialize + DeserializeOwned + Schema + Send,
{
    fn describe(&self) -> Description {
        Description {
            kind: InputKind::Setting,
            schema: T::SCHEMA,
            answer: <()>::SCHEMA,
        }
    }

    fn take(&self, envelope: &Envelope, data: &[u8], now: Instant) -> Option<Outcome> {
        let value = read::<T>(data);
        let allowed = value.as_ref().is_some_and(self.check);
        self.with(|state| {
            // A copy of something that has already counted, or older than that.
            match state.memory.knows(envelope) {
                Some(true) => return Some(Outcome::Done),
                None => return Some(Outcome::Forgotten),
                Some(false) => {}
            }
            if let Some(why) = envelope.refused(now) {
                return Some(why);
            }
            let Some(value) = value else {
                return Some(Outcome::Invalid);
            };
            if !allowed {
                return Some(Outcome::NotAllowed);
            }
            state.memory.accept(envelope, now);
            state.current = Sample::new(now, value);
            (state.fresh, state.news) = (true, true);
            state.rider.wake();
            // The link wakes up for the outcome, and sends the news as well.
            Some(Outcome::Done)
        })
    }

    fn answer(&self, input: u8, to: &mut [u8]) -> Option<usize> {
        // Even if it does not fit, or the link would try again forever.
        self.with(|state| state.news = false);
        self.report(input, to)
    }

    fn due(&self, _: Option<&Waker>) -> bool {
        self.with(|state| state.news)
    }

    fn report(&self, input: u8, to: &mut [u8]) -> Option<usize> {
        with_head(&Control::Setting { input }, &self.get(), to)
    }

    fn verify(&self, room: &mut [u8]) {
        let default = self.get().value;
        assert!(
            (self.check)(&default),
            "the default of a setting does not pass its own check"
        );
        assert!(
            self.report(0, room).is_some(),
            "the default of a setting does not fit into a frame"
        );
    }
}

/// Things that a computer can ask for, such as opening a valve. Each one is carried out at most
/// once, and answered.
///
/// `T` is the command, `R` the answer, and `CAP` how many commands can wait.
///
/// It is a [`Source`] of [`Order`]s for one rider:
///
/// ```no_run
/// # use surf::{Pass, Rider, Sample, Sink, launch, link::{Commands, Link, Order}, postcard_schema::Schema};
/// # static LINK: Link<8_192> = Link::new(7);
/// # #[derive(serde::Deserialize, Schema)]
/// # enum Valve { Open, Closed }
/// # #[derive(serde::Serialize, Schema)]
/// # struct Jammed;
/// # type Turn = Sample<Order<Valve, Result<(), Jammed>>>;
/// # struct Pins;
/// # impl Sink<Turn> for Pins { async fn put(&mut self, _: Turn) {} }
/// # fn start(spawner: embassy_executor::Spawner, pins: Pins) {
/// static VALVE: Commands<Valve, Result<(), Jammed>> = Commands::new();
///
/// launch!(spawner, valve[pins: Pins] = Rider::new(LINK.rx("valve", &VALVE), Pass, pins));
/// # }
/// ```
///
/// If a function is all you need, there is [`serve`](Self::serve).
///
/// # At most once
///
/// A computer that gets no answer sends the command again. The device recognizes copies and
/// repeats only the answer. It remembers a command for as long as a copy could be valid, and
/// refuses it after that. If the device restarts, everything from before is refused.
///
/// "At most", because a command can get lost, or the device can lose power halfway. The computer
/// is then told that the result is unknown.
pub struct Commands<T, R = (), const CAP: usize = 4, M: RawMutex = CriticalSectionRawMutex> {
    state: Mutex<M, RefCell<CommandsState<T, R, CAP>>>,
}

opaque!([T, R, const CAP: usize, M: RawMutex] Commands<T, R, CAP, M> as "Commands");

struct CommandsState<T, R, const CAP: usize> {
    slots: [Option<Slot<T, R>>; CAP],
    /// Counts what was accepted, to keep the order.
    count: u32,
    memory: Memory,
    rider: WakerRegistration,
    link: WakerRegistration,
}

/// A command, from its arrival until nobody can ask for the answer any more.
struct Slot<T, R> {
    client: u32,
    number: u32,
    deadline: Instant,
    order: u32,
    stage: Stage<T, R>,
    /// The answer is due.
    due: bool,
}

enum Stage<T, R> {
    Waiting(Sample<T>),
    Running,
    Done(R),
    Dropped,
    TooLate,
}

impl<T, R> Slot<T, R> {
    const fn finished(&self) -> bool {
        matches!(self.stage, Stage::Done(_) | Stage::Dropped | Stage::TooLate)
    }

    /// Gives up on it if nobody took it in time.
    fn check(&mut self, now: Instant) {
        if matches!(self.stage, Stage::Waiting(_)) && self.deadline < now {
            self.stage = Stage::TooLate;
            self.due = true;
        }
    }
}

impl<T, R, const CAP: usize> CommandsState<T, R, CAP> {
    fn slots(&mut self) -> impl Iterator<Item = &mut Slot<T, R>> {
        self.slots.iter_mut().flatten()
    }

    fn find(&mut self, client: u32, number: u32) -> Option<&mut Slot<T, R>> {
        self.slots()
            .find(|slot| slot.client == client && slot.number == number)
    }
}

impl<T, R, const CAP: usize, M: RawMutex> Commands<T, R, CAP, M> {
    /// No commands yet.
    #[must_use]
    pub const fn new() -> Self {
        const { assert!(CAP > 0, "there has to be room for a command") };
        Self {
            state: Mutex::new(RefCell::new(CommandsState {
                slots: [const { None }; CAP],
                count: 0,
                memory: Memory::new(),
                rider: WakerRegistration::new(),
                link: WakerRegistration::new(),
            })),
        }
    }

    fn with<O>(&self, f: impl FnOnce(&mut CommandsState<T, R, CAP>) -> O) -> O {
        self.state.lock(|state| f(&mut state.borrow_mut()))
    }

    /// Calls `f` for every command and sends back what it returns. Never ends.
    ///
    /// ```no_run
    /// # use surf::link::Commands;
    /// # struct Valve;
    /// # impl Valve { fn level(&self) -> bool { true } }
    /// # struct Pin;
    /// # impl Pin { fn set_level(&mut self, _: bool) {} }
    /// # static VALVE: Commands<Valve, Result<(), ()>> = Commands::new();
    /// # async fn turn(mut pin: Pin) -> ! {
    /// VALVE.serve(async |valve| {
    ///     pin.set_level(valve.level());
    ///     Ok(())
    /// }).await
    /// # }
    /// ```
    ///
    /// For anything that has to be off after a fault, use a [guarded](crate::Rider::guarded_by)
    /// rider instead. This one does not know about faults.
    pub async fn serve(&'static self, mut f: impl AsyncFnMut(T) -> R) -> !
    where
        M: Sync,
        T: Send,
        R: Send,
    {
        let mut orders = self;
        loop {
            let Order { value, ticket } = orders.next().await.value;
            ticket.answer(f(value).await);
        }
    }
}

impl<T, R, const CAP: usize, M: RawMutex> Default for Commands<T, R, CAP, M> {
    fn default() -> Self {
        Self::new()
    }
}

/// Where a [`Ticket`] is handed in.
trait Desk<R>: Sync {
    fn finish(&self, client: u32, number: u32, answer: Option<R>);
}

impl<T: Send, R: Send, const CAP: usize, M: RawMutex + Sync> Desk<R> for Commands<T, R, CAP, M> {
    fn finish(&self, client: u32, number: u32, answer: Option<R>) {
        self.with(|state| {
            if let Some(slot) = state.find(client, number) {
                slot.stage = answer.map_or(Stage::Dropped, Stage::Done);
                slot.due = true;
            }
            state.link.wake();
        });
    }
}

/// The duty to answer a command. If it is dropped, the computer learns that there was no
/// answer.
pub struct Ticket<R: 'static> {
    /// `None` after it was handed in.
    desk: Option<&'static dyn Desk<R>>,
    client: u32,
    number: u32,
}

opaque!([R] Ticket<R> as "Ticket", client, number);

impl<R> Ticket<R> {
    /// Tells the computer that the command was carried out, and with which result.
    pub fn answer(mut self, answer: R) {
        if let Some(desk) = self.desk.take() {
            desk.finish(self.client, self.number, Some(answer));
        }
    }
}

impl<R> Drop for Ticket<R> {
    fn drop(&mut self) {
        if let Some(desk) = self.desk.take() {
            desk.finish(self.client, self.number, None);
        }
    }
}

/// A command that has to be answered.
///
/// Carry it out and then [`answer`](Self::answer). If a [guarded](crate::Rider::guarded_by)
/// rider is stopped in the middle, the order is dropped, and the computer learns that too.
pub struct Order<T, R: 'static = ()> {
    /// What to do.
    pub value: T,
    /// The duty to answer.
    pub ticket: Ticket<R>,
}

impl<T, R> Order<T, R> {
    /// An order that nobody waits for, to test your logic.
    pub const fn detached(value: T) -> Self {
        let ticket = Ticket {
            desk: None,
            client: 0,
            number: 0,
        };
        Self { value, ticket }
    }

    /// Tells the computer that it was carried out, and with which result.
    pub fn answer(self, answer: R) {
        self.ticket.answer(answer);
    }

    /// Translates the command and keeps the duty to answer.
    pub fn map<U>(self, f: impl FnOnce(T) -> U) -> Order<U, R> {
        Order {
            value: f(self.value),
            ticket: self.ticket,
        }
    }
}

impl<T: core::fmt::Debug, R> core::fmt::Debug for Order<T, R> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_tuple("Order").field(&self.value).finish()
    }
}

/// The timestamp is the time of arrival.
impl<T: Send, R: Send, const CAP: usize, M: RawMutex + Sync> Source
    for &'static Commands<T, R, CAP, M>
{
    type Item = Sample<Order<T, R>>;

    async fn next(&mut self) -> Self::Item {
        poll_fn(|cx| {
            self.with(|state| {
                state.rider.register(cx.waker());
                let now = Instant::now();
                state.slots().for_each(|slot| slot.check(now));
                if state.slots().any(|slot| slot.due) {
                    state.link.wake();
                }
                let waiting = |slot: &&mut Slot<T, R>| matches!(slot.stage, Stage::Waiting(_));
                let count = state.count;
                // The oldest one, even if the count has started again from zero.
                let next = state
                    .slots()
                    .filter(waiting)
                    .max_by_key(|slot| count.wrapping_sub(slot.order));
                let Some(slot) = next else {
                    return Poll::Pending;
                };
                let ticket = Ticket {
                    desk: Some(*self as &dyn Desk<R>),
                    client: slot.client,
                    number: slot.number,
                };
                match core::mem::replace(&mut slot.stage, Stage::Running) {
                    Stage::Waiting(sample) => {
                        Poll::Ready(sample.map(|value| Order { value, ticket }))
                    }
                    _ => Poll::Pending,
                }
            })
        })
        .await
    }
}

impl<T, R, const CAP: usize, M> Inbox for Commands<T, R, CAP, M>
where
    M: RawMutex + Sync,
    T: DeserializeOwned + Schema + Send,
    R: Serialize + Schema + Send,
{
    fn describe(&self) -> Description {
        Description {
            kind: InputKind::Command,
            schema: T::SCHEMA,
            answer: R::SCHEMA,
        }
    }

    fn take(&self, envelope: &Envelope, data: &[u8], now: Instant) -> Option<Outcome> {
        let value = read::<T>(data);
        self.with(|state| {
            state.slots().for_each(|slot| slot.check(now));
            if let Some(slot) = state.find(envelope.client, envelope.number) {
                if slot.finished() {
                    // The first answer got lost.
                    slot.due = true;
                    state.link.wake();
                    return None;
                }
                return Some(Outcome::Working);
            }
            if state.memory.knows(envelope) != Some(false) {
                return Some(Outcome::Forgotten);
            }
            if let Some(why) = envelope.refused(now) {
                return Some(why);
            }
            let Some(value) = value else {
                return Some(Outcome::Invalid);
            };
            // A computer sends a command only after it is done with the one before, so older
            // answers are not needed any more. Others are kept for as long as someone may ask.
            let free = |slot: &Option<Slot<T, R>>| match slot {
                None => true,
                Some(slot) => {
                    slot.finished() && (slot.client == envelope.client || slot.deadline < now)
                }
            };
            let Some(i) = state.slots.iter().position(free) else {
                return Some(Outcome::Busy);
            };
            for slot in &mut state.slots {
                if slot
                    .as_ref()
                    .is_some_and(|slot| slot.client == envelope.client && slot.finished())
                {
                    *slot = None;
                }
            }
            state.memory.accept(envelope, now);
            state.count = state.count.wrapping_add(1);
            state.slots[i] = Some(Slot {
                client: envelope.client,
                number: envelope.number,
                deadline: envelope.deadline(),
                order: state.count,
                stage: Stage::Waiting(Sample::new(now, value)),
                due: false,
            });
            state.rider.wake();
            Some(Outcome::Working)
        })
    }

    fn answer(&self, input: u8, to: &mut [u8]) -> Option<usize> {
        self.with(|state| {
            let slot = state.slots().find(|slot| slot.due)?;
            slot.due = false;
            let message = |outcome| Control::Answer {
                client: slot.client,
                input,
                number: slot.number,
                outcome,
            };
            let written = match &slot.stage {
                Stage::Done(answer) => postcard::to_slice(&(message(Outcome::Done), answer), to),
                Stage::TooLate => postcard::to_slice(&message(Outcome::TooLate), to),
                _ => postcard::to_slice(&message(Outcome::Dropped), to),
            };
            if let Ok(written) = written {
                return Some(written.len());
            }
            // The answer is too long for a frame. Better this than silence.
            let written = postcard::to_slice(&message(Outcome::Dropped), to);
            written.ok().map(|written| written.len())
        })
    }

    fn due(&self, waker: Option<&Waker>) -> bool {
        self.with(|state| {
            if let Some(waker) = waker {
                state.link.register(waker);
            }
            state.slots().any(|slot| slot.due)
        })
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use std::boxed::Box;

    use super::*;
    use crate::replay::run_until_stalled;

    /// Client, number, and the time limit in seconds from now.
    fn envelope(client: u32, number: u32, limit: u64) -> Envelope {
        Envelope {
            client,
            since: Instant::now().as_ticks(),
            number,
            deadline: (Instant::now() + Duration::from_secs(limit)).as_ticks(),
        }
    }

    fn inbox<const CAP: usize>() -> &'static Commands<u8, u8, CAP> {
        Box::leak(Box::new(Commands::new()))
    }

    fn next<const CAP: usize>(inbox: &'static Commands<u8, u8, CAP>) -> Option<Order<u8, u8>> {
        let mut source = inbox;
        match run_until_stalled(core::pin::pin!(source.next())) {
            Poll::Ready(order) => Some(order.value),
            Poll::Pending => None,
        }
    }

    // Other tests in this file cannot move the clock, because they get it as an argument.

    #[test]
    fn a_time_limit_can_be_too_long() {
        let now = Instant::now();
        let commands = inbox::<1>();
        let far = envelope(1, 1, 12);
        assert_eq!(commands.take(&far, &[1], now), Some(Outcome::Invalid));
        let ok = envelope(1, 1, 10);
        assert_eq!(commands.take(&ok, &[1], now), Some(Outcome::Working));
    }

    #[test]
    fn commands_of_several_computers_keep_their_order() {
        let now = Instant::now();
        let commands = inbox::<3>();
        for client in [7_u8, 5, 6] {
            let taken = commands.take(&envelope(client.into(), 1, 5), &[client], now);
            assert_eq!(taken, Some(Outcome::Working));
        }
        let order = [(); 3].map(|()| next(commands).unwrap().value);
        assert_eq!(order, [7, 5, 6]);
    }

    #[test]
    fn an_answer_is_kept_while_someone_may_ask() {
        let now = Instant::now();
        let commands = inbox::<1>();
        let first = envelope(1, 1, 5);
        commands.take(&first, &[1], now);
        next(commands).unwrap().answer(9);
        let mut to = [0; 32];
        assert!(commands.due(None));
        let size = commands.answer(0, &mut to).unwrap();
        assert_eq!(to[size - 1], 9);
        assert!(!commands.due(None) && commands.answer(0, &mut to).is_none());
        // Someone else has to wait.
        assert_eq!(
            commands.take(&envelope(2, 1, 5), &[2], now),
            Some(Outcome::Busy)
        );
        // The answer got lost, so it is sent once more, but nothing is carried out.
        assert_eq!(commands.take(&first, &[1], now), None);
        assert!(commands.due(None) && next(commands).is_none());
        assert_eq!(commands.answer(0, &mut to), Some(size));
        // Afterwards the place is free.
        let later = now + Duration::from_secs(6);
        assert_eq!(
            commands.take(&envelope(2, 1, 9), &[2], later),
            Some(Outcome::Working)
        );
        // It is not known any more how the first one went, but that it was there.
        assert_eq!(commands.take(&first, &[1], later), Some(Outcome::Forgotten));
    }

    #[test]
    fn a_rider_never_gets_a_command_that_is_too_late() {
        let commands = inbox::<2>();
        // The arrival was a while ago.
        let now = Instant::now();
        let late = Envelope {
            deadline: now.as_ticks(),
            ..envelope(1, 1, 0)
        };
        assert_eq!(commands.take(&late, &[1], now), Some(Outcome::Working));
        // Nothing in this program moves the mock clock back.
        embassy_time::MockDriver::get().advance(Duration::from_millis(1));
        assert!(next(commands).is_none());
        assert!(commands.due(None));
    }

    #[test]
    fn a_setting_knows_its_writers() {
        let now = Instant::now();
        let setting = Setting::<u8>::new(0);
        let done = Some(Outcome::Done);
        // Not a second look at the clock, because other tests move it.
        let since = Envelope {
            since: now.as_ticks(),
            ..envelope(1, 1, 5)
        };
        assert_eq!(setting.take(&since, &[1], now), done);
        assert_eq!(setting.take(&envelope(2, 1, 5), &[2], now), done);
        // A copy of the older one does not bring it back.
        assert_eq!(setting.take(&since, &[1], now), done);
        assert_eq!(setting.get().value, 2);
        // After too many others, nobody can tell whether it is a copy.
        for client in 3..=6 {
            // They have joined after everything that is forgotten.
            let new = Envelope {
                since: now.as_ticks() + 1_000,
                ..envelope(client, 1, 5)
            };
            assert_eq!(setting.take(&new, &[3], now), done);
        }
        assert_eq!(setting.take(&since, &[1], now), Some(Outcome::Forgotten));
        assert_eq!(setting.get().value, 3);
    }
}
