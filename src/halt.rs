//! Turn everything off when something goes wrong, and know that it is off.
//!
//! A [`Halt`] is a latch: anything can set it, once, and it stays set. A rider that is
//! [guarded](Rider::guarded_by) by it stops at once when that happens, drops whatever it was
//! doing and puts its output into a safe state.
//!
//! ```no_run
//! # use embassy_time::Duration;
//! # use surf::{
//! #     Pass, Rider, Sink, halt::{Halt, SafeState}, launch, wave::{Broadcast, Overflow},
//! # };
//! # static DEMAND: Broadcast<f32, 4, 1> = Broadcast::new(Overflow::DropOldest);
//! # struct Pin;
//! # impl Pin { fn set_low(&mut self) {} }
//! # struct Heater { pin: Pin }
//! # impl Sink<f32> for Heater { async fn put(&mut self, _: f32) {} }
//! # #[derive(Clone)]
//! # enum Fault { NoDemand, TooHot }
//! static HALT: Halt<Fault, 1> = Halt::new();
//!
//! impl SafeState for Heater {
//!     async fn make_safe(&mut self) {
//!         self.pin.set_low();
//!     }
//! }
//!
//! # fn start(spawner: embassy_executor::Spawner, heater: Heater) {
//! launch!(spawner, heat[heater: Heater] = Rider::new(DEMAND.rx(), Pass, heater)
//!     .guarded_by(&HALT)
//!     .trip_if_idle(Duration::from_millis(500), Fault::NoDemand));
//!
//! // From any rider, function or interrupt:
//! HALT.trip(Fault::TooHot);
//! # }
//! ```
//!
//! Riders that are not guarded keep running, so that logging survives a fault.
//!
//! # Four layers
//!
//! No single mechanism catches everything. Use as many as the danger calls for:
//!
//! 1. **[`Halt::trip`]** for faults that your code notices.
//! 2. **[`Guarded::trip_if_idle`]** for commands that stop coming, whatever the reason.
//! 3. **[`Halt::supervise`]** with the chip's hardware watchdog, for code that hangs.
//! 4. **Wiring** for all the rest: outputs that are off unless driven, and a way to cut the
//!    power that needs no software.
//!
//! A panic stops every rider at once, so nothing here helps. Switch the pins off directly
//! in your panic handler and reset the chip.
//!
//! This is not a certified safety system. Where people can get hurt, layer 4 is not
//! optional.
//!
//! # Starting again
//!
//! There is no way to clear a `Halt`. Reset the chip, which puts everything into a known
//! state.
//!
//! # How fast it is
//!
//! A rider reacts the next time it gets the processor. That can take as long as the
//! longest computation of any rider on the same executor. If that is too slow, run the
//! guarded riders on an interrupt executor with a higher priority. For computations that take
//! long, there is [`background`](crate::background).

use core::{
    cell::RefCell,
    future::{pending, poll_fn},
    pin::pin,
    task::{Context, Poll},
};

use embassy_futures::{
    join::join,
    select::{Either, select},
};
use embassy_sync::{
    blocking_mutex::{
        Mutex,
        raw::{CriticalSectionRawMutex, RawMutex},
    },
    waitqueue::WakerRegistration,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};

use crate::opaque::opaque;
use crate::{Ride, Rider, Sample, Sink, Source};

/// An output that knows how to be harmless.
///
/// This is not implemented for waves, on purpose. If a rider only passes commands on, guarding
/// it would leave the actuator behind the wave in its last state. Guard the rider that
/// holds the actuator.
pub trait SafeState {
    /// Puts the output into its safe state.
    ///
    /// The last [`put`](Sink::put) may have been cut off at any `.await`, so this has to
    /// work from any state. Reset a bus before using it, for example.
    ///
    /// Safe is not always off. A cooling fan is probably safest at full speed.
    async fn make_safe(&mut self);
}

/// Makes both safe at the same time, so that one that hangs does not hold up the other.
impl<A: SafeState, B: SafeState> SafeState for (A, B) {
    async fn make_safe(&mut self) {
        join(self.0.make_safe(), self.1.make_safe()).await;
    }
}

/// Some riders have not reported that their output is safe.
#[derive(thiserror::Error, Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[error("{riders} guarded riders are not known to be safe")]
pub struct NotSafe {
    /// How many.
    pub riders: usize,
}

/// What a [`Halt`] knows about one guarded rider.
struct Seat {
    waker: WakerRegistration,
    /// The last roll call it answered.
    answered: u32,
    safe: bool,
}

struct State<F, const RIDERS: usize> {
    cause: Option<Sample<F>>,
    /// Whether the cause has gone to a rider.
    told: bool,
    /// How many seats are taken.
    taken: usize,
    seats: [Seat; RIDERS],
    /// Counts the roll calls of [`Halt::supervise`].
    call: u32,
    supervisor: WakerRegistration,
    /// Whoever waits in [`Halt::tripped`].
    witness: WakerRegistration,
}

impl<F, const RIDERS: usize> State<F, RIDERS> {
    fn wake_riders(&mut self) {
        for seat in &mut self.seats {
            seat.waker.wake();
        }
    }

    fn unsafe_riders(&self) -> usize {
        self.seats.iter().filter(|seat| !seat.safe).count()
    }
}

/// A latch that stops every rider guarded by it. See the [module docs](self).
///
/// `F` is your type for the cause of a fault.
///
/// `RIDERS` is the exact number of riders it guards. If one of them never starts, the system
/// can never be confirmed as safe, which is the right answer.
///
/// The default `M` lets interrupts and other executors trip it.
pub struct Halt<F, const RIDERS: usize, M: RawMutex = CriticalSectionRawMutex> {
    state: Mutex<M, RefCell<State<F, RIDERS>>>,
}

opaque!([F, const RIDERS: usize, M: RawMutex] Halt<F, RIDERS, M> as "Halt");

impl<F: Clone, const RIDERS: usize, M: RawMutex> Halt<F, RIDERS, M> {
    /// A latch that is not set.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: Mutex::new(RefCell::new(State {
                cause: None,
                told: false,
                taken: 0,
                seats: [const {
                    Seat {
                        waker: WakerRegistration::new(),
                        answered: 0,
                        safe: false,
                    }
                }; RIDERS],
                call: 0,
                supervisor: WakerRegistration::new(),
                witness: WakerRegistration::new(),
            })),
        }
    }

    fn with<R>(&self, f: impl FnOnce(&mut State<F, RIDERS>) -> R) -> R {
        self.state.lock(|state| f(&mut state.borrow_mut()))
    }

    /// Stops every guarded rider. Never waits, and works from interrupts.
    ///
    /// Only the first cause is kept, since the ones that follow are often consequences.
    /// Returns whether this was the first.
    pub fn trip(&self, cause: F) -> bool {
        self.with(|state| {
            if state.cause.is_some() {
                return false;
            }
            state.cause = Some(Sample::new(Instant::now(), cause));
            state.wake_riders();
            state.supervisor.wake();
            state.witness.wake();
            true
        })
    }

    /// Why it was tripped, or `None` if it was not.
    pub fn cause(&self) -> Option<F> {
        self.with(|state| Some(state.cause.as_ref()?.value.clone()))
    }

    /// Waits until it is tripped and returns the cause.
    ///
    /// Only one task may wait here at a time. [`supervise`](Self::supervise) does not count, but a
    /// rider with this `Halt` as its source does.
    pub async fn tripped(&self) -> F {
        poll_fn(|cx| {
            self.with(|state| {
                state.witness.register(cx.waker());
                match &state.cause {
                    Some(cause) => Poll::Ready(cause.value.clone()),
                    None => Poll::Pending,
                }
            })
        })
        .await
    }

    /// Checks that every guarded rider has reported a safe output, and waits up to `limit` for
    /// that.
    ///
    /// Call it after a trip. If it fails, something is stuck, and the only thing left to do
    /// is to reset the chip. [`supervise`](Self::supervise) does this for you, so use one or
    /// the other.
    ///
    /// # Errors
    ///
    /// [`NotSafe`] if a rider has not reported a safe output after `limit`.
    pub async fn all_safe_within(&self, limit: Duration) -> Result<(), NotSafe> {
        let all_safe = poll_fn(|cx| {
            self.with(|state| {
                state.supervisor.register(cx.waker());
                match state.unsafe_riders() {
                    0 => Poll::Ready(()),
                    _ => Poll::Pending,
                }
            })
        });
        with_timeout(limit, all_safe).await.map_err(|_| NotSafe {
            riders: self.with(|state| state.unsafe_riders()),
        })
    }

    /// Feeds a hardware watchdog for as long as everything is under control.
    ///
    /// - While running, it calls `feed` once per `every`, but only if every guarded rider has
    ///   answered a roll call since the last time. A rider that hangs or gets no processor
    ///   time cannot answer. Then the latch is tripped with the cause `stuck`.
    /// - After a trip, all riders have to be safe within `limit`. Then it goes on feeding, so
    ///   that the system stays up and can report what happened.
    /// - If they are not, it stops feeding and returns. Reset the chip, or let the hardware
    ///   watchdog do it.
    ///
    /// Set the hardware watchdog to more than `every + limit`. Launch all guarded riders before
    /// this, because one that is missing counts as stuck.
    pub async fn supervise(
        &self,
        every: Duration,
        limit: Duration,
        stuck: F,
        mut feed: impl FnMut(),
    ) -> NotSafe {
        loop {
            feed();
            self.with(|state| {
                state.call = state.call.wrapping_add(1);
                state.wake_riders();
            });
            let tripped = poll_fn(|cx| {
                self.with(|state| {
                    state.supervisor.register(cx.waker());
                    match state.cause {
                        Some(_) => Poll::Ready(()),
                        None => Poll::Pending,
                    }
                })
            });
            if let Either::Second(()) = select(tripped, Timer::after(every)).await {
                let answered = |state: &mut State<F, RIDERS>| {
                    state.seats.iter().all(|seat| seat.answered == state.call)
                };
                if self.with(answered) {
                    continue;
                }
                self.trip(stuck.clone());
            }
            if let Err(not_safe) = self.all_safe_within(limit).await {
                return not_safe;
            }
            loop {
                feed();
                Timer::after(every).await;
            }
        }
    }

    /// Takes a seat for a rider.
    fn sit(&self) -> usize {
        let seat = self.with(|state| {
            let seat = state.taken;
            state.taken += 1;
            seat
        });
        assert!(
            seat < RIDERS,
            "more riders are guarded than this `Halt` has"
        );
        seat
    }

    /// Checks for a trip on behalf of a rider, and answers the roll call.
    fn poll_rider(&self, seat: usize, cx: &mut Context<'_>) -> Poll<()> {
        self.with(|state| {
            let call = state.call;
            let tripped = state.cause.is_some();
            let seat = &mut state.seats[seat];
            seat.answered = call;
            seat.waker.register(cx.waker());
            if tripped {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
    }

    fn report_safe(&self, seat: usize) {
        self.with(|state| {
            state.seats[seat].safe = true;
            state.supervisor.wake();
        });
    }
}

impl<F: Clone, const RIDERS: usize, M: RawMutex> Default for Halt<F, RIDERS, M> {
    fn default() -> Self {
        Self::new()
    }
}

/// Yields the cause and when it was tripped, once. For a rider that reports it:
///
/// ```no_run
/// # use surf::{Rider, halt::Halt, launch, link::State, ops::map};
/// # #[derive(Clone, serde::Serialize)]
/// # enum Fault { TooHot }
/// static HALT: Halt<Fault, 1> = Halt::new();
/// static FAULT: State<Option<Fault>> = State::new(None);
///
/// # fn start(spawner: embassy_executor::Spawner) {
/// launch!(spawner, report = Rider::new(&HALT, map(Some), &FAULT));
/// # }
/// ```
impl<F: Clone, const RIDERS: usize, M: RawMutex> Source for &Halt<F, RIDERS, M> {
    type Item = Sample<F>;

    async fn next(&mut self) -> Sample<F> {
        poll_fn(|cx| {
            self.with(|state| {
                state.witness.register(cx.waker());
                match &state.cause {
                    Some(cause) if !state.told => {
                        state.told = true;
                        Poll::Ready(cause.clone())
                    }
                    _ => Poll::Pending,
                }
            })
        })
        .await
    }
}

/// Every item trips the latch, so a rider's decision can end here.
impl<F: Clone, const RIDERS: usize, M: RawMutex> Sink<F> for &Halt<F, RIDERS, M> {
    async fn put(&mut self, cause: F) {
        self.trip(cause);
    }
}

impl<F: Clone, const RIDERS: usize, M: RawMutex> Sink<Sample<F>> for &Halt<F, RIDERS, M> {
    async fn put(&mut self, cause: Sample<F>) {
        self.trip(cause.value);
    }
}

/// A rider that stops when a [`Halt`] is tripped. Made by [`Rider::guarded_by`].
pub struct Guarded<'a, I, R, O, F, const RIDERS: usize, M: RawMutex = CriticalSectionRawMutex> {
    rider: Rider<I, R, O>,
    halt: &'a Halt<F, RIDERS, M>,
    seat: usize,
    limit: Option<(Duration, F)>,
}

opaque!([I, R, O, F, const RIDERS: usize, M: RawMutex] Guarded<'_, I, R, O, F, RIDERS, M> as "Guarded", seat);

/// Why a guarded rider has to stop.
enum Stop {
    Tripped,
    TooLate,
}

impl<I, R, O> Rider<I, R, O>
where
    I: Source,
    R: Ride<I::Item>,
    O: Sink<R::Out> + SafeState,
{
    /// Makes this rider stop and call [`SafeState::make_safe`] when `halt` is tripped.
    ///
    /// # Panics
    ///
    /// If `halt` already guards as many riders as it was made for.
    pub fn guarded_by<F: Clone, const RIDERS: usize, M: RawMutex>(
        self,
        halt: &Halt<F, RIDERS, M>,
    ) -> Guarded<'_, I, R, O, F, RIDERS, M> {
        Guarded {
            seat: halt.sit(),
            rider: self,
            halt,
            limit: None,
        }
    }
}

impl<I, R, O, F, const RIDERS: usize, M> Guarded<'_, I, R, O, F, RIDERS, M>
where
    I: Source,
    R: Ride<I::Item>,
    O: Sink<R::Out> + SafeState,
    M: RawMutex,
    F: Clone,
{
    /// Trips the latch with `cause` if this rider goes longer than `limit` without delivering
    /// anything to its output. Recommended for anything that heats, moves or charges.
    ///
    /// It catches an input that has gone silent, one that sends nothing useful, such as NaN, and an
    /// output that is stuck. Nothing is counted until the first delivery, because the output has
    /// not been switched on before that.
    ///
    /// The rider has to deliver regularly for this to work, also if nothing changes. A
    /// [`Threshold`](crate::ops::Threshold) that only reports changes can be silent for hours, so
    /// make it [`repeating`](crate::ops::Threshold::repeating). And let the commands come
    /// through a [`Latest`](crate::wave::Latest), so that an old one is never carried out
    /// after a newer one exists.
    #[must_use]
    pub fn trip_if_idle(mut self, limit: Duration, cause: F) -> Self {
        self.limit = Some((limit, cause));
        self
    }

    /// Rides until the latch is tripped, makes the output safe and then rests forever.
    ///
    /// It never returns and never drops the output, since dropping a pin can change its
    /// level. It does give up its input, so that a wave does not have to wait for it any more and
    /// the riders that listen to the same wave go on.
    pub async fn run(self) -> ! {
        let Self {
            rider:
                Rider {
                    mut input,
                    mut logic,
                    mut output,
                },
            halt,
            seat,
            limit,
        } = self;
        let watch = Watch {
            halt,
            seat,
            deadline: None,
        };
        let limit_only = limit.as_ref().map(|(limit, _)| *limit);
        let stop = watch
            .ride(&mut input, &mut logic, &mut output, limit_only)
            .await;
        if let Stop::TooLate = stop
            && let Some((_, cause)) = limit
        {
            halt.trip(cause);
        }
        // Being safe comes first, but it may take long or never succeed. So do not wait for it
        // before giving up the input.
        let make_safe = async {
            output.make_safe().await;
            halt.report_safe(seat);
        };
        join(make_safe, async {
            drop(input);
            drop(logic);
        })
        .await;
        pending().await
    }
}

/// What ends a guarded rider's work early.
struct Watch<'a, F, const RIDERS: usize, M: RawMutex> {
    halt: &'a Halt<F, RIDERS, M>,
    seat: usize,
    deadline: Option<Instant>,
}

impl<F: Clone, const RIDERS: usize, M: RawMutex> Watch<'_, F, RIDERS, M> {
    /// Does the work of a rider, until there is a reason to stop.
    async fn ride<I, R, O>(
        mut self,
        input: &mut I,
        logic: &mut R,
        output: &mut O,
        limit: Option<Duration>,
    ) -> Stop
    where
        I: Source,
        R: Ride<I::Item>,
        O: Sink<R::Out>,
    {
        loop {
            let item = match self.during(input.next()).await {
                Ok(item) => item,
                Err(stop) => return stop,
            };
            // The first delivery starts the clock.
            let first = limit.map(|limit| Instant::now() + limit);
            let Some(out) = logic.ride(item) else {
                // The output has heard nothing, so for it this is silence.
                continue;
            };
            self.deadline = self.deadline.or(first);
            if let Err(stop) = self.during(output.put(out)).await {
                return stop;
            }
            self.deadline = limit.map(|limit| Instant::now() + limit);
        }
    }

    /// Runs `work`, unless there is a reason to stop. The reasons are checked first, so work
    /// that is ready at the same moment does not get through.
    async fn during<T>(&self, work: impl Future<Output = T>) -> Result<T, Stop> {
        let mut work = pin!(work);
        let mut alarm = pin!(async {
            match self.deadline {
                Some(at) => Timer::at(at).await,
                None => pending().await,
            }
        });
        poll_fn(|cx| {
            if self.halt.poll_rider(self.seat, cx).is_ready() {
                return Poll::Ready(Err(Stop::Tripped));
            }
            // A new timer is never ready on its first poll, even if its time has passed. So
            // look at the clock, and use the timer only to be woken up.
            let expired = alarm.as_mut().poll(cx).is_ready();
            if expired || self.deadline.is_some_and(|at| Instant::now() >= at) {
                return Poll::Ready(Err(Stop::TooLate));
            }
            work.as_mut().poll(cx).map(Ok)
        })
        .await
    }
}
