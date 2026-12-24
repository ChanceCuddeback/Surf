//! Slow computations next to a loop that must never be late.
//!
//! A solver that plans ahead takes a while, and nobody knows how long in advance. So a loop with a hard
//! deadline must not wait for it. This module keeps them apart:
//!
//! ```text
//!   high priority:  sensor ──▶ Follow ──▶ motor
//!                      │          ▲
//!                    state      policy        (two `Latest` waves)
//!                      ▼          │
//!   low priority:    Background, such as an `Mpc`
//! ```
//!
//! - [`Background`] works on the newest state, in small portions, and hands over a [`Policy`]: not one
//!   command, but a rule for the coming moments.
//! - [`Follow`] asks the newest policy for each reading, which takes next to no time. If the policy has
//!   expired, it uses the fallback that you had to choose.
//! - [`Meter`](crate::time::Meter) records how long it takes at most from a reading to its command.
//!
//! ```
//! use core::task::Poll;
//!
//! use embassy_time::Duration;
//! use surf::{
//!     Counter, Merge, Pass, Rider, Sample, Sink, launch,
//!     background::{Background, Follow},
//!     skeg::{Anytime, Constant, Controller, Elapsed, Policy},
//!     time::Meter,
//!     wave::Latest,
//! };
//!
//! /// Heats with so much power, for 2 s at most.
//! #[derive(Clone)]
//! struct Heat(f32);
//!
//! impl Policy for Heat {
//!     type Scalar = f32;
//!     type State = f32;
//!     type Command = f32;
//!     fn command(&self, celsius: &f32, age: f32) -> Option<f32> {
//!         (age < 2.0).then(|| if *celsius < 90.0 { self.0 } else { 0.0 })
//!     }
//! }
//!
//! /// Finds the best power, in many small steps.
//! struct Planner {
//! #   power: Option<f32>,
//!     // …
//! }
//! # impl Controller for Planner {
//! #     type Scalar = f32;
//! #     type Input = f32;
//! #     type Output = Heat;
//! #     type State = ();
//! #     fn step(&mut self, input: &f32, time: Elapsed<f32>) -> Option<Heat> {
//! #         self.begin(input, time).then(|| self.finish())?
//! #     }
//! #     fn state(&self) {}
//! #     fn restore(&mut self, (): ()) {}
//! # }
//! impl Anytime for Planner {
//!     // …
//! #   fn begin(&mut self, celsius: &f32, _: Elapsed<f32>) -> bool {
//! #       self.power = Some(60.0 - celsius);
//! #       true
//! #   }
//! #   fn advance(&mut self) -> Poll<Option<Heat>> {
//! #       Poll::Ready(self.power.take().map(Heat))
//! #   }
//! #   fn wrap_up(&mut self) {}
//! }
//! # struct Heater;
//! # impl Sink<Sample<f32>> for Heater {
//! #     async fn put(&mut self, _: Sample<f32>) {}
//! # }
//!
//! static CELSIUS: Latest<Sample<f32>, 2> = Latest::new();
//! static POLICY: Latest<Sample<Heat>, 1> = Latest::new();
//! /// How often nobody knew what to do.
//! static FALLBACKS: Counter = Counter::new();
//! /// Each command should be there after 1 ms.
//! static METER: Meter = Meter::new(Duration::from_millis(1));
//!
//! # fn start(spawner: embassy_executor::Spawner, high: embassy_executor::SendSpawner) {
//! // On an executor with a high priority. Off is safe for a heater, so that is the fallback.
//! launch!(high, follow = Rider::new(
//!     Merge::new(CELSIUS.rx(), POLICY.rx()),
//!     Follow::new(Constant::new(0.0)).count_fallbacks(&FALLBACKS),
//!     METER.on(Heater),
//! ));
//!
//! // And on the usual one, whenever there is nothing else to do.
//! launch!(spawner, plan = Background::new(
//!     CELSIUS.rx(),
//!     Planner { power: None },
//!     |_, heat| Some(heat),
//!     POLICY.tx(),
//! ).stop_after(Duration::from_millis(500)));
//! # }
//! ```
//!
//! # Where to run what
//!
//! | The fast loop runs | What can delay it | What it takes |
//! |---|---|---|
//! | inside of an interrupt | critical sections | Call [`ride`](Ride::ride) yourself. Logic never waits, so it can run anywhere. |
//! | on an interrupt executor | the same, and other riders there | `launch!` with its `SendSpawner`. On some chips, Embassy wants one line of `unsafe` in your firmware for that. |
//! | on the same executor as the solver | one portion of the solver | Nothing. Measure how long a portion takes. |
//!
//! The solver can also run on another core. The waves work the same.
//!
//! Waves copy their items in a critical section, during which no interrupt comes. A plan of 1 KB takes a
//! few microseconds.
//!
//! # What it promises, and what not
//!
//! The fast loop has a command for every reading, in time, whatever the solver does: also if it never
//! finishes, or answers with nonsense. That rests on three things that only you can check: the fallback has to
//! be safe, the loop has to fit into its period, and nothing else may block interrupts for long. A
//! [`Meter`](crate::time::Meter) shows the longest delay that has happened so far. That is a measurement and no
//! proof.

use core::task::Poll;

use embassy_futures::yield_now;
use embassy_time::{Duration, Instant};
use num_traits::float::FloatCore;
use skeg::{Anytime, Policy};

use crate::{
    Counter, Either, Ride, Sample, Sink, Source,
    counter::Dropped,
    sample::{Late, elapsed, seconds},
};

/// A rider for slow computations. See the [module docs](self).
///
/// Between two portions, it lets other riders have a turn. It never works on two inputs at once. Those that
/// come meanwhile are up to the input, so take a [`Latest`](crate::wave::Latest), which has the newest one
/// ready.
///
/// Launch it like any other rider, or [`run`](Self::run) it.
///
/// How far it gets depends on the time, so a replay on a computer can give other answers. If you need the
/// same ones, limit the work of the worker instead, such as with `Mpc::with_passes`.
#[derive(Clone, Copy, Debug)]
pub struct Background<I, W, R, O> {
    input: I,
    worker: W,
    rule: R,
    output: O,
    limit: Option<Duration>,
    /// When the last input with an answer was measured.
    at: Option<Instant>,
    late: Late,
    out_of_time: Dropped,
    dropped: Dropped,
}

impl<I, W, R, O, T> Background<I, W, R, O>
where
    I: Source<Item = Sample<W::Input>>,
    W: Anytime,
    W::Scalar: FloatCore,
    R: FnMut(&W, W::Output) -> Option<T>,
    O: Sink<Sample<T>>,
{
    /// `rule` makes what others get to see from the worker and its answer. For an `Mpc` that is
    /// `|mpc, _| Some(mpc.plan())`. `None` keeps an answer back.
    ///
    /// It goes out with the timestamp of its input, so everyone can see how old it is.
    pub const fn new(input: I, worker: W, rule: R, output: O) -> Self {
        Self {
            input,
            worker,
            rule,
            output,
            limit: None,
            at: None,
            late: Late::NONE,
            out_of_time: Dropped::NOWHERE,
            dropped: Dropped::NOWHERE,
        }
    }

    /// Stops to look for something better so long after the input was measured. Then it takes a few more
    /// portions until the answer is ready.
    ///
    /// Without this, it is only limited by what the worker allows itself.
    #[must_use]
    pub const fn stop_after(mut self, limit: Duration) -> Self {
        self.limit = Some(limit);
        self
    }

    /// Counts how often it had to stop early.
    #[must_use]
    pub const fn count_out_of_time(mut self, counter: &'static Counter) -> Self {
        self.out_of_time = Dropped(Some(counter));
        self
    }

    /// Counts inputs without an answer, because they are late or make no sense.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.dropped = Dropped(Some(counter));
        self
    }

    /// Works on one input, and delivers the answer if there is one.
    pub async fn step(&mut self) {
        let input = self.input.next().await;
        let output = self.work_on(&input).await;
        // The last portion is over, and what follows takes a moment as well.
        yield_now().await;
        let Some(output) = output else {
            self.dropped.count();
            return;
        };
        self.at = Some(input.at);
        if let Some(value) = (self.rule)(&self.worker, output) {
            self.output.put(input.map(|_| value)).await;
        }
    }

    async fn work_on(&mut self, input: &Sample<W::Input>) -> Option<W::Output> {
        let last = self.at.unwrap_or(input.at);
        if self.late.drops(input.at, last) {
            return None;
        }
        // Only earlier if the clock went back. Then it goes on as if no time had passed.
        let since = input.at.saturating_duration_since(last);
        let time = elapsed(since, input.timing)?;
        if !self.worker.begin(&input.value, time) {
            return None;
        }
        let mut deadline = self.limit.map(|limit| input.at + limit);
        loop {
            if deadline.is_some_and(|at| Instant::now() >= at) {
                deadline = None;
                self.worker.wrap_up();
                self.out_of_time.count();
            }
            // Also before the first portion, because it may have taken a while to begin.
            yield_now().await;
            if let Poll::Ready(output) = self.worker.advance() {
                return output;
            }
        }
    }

    /// Works forever.
    pub async fn run(mut self) -> ! {
        loop {
            self.step().await;
        }
    }
}

/// Logic that always knows what to do: what the newest [`Policy`] says, or else the fallback. See the
/// [module docs](self).
///
/// It takes the readings and the policies from a [`Merge`](crate::Merge), and gives a command for each
/// reading, with the timestamp of that reading.
///
/// The fallback takes over if there is no policy yet, if it has expired, or if it has no answer. It is a
/// policy as well, and its age counts from the moment that it took over. So it can do something for a while,
/// such as to brake, and then have no answer either. Then there is no command, which
/// [`trip_if_idle`](crate::halt::Guarded::trip_if_idle) notices.
#[derive(Clone, Copy, Debug)]
pub struct Follow<P, F> {
    policy: Option<Sample<P>>,
    fallback: F,
    /// When the fallback took over.
    since: Option<Instant>,
    late: Late,
    fallbacks: Dropped,
}

impl<P, F> Follow<P, F> {
    /// There is no way around a fallback, because every solver fails at some point. For something that falls
    /// over by itself, no force is not a safe one. Take a
    /// [state feedback](skeg::feedback::StateFeedback) or a brake.
    pub const fn new(fallback: F) -> Self {
        Self {
            policy: None,
            fallback,
            since: None,
            late: Late::NONE,
            fallbacks: Dropped::NOWHERE,
        }
    }

    /// Counts the readings for which it needed the fallback. That it needs it at the start is normal.
    #[must_use]
    pub const fn count_fallbacks(mut self, counter: &'static Counter) -> Self {
        self.fallbacks = Dropped(Some(counter));
        self
    }
}

impl<P, F> Follow<P, F>
where
    P: Policy,
    P::Scalar: FloatCore,
    F: Policy<Scalar = P::Scalar, State = P::State, Command = P::Command>,
{
    /// Uses this policy from now on, unless it is older than the one that it has.
    pub fn use_policy(&mut self, policy: Sample<P>) {
        let last = self.policy.as_ref().map_or(policy.at, |old| old.at);
        if !self.late.drops(policy.at, last) {
            self.policy = Some(policy);
        }
    }

    /// What to do now.
    pub fn command(&mut self, state: &Sample<P::State>) -> Option<Sample<P::Command>> {
        // One from the future has a wrong timestamp, so nobody knows when it expires.
        let age = |at| seconds(state.at.checked_duration_since(at)?);
        let planned = self.policy.as_ref().and_then(|policy| {
            let age = age(policy.at)?;
            policy.value.command(&state.value, age)
        });
        let command = if planned.is_some() {
            self.since = None;
            planned
        } else {
            self.fallbacks.count();
            let since = *self.since.get_or_insert(state.at);
            self.fallback
                .command(&state.value, age(since).unwrap_or_else(num_traits::zero))
        };
        Some(Sample {
            at: state.at,
            timing: state.timing,
            value: command?,
        })
    }
}

impl<P, F> Ride<Either<Sample<P::State>, Sample<P>>> for Follow<P, F>
where
    P: Policy,
    P::Scalar: FloatCore,
    F: Policy<Scalar = P::Scalar, State = P::State, Command = P::Command>,
{
    type Out = Sample<P::Command>;

    fn ride(&mut self, input: Either<Sample<P::State>, Sample<P>>) -> Option<Self::Out> {
        match input {
            Either::First(state) => self.command(&state),
            Either::Second(policy) => {
                self.use_policy(policy);
                None
            }
        }
    }
}
