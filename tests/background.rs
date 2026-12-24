//! Slow computations next to a fast loop: deadlines, fallbacks and what is counted.
#![cfg(feature = "std")]

use core::{
    cell::{Cell, RefCell},
    pin::pin,
    task::Poll,
};
use std::sync::{Mutex, MutexGuard, PoisonError};

use embassy_executor::SendSpawner;
use embassy_futures::{join::join, yield_now};
use embassy_time::{Duration, Instant, MockDriver};
use surf::{
    Counter, Either, Merge, Pass, Ride, RideExt, Rider, Sample, Sink,
    background::{Background, Follow},
    halt::{Halt, SafeState},
    launch,
    ops::{RollingMean, map},
    replay::{Collect, Replay, run_until_stalled},
    skeg::{Anytime, Constant, Controller, Elapsed, Policy},
    time::{Meter, Sampler, Sensor, Ticks},
    wave::{Broadcast, Latest, Overflow, Queue},
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

const fn at(n: u64) -> Instant {
    Instant::from_millis(n)
}

/// The mock clock is shared, so tests that use it take turns.
fn clock() -> MutexGuard<'static, ()> {
    static TURN: Mutex<()> = Mutex::new(());
    let turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    MockDriver::get().reset();
    turn
}

/// Does as many portions as its input says, 1 ms each. One more after it was told to wrap up.
struct Slow<'a> {
    left: Option<u32>,
    done: u32,
    /// What it was told about the time, in ms.
    times: &'a RefCell<Vec<u32>>,
}

impl<'a> Slow<'a> {
    const fn new(times: &'a RefCell<Vec<u32>>) -> Self {
        Self {
            left: None,
            done: 0,
            times,
        }
    }
}

impl Controller for Slow<'_> {
    type Scalar = f32;
    type Input = u32;
    type Output = u32;
    type State = ();
    fn step(&mut self, input: &u32, time: Elapsed<f32>) -> Option<u32> {
        self.begin(input, time).then(|| self.finish())?
    }
    fn state(&self) {}
    fn restore(&mut self, (): ()) {}
}

impl Anytime for Slow<'_> {
    /// 0 makes no sense, and 13 only turns out to be bad luck later.
    fn begin(&mut self, input: &u32, time: Elapsed<f32>) -> bool {
        self.times
            .borrow_mut()
            .push((time.since_last * 1e3).round() as u32);
        self.left = (*input > 0).then_some(*input);
        self.done = 0;
        *input > 0
    }
    fn advance(&mut self) -> Poll<Option<u32>> {
        MockDriver::get().advance(ms(1));
        let Some(left) = &mut self.left else {
            return Poll::Ready(None);
        };
        self.done += 1;
        *left -= 1;
        if *left == 0 {
            self.left = None;
            return Poll::Ready((self.done != 13).then_some(self.done));
        }
        Poll::Pending
    }
    fn wrap_up(&mut self) {
        self.left = Some(1);
    }
}

#[test]
fn it_stops_when_time_is_up() {
    static STOPPED: Counter = Counter::new();
    static DROPPED: Counter = Counter::new();
    let _clock = clock();
    let times = RefCell::new(vec![]);
    let mut answers = vec![];
    // Each input comes right after the last answer, which takes at most 21 ms.
    let inputs = [(0, 5), (5, 1000), (26, 0), (30, 13), (43, 2)];
    for (time, work) in inputs {
        // The clock is where the last one left it.
        while Instant::now() < at(time) {
            MockDriver::get().advance(ms(1));
        }
        let input = Replay::new([Sample::new(at(time), work)]);
        let rider = Background::new(
            input,
            Slow::new(&times),
            |_, n| Some(n),
            Collect(&mut answers),
        )
        .stop_after(ms(20))
        .count_out_of_time(&STOPPED)
        .count_dropped(&DROPPED);
        assert!(run_until_stalled(pin!(rider.run())).is_pending());
    }
    // With the timestamp of the input. The second one was stopped after 20 ms.
    let expected = [(0, 5), (5, 21), (43, 2)].map(|(time, n)| Sample::new(at(time), n));
    assert_eq!(answers, expected);
    assert_eq!((STOPPED.get(), DROPPED.get()), (1, 2));
}

/// An input without an answer does not count, so the next one is told the time since the last answer.
#[test]
fn it_knows_how_much_time_has_passed() {
    let _clock = clock();
    let times = RefCell::new(vec![]);
    let mut answers = vec![];
    // The one after 200 ms is late.
    let inputs = [(100, 1), (150, 0), (170, 13), (210, 1), (200, 1), (300, 1)];
    let inputs = Replay::new(inputs.map(|(time, work)| Sample::new(at(time), work)));
    let rider = Background::new(
        inputs,
        Slow::new(&times),
        |_, n| Some(n),
        Collect(&mut answers),
    );
    assert!(run_until_stalled(pin!(rider.run())).is_pending());
    assert_eq!(*times.borrow(), [0, 50, 70, 110, 90]);
    assert_eq!(answers.len(), 3);
}

/// The one that shares the executor gets a turn after each portion, and the next input is the newest.
#[test]
fn others_have_a_turn_between_two_portions() {
    static INPUT: Latest<Sample<u32>, 1> = Latest::new();
    let _clock = clock();
    let times = RefCell::new(vec![]);
    let mut answers = vec![];
    let turns = Cell::new(0);
    let longest = Cell::new(ms(0));
    let rider = Background::new(
        INPUT.rx(),
        Slow::new(&times),
        // An answer can be kept back. This also takes 1 ms, which must not add to that of the last portion.
        |_, n| {
            MockDriver::get().advance(ms(1));
            (n != 4).then_some(n)
        },
        Collect(&mut answers),
    );
    let other = async {
        let mut last = Instant::now();
        for i in 0..60 {
            INPUT.tx().put(Sample::new(Instant::now(), 10 + i)).await;
            yield_now().await;
            turns.set(turns.get() + 1);
            longest.set(longest.get().max(Instant::now() - last));
            last = Instant::now();
        }
        INPUT.tx().put(Sample::new(Instant::now(), 4)).await;
    };
    assert!(run_until_stalled(pin!(join(rider.run(), other))).is_pending());
    assert_eq!(turns.get(), 60);
    assert_eq!(longest.get(), ms(1));
    // 10 portions, during which 10 more came. Then the newest one, and so on.
    let values: Vec<_> = answers.iter().map(|answer| answer.value).collect();
    assert_eq!(values[0], 10);
    assert!(values[1] >= 19 && values[1] <= 21, "{values:?}");
    assert!(!values.contains(&4));
}

/// Says its number, and how old it is in ms, until it expires.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Until {
    number: u32,
    expires: f32,
}

impl Policy for Until {
    type Scalar = f32;
    type State = f32;
    type Command = (u32, u32);
    fn command(&self, state: &f32, age: f32) -> Option<(u32, u32)> {
        (age < self.expires && state.is_finite())
            .then_some((self.number, (age * 1e3).round() as u32))
    }
}

type Input = Either<Sample<f32>, Sample<Until>>;

const fn state(time: u64) -> Input {
    Either::First(Sample::new(at(time), 1.0))
}

const fn policy(time: u64, number: u32) -> Input {
    let expires = 0.05;
    Either::Second(Sample::new(at(time), Until { number, expires }))
}

#[test]
fn it_follows_the_newest_policy_until_that_expires() {
    static FALLBACKS: Counter = Counter::new();
    // This one brakes for 30 ms.
    let brake = Until {
        number: 99,
        expires: 0.03,
    };
    let mut logic = Follow::<Until, _>::new(brake).count_fallbacks(&FALLBACKS);
    let mut say = |input| logic.ride(input).map(|out| (out.at.as_millis(), out.value));

    assert_eq!(say(state(100)), Some((100, (99, 0))));
    assert_eq!(say(state(110)), Some((110, (99, 10))));
    assert_eq!(say(policy(105, 1)), None);
    // The age counts from the timestamp of the policy.
    assert_eq!(say(state(120)), Some((120, (1, 15))));
    assert_eq!(say(policy(118, 2)), None);
    // Older than the one that it has.
    assert_eq!(say(policy(110, 3)), None);
    assert_eq!(say(state(160)), Some((160, (2, 42))));
    assert_eq!(FALLBACKS.get(), 2);
    // It has expired, so the fallback starts again from 0.
    assert_eq!(say(state(170)), Some((170, (99, 0))));
    assert_eq!(say(state(190)), Some((190, (99, 20))));
    // And at some point, nobody knows what to do.
    assert_eq!(say(state(200)), None);
    assert_eq!(FALLBACKS.get(), 5);
    assert_eq!(say(policy(199, 4)), None);
    assert_eq!(say(state(210)), Some((210, (4, 11))));
    // A state that makes no sense to the policy.
    let broken = Either::First(Sample::new(at(211), f32::NAN));
    assert_eq!(say(broken), None);
}

/// One with a wrong timestamp must not stay forever.
#[test]
fn a_policy_from_the_future_is_not_used() {
    let mut logic = Follow::<Until, _>::new(Constant::new((0, 0)));
    logic.ride(policy(1_000_000, 1));
    for time in 0..7 {
        let out = logic.ride(state(time)).unwrap();
        assert_eq!(out.value, (0, 0));
        logic.ride(policy(time, 2));
    }
    logic.ride(policy(7, 2));
    assert_eq!(logic.ride(state(8)).unwrap().value, (2, 1));
}

#[test]
fn a_meter_shows_the_longest_delay() {
    /// Takes as many ms as the value says.
    struct Bus;
    impl Sink<Sample<u64>> for Bus {
        async fn put(&mut self, item: Sample<u64>) {
            MockDriver::get().advance(ms(item.value));
        }
    }
    impl SafeState for Bus {
        async fn make_safe(&mut self) {}
    }

    let _clock = clock();
    let meter = Meter::new(ms(10));
    MockDriver::get().advance(ms(100));
    // Taken 2 ms ago, and so on.
    let samples = [(98, 1), (93, 2), (95, 30), (133, 1)];
    let samples = samples.map(|(time, value)| Sample::new(at(time), value));
    let rider = Rider::new(Replay::new(samples), Pass, meter.on(Bus));
    assert!(run_until_stalled(pin!(rider.run())).is_pending());
    // Done after 101, 103, 133 and 134 ms.
    let timing = meter.timing();
    assert_eq!((timing.count, timing.late), (4, 1));
    assert_eq!((timing.delay, timing.gap), (ms(38), ms(30)));
    meter.reset();
    MockDriver::get().advance(ms(50));
    meter.done(Instant::now());
    let timing = meter.timing();
    assert_eq!((timing.count, timing.gap), (1, ms(0)));
}

struct Adc;

impl Sensor for Adc {
    type Value = f32;
    async fn read(&mut self) -> f32 {
        1.0
    }
}

struct Motor;

impl<T> Sink<Sample<T>> for Motor {
    async fn put(&mut self, _: Sample<T>) {}
}

impl SafeState for Motor {
    async fn make_safe(&mut self) {}
}

/// An executor that runs in an interrupt only takes what can move there. The compiler checks that here.
#[test]
fn riders_can_run_on_an_interrupt_executor() {
    static RAW: Broadcast<Sample<f32>, 4, 1> = Broadcast::new(Overflow::DropOldest);
    static STATE: Latest<Sample<f32>, 2> = Latest::new();
    static POLICY: Latest<Sample<Until>, 1> = Latest::new();
    static JOBS: Queue<Instant, 4> = Queue::new(Overflow::DropOldest);
    static HALT: Halt<u8, 1> = Halt::new();
    static METER: Meter = Meter::new(ms(1));

    fn start(high: SendSpawner) {
        launch!(
            high,
            acquire = Rider::new(Sampler::every(ms(1), Adc), Pass, RAW.tx())
        );
        launch!(
            high,
            smooth = Rider::new(
                RAW.rx(),
                RollingMean::<f32, 4>::new().then(map(|x: f32| x * 2.0)),
                STATE.tx()
            )
        );
        launch!(
            high,
            tick = Rider::new(Ticks::every(ms(1)), Pass, JOBS.tx())
        );
        launch!(
            high,
            follow = Rider::new(
                Merge::new(STATE.rx(), POLICY.rx()),
                Follow::new(Constant::new((0, 0))),
                METER.on(Motor)
            )
            .guarded_by(&HALT)
            .trip_if_idle(ms(5), 1)
        );
    }
    let _ = start;
}

#[cfg(feature = "nalgebra")]
mod with_a_solver {
    use surf::Source;
    use surf::{
        nalgebra::{Matrix1, Matrix2, SVector, Vector1, Vector2},
        skeg::{
            design::{lqr, sample},
            feedback::StateFeedback,
            optimize::{
                Mpc, Number, Plan, Task,
                sets::{Range, Set},
            },
            real::{Real, real},
        },
    };

    use super::*;

    /// Something that falls over by itself within a third of a second, with a weak motor.
    #[derive(Clone, Copy, Debug)]
    struct Stick;

    const STEP: f64 = 0.02;

    fn fall<S: Real, T: Number<S>>(x: &Vector2<T>, u: T, dt: f64) -> Vector2<T> {
        let dt = T::constant(dt);
        let speeding = x[0] * T::constant(9.0) + u;
        Vector2::new(x[0] + x[1] * dt, x[1] + speeding * dt)
    }

    impl<S: Real> Task<S, 2, 1> for Stick {
        fn next<T: Number<S>>(&self, x: &Vector2<T>, u: &Vector1<T>) -> Vector2<T> {
            fall(x, u[0], STEP)
        }
        fn cost<T: Number<S>>(&self, _: usize, x: &Vector2<T>, u: &Vector1<T>) -> T {
            x[0].squared() + x[1].squared() * T::constant(0.1) + u[0].squared() * T::constant(0.01)
        }
        fn final_cost<T: Number<S>>(&self, x: &Vector2<T>) -> T {
            (x[0] * T::constant(3.0) + x[1]).squared() * T::constant(10.0)
        }
        fn allowed(&self) -> impl Set<S, 1> {
            Range::within(real(6.0))
        }
    }

    /// Each portion takes its time.
    struct Slowly<C>(C);
    impl<C: Controller> Controller for Slowly<C> {
        type Scalar = C::Scalar;
        type Input = C::Input;
        type Output = C::Output;
        type State = C::State;
        fn step(&mut self, x: &C::Input, time: Elapsed<C::Scalar>) -> Option<C::Output> {
            self.0.step(x, time)
        }
        fn state(&self) -> C::State {
            self.0.state()
        }
        fn restore(&mut self, state: C::State) {
            self.0.restore(state);
        }
    }
    impl<C: Anytime> Anytime for Slowly<C> {
        fn begin(&mut self, x: &C::Input, time: Elapsed<C::Scalar>) -> bool {
            self.0.begin(x, time)
        }
        fn advance(&mut self) -> Poll<Option<C::Output>> {
            MockDriver::get().advance(ms(1));
            self.0.advance()
        }
        fn wrap_up(&mut self) {
            self.0.wrap_up();
        }
    }

    /// The solver takes 1 ms for each portion, and so gets a new plan ready every 40 ms or so. The loop
    /// runs every 1 ms, between two portions.
    #[test]
    fn a_plan_that_comes_late_still_works() {
        static STATE: Latest<Sample<Vector2<f32>>, 2> = Latest::new();
        static PLAN: Latest<Sample<Plan<f32, Stick, 2, 1, 20>>, 1> = Latest::new();
        static FALLBACKS: Counter = Counter::new();
        static LATE: Counter = Counter::new();
        let _clock = clock();

        let rates = Matrix2::new(0.0, 1.0, 9.0, 0.0);
        let system = sample(&rates, &Vector2::new(0.0, 1.0), 0.001);
        let gain = lqr(&system, &Matrix2::identity(), &Matrix1::new(0.01)).unwrap();
        let solver = Mpc::<f32, _, 2, 1, 20>::new(Stick, STEP as f32)
            .with_feedback(Vector2::new(1.0, 0.1), Vector1::new(0.01));
        let plan = Background::new(
            STATE.rx(),
            Slowly(solver),
            |solver: &Slowly<Mpc<f32, Stick, 2, 1, 20>>, _| Some(solver.0.plan()),
            PLAN.tx(),
        )
        .stop_after(ms(30))
        .count_out_of_time(&LATE);

        let world = Cell::new(Vector2::new(0.3_f32, 0.0));
        let longest = Cell::new(0.0_f32);
        let fast = async {
            let mut plans = PLAN.rx();
            let mut logic =
                Follow::new(StateFeedback::new(gain).with_limit(6.0)).count_fallbacks(&FALLBACKS);
            let mut last = Instant::now();
            loop {
                yield_now().await;
                let now = Instant::now();
                if now == last {
                    // The solver has nothing to do, so nobody else moves the clock.
                    MockDriver::get().advance(ms(1));
                    continue;
                }
                for _ in 0..(now - last).as_millis() {
                    if let Poll::Ready(plan) = embassy_futures::poll_once(pin!(plans.next())) {
                        logic.use_policy(plan);
                    }
                    let state = Sample::new(now, world.get());
                    let command: Sample<SVector<f32, 1>> = logic.command(&state).unwrap();
                    assert!(command.value[0].abs() <= 6.0);
                    // The motor is weaker than it should be.
                    world.set(fall(&world.get(), command.value[0] * 0.9, 0.001));
                    if now > at(3_000) {
                        longest.set(longest.get().max(world.get().amax()));
                    }
                }
                last = now;
                STATE.tx().put(Sample::new(now, world.get())).await;
                if now > at(5_000) {
                    break;
                }
            }
        };
        embassy_futures::block_on(embassy_futures::select::select(plan.run(), fast));
        // Only until the first plan was there.
        assert!(FALLBACKS.get() < 60, "{FALLBACKS:?}");
        assert!(longest.get() < 0.01, "it has not settled: {longest:?}");
        println!("{LATE:?}, {FALLBACKS:?}, {longest:?}");
    }
}
