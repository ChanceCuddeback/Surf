//! Safe shutdown: faults at every possible moment, stuck riders, time limits, supervision.
#![cfg(feature = "std")]

use std::{
    cell::{Cell, RefCell},
    pin::{Pin, pin},
    sync::{
        Arc, Mutex, MutexGuard, PoisonError,
        atomic::{AtomicBool, Ordering},
    },
    task::{Context, Poll, Wake, Waker},
};

use embassy_futures::{
    join::{join, join3},
    yield_now,
};
use embassy_time::{Duration, Instant, MockDriver};
use surf::{
    Pass, RideExt, Rider, Sample, Sink, Source,
    halt::{NotSafe, SafeState},
    ops::{Crossing, Threshold, map},
    replay::{Collect, OnTime, Replay, run_for, run_until_stalled},
    ride_fn, stress,
    time::{Heard, Timeout},
    wave::{Broadcast, Overflow, Queue},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fault {
    First,
    Second,
    Silent,
    Stuck,
}

type Halt<const N: usize> = surf::halt::Halt<Fault, N>;

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// The mock clock is shared, so tests that use it take turns.
fn clock() -> MutexGuard<'static, ()> {
    static TURN: Mutex<()> = Mutex::new(());
    TURN.lock().unwrap_or_else(PoisonError::into_inner)
}

fn pass<F: Future>(future: Pin<&mut F>, time: Duration) -> Poll<F::Output> {
    run_for(future, time, ms(1), |step| MockDriver::get().advance(step))
}

#[derive(Clone, Debug, PartialEq)]
enum Did {
    Begin(u32),
    Finish(u32),
    Safe,
}

/// An actuator that takes a while for everything and calls `moment` wherever an interrupt
/// might strike.
struct Heater<'a> {
    log: &'a RefCell<Vec<Did>>,
    moment: &'a dyn Fn(),
}

impl Sink<u32> for Heater<'_> {
    async fn put(&mut self, power: u32) {
        (self.moment)();
        self.log.borrow_mut().push(Did::Begin(power));
        (self.moment)();
        yield_now().await;
        (self.moment)();
        self.log.borrow_mut().push(Did::Finish(power));
        (self.moment)();
    }
}

impl SafeState for Heater<'_> {
    async fn make_safe(&mut self) {
        (self.moment)();
        yield_now().await;
        self.log.borrow_mut().push(Did::Safe);
        (self.moment)();
    }
}

struct Input<'a>(Replay<std::ops::Range<u32>>, &'a dyn Fn());

impl Source for Input<'_> {
    type Item = u32;

    async fn next(&mut self) -> u32 {
        (self.1)();
        let item = self.0.next().await;
        (self.1)();
        item
    }
}

/// Runs five items and trips at the `n`th moment. Returns the log, and how many moments
/// there were.
fn trip_at(n: usize) -> (Vec<Did>, usize) {
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let count = Cell::new(0);
    let moment = || {
        if count.get() == n {
            halt.trip(Fault::First);
        }
        count.set(count.get() + 1);
    };
    let logic = ride_fn(|n| {
        moment();
        Some(n)
    });
    let heater = Heater {
        log: &log,
        moment: &moment,
    };
    let rider = Rider::new(Input(Replay::new(0..5), &moment), logic, heater).guarded_by(&halt);
    assert!(run_until_stalled(pin!(rider.run())).is_pending());
    (log.into_inner(), count.get())
}

#[test]
fn a_fault_at_any_moment_ends_in_a_safe_state() {
    let (undisturbed, moments) = trip_at(usize::MAX);
    assert_eq!(undisturbed.len(), 10);
    assert!(moments > 30);
    let mut cut_off = 0;
    for n in 0..moments {
        let (log, _) = trip_at(n);
        let safe = log.iter().position(|did| *did == Did::Safe);
        let safe = safe.unwrap_or_else(|| panic!("never safe when tripped at {n}"));
        assert_eq!(
            safe,
            log.len() - 1,
            "acted after it was safe, at {n}: {log:?}"
        );
        // At most the step in progress gets to finish. Nothing new is started, apart from what
        // was already on its way when the fault struck in the middle of it.
        assert_eq!(log[..safe], undisturbed[..safe], "at {n}");
        cut_off += usize::from(matches!(log[..safe], [.., Did::Begin(_)]));
    }
    assert!(cut_off >= 5, "no write was ever cut off in the middle");
}

/// A sink that may hang, and notes when it was made safe or dropped.
struct Valve<'a> {
    log: &'a RefCell<Vec<String>>,
    name: &'static str,
    hangs: bool,
    hangs_when_closing: bool,
}

impl<'a> Valve<'a> {
    const fn new(log: &'a RefCell<Vec<String>>, name: &'static str) -> Self {
        Self {
            log,
            name,
            hangs: false,
            hangs_when_closing: false,
        }
    }

    fn note(&self, what: &str) {
        self.log.borrow_mut().push(format!("{} {what}", self.name));
    }
}

impl<T: std::fmt::Debug> Sink<T> for Valve<'_> {
    async fn put(&mut self, item: T) {
        if self.hangs {
            std::future::pending::<()>().await;
        }
        self.note(&format!("{item:?}"));
    }
}

impl SafeState for Valve<'_> {
    async fn make_safe(&mut self) {
        if self.hangs_when_closing {
            std::future::pending::<()>().await;
        }
        self.note("safe");
    }
}

impl Drop for Valve<'_> {
    fn drop(&mut self) {
        self.note("dropped");
    }
}

#[test]
fn idle_stuck_and_late_riders_all_become_safe() {
    let halt = Halt::<4>::new();
    let log = RefCell::new(vec![]);
    let queue = Queue::<u32, 1>::new(Overflow::Block);
    let idle = Rider::new(queue.rx(), Pass, Valve::new(&log, "idle")).guarded_by(&halt);
    let mut valve = Valve::new(&log, "stuck");
    valve.hangs = true;
    let stuck = Rider::new(Replay::new([1]), Pass, valve).guarded_by(&halt);
    let busy = Rider::new(Replay::new([7]), Pass, Valve::new(&log, "busy")).guarded_by(&halt);
    let mut running = pin!(join3(idle.run(), stuck.run(), busy.run()));
    assert!(run_until_stalled(running.as_mut()).is_pending());
    assert_eq!(*log.borrow(), ["busy 7"]);
    assert_eq!(halt.cause(), None);

    assert!(halt.trip(Fault::First));
    assert!(!halt.trip(Fault::Second), "only the first cause counts");
    assert!(run_until_stalled(running.as_mut()).is_pending());
    assert_eq!(
        *log.borrow(),
        ["busy 7", "idle safe", "stuck safe", "busy safe"]
    );
    assert_eq!(halt.cause(), Some(Fault::First));
    assert_eq!(
        run_until_stalled(pin!(halt.tripped())),
        Poll::Ready(Fault::First)
    );

    // One rider is missing, so nobody can claim that everything is safe.
    let _turn = clock();
    let missing = Poll::Ready(Err(NotSafe { riders: 1 }));
    assert_eq!(pass(pin!(halt.all_safe_within(ms(5))), ms(10)), missing);
    // It turns up after the fault, and never acts.
    let late = Rider::new(Replay::new([9]), Pass, Valve::new(&log, "late")).guarded_by(&halt);
    let mut late = pin!(late.run());
    assert!(run_until_stalled(late.as_mut()).is_pending());
    assert_eq!(log.borrow().last().unwrap(), "late safe");
    assert_eq!(
        pass(pin!(halt.all_safe_within(ms(5))), ms(0)),
        Poll::Ready(Ok(()))
    );
    // Dropping a pin can change its level, so the outputs are kept.
    assert!(!log.borrow().iter().any(|l| l.ends_with("dropped")));
}

#[test]
#[should_panic(expected = "more riders are guarded")]
fn too_many_riders_are_refused() {
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let rider = |name| Rider::new(Replay::new([1]), Pass, Valve::new(&log, name));
    let _one = rider("one").guarded_by(&halt);
    let _two = rider("two").guarded_by(&halt);
}

#[test]
fn decisions_can_trip_it_and_others_keep_running() {
    let halt = Halt::<1>::new();
    let (log, mut diary) = (RefCell::new(vec![]), vec![]);
    let at = |n: u64| Sample::new(Instant::from_ticks(n), n);
    {
        let guard = ride_fn(|s: Sample<u64>| (s.value > 3).then(|| s.map(|_| Fault::Second)));
        let decide = Rider::new(Replay::new((0..6).map(at)), guard, &halt);
        let heat = Rider::new(Replay::new(0..100), Pass, Valve::new(&log, "heat"));
        let write = Rider::new(Replay::new(0..100), Pass, Collect(&mut diary));
        let lineup = join3(decide.run(), heat.guarded_by(&halt).run(), write.run());
        let mut lineup = pin!(lineup);
        assert!(run_until_stalled(lineup.as_mut()).is_pending());
        assert_eq!(log.borrow().last().unwrap(), "heat safe");
    }
    assert!(log.borrow().len() < 10, "{log:?}");
    assert_eq!(diary.len(), 100);
}

#[test]
fn a_pair_of_outputs_is_made_safe_together() {
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let mut hanging = Valve::new(&log, "a");
    hanging.hangs_when_closing = true;
    let both = (hanging, Valve::new(&log, "b"));
    let mut rider = pin!(
        Rider::new(Replay::new([1]), Pass, both)
            .guarded_by(&halt)
            .run()
    );
    halt.trip(Fault::First);
    assert!(run_until_stalled(rider.as_mut()).is_pending());
    // The one that hangs does not hold up the other, but it does count.
    assert_eq!(*log.borrow(), ["b safe"]);
    let _turn = clock();
    let one = Poll::Ready(Err(NotSafe { riders: 1 }));
    assert_eq!(pass(pin!(halt.all_safe_within(ms(5))), ms(10)), one);
}

/// Commands every 10 ms, starting 10 ms from now.
fn commands(n: u64) -> Vec<Sample<u64>> {
    let now = Instant::now();
    (1..=n).map(|i| Sample::new(now + ms(i * 10), i)).collect()
}

#[test]
fn commands_that_stop_coming_trip_it() {
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let start = Instant::now();
    let valve = Valve::new(&log, "valve");
    let input = OnTime::new(commands(5));
    let rider = Rider::new(input, ride_fn(|s: Sample<u64>| Some(s.value)), valve);
    let mut rider = pin!(
        rider
            .guarded_by(&halt)
            .trip_if_idle(ms(25), Fault::Silent)
            .run()
    );
    // The last command comes at 50 ms.
    assert!(pass(rider.as_mut(), ms(74)).is_pending());
    assert_eq!((halt.cause(), log.borrow().len()), (None, 5));
    assert!(pass(rider.as_mut(), ms(1)).is_pending());
    assert_eq!(Instant::now() - start, ms(75));
    assert_eq!(halt.cause(), Some(Fault::Silent));
    assert_eq!(log.borrow().last().unwrap(), "valve safe");
}

#[test]
fn the_limit_starts_with_the_first_command_and_covers_a_stuck_write() {
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let queue = Queue::<u32, 1>::new(Overflow::Block);
    let mut valve = Valve::new(&log, "valve");
    valve.hangs = true;
    let rider = Rider::new(queue.rx(), Pass, valve).guarded_by(&halt);
    let mut rider = pin!(rider.trip_if_idle(ms(25), Fault::Stuck).run());
    assert!(pass(rider.as_mut(), ms(1_000)).is_pending());
    assert_eq!(halt.cause(), None, "it was never switched on");
    let send = |n| assert!(run_until_stalled(pin!(queue.tx().put(n))).is_ready());
    send(1);
    assert!(pass(rider.as_mut(), ms(24)).is_pending());
    assert_eq!(halt.cause(), None);
    assert!(pass(rider.as_mut(), ms(1)).is_pending());
    assert_eq!(halt.cause(), Some(Fault::Stuck));
    assert_eq!(*log.borrow(), ["valve safe"]);
}

#[test]
fn logic_that_takes_too_long_does_not_act_late() {
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let slow = ride_fn(|n: u32| {
        MockDriver::get().advance(if n == 2 { ms(30) } else { ms(5) });
        Some(n)
    });
    let rider = Rider::new(Replay::new([1, 2, 3]), slow, Valve::new(&log, "valve"));
    let rider = rider.guarded_by(&halt).trip_if_idle(ms(25), Fault::Silent);
    assert!(run_until_stalled(pin!(rider.run())).is_pending());
    assert_eq!(log.borrow()[..2], ["valve 1", "valve safe"]);
}

/// A thermostat as an example of a decision: heats below 20 °C and stops at 25 °C.
fn thermostat(crossing: Crossing) -> u32 {
    u32::from(crossing == Crossing::Falling)
}

/// Readings every 10 ms for a second, 15 °C at first and `then` after 100 ms.
fn readings(then: f32) -> Vec<Sample<f32>> {
    let now = Instant::now();
    let reading = |i: u64| Sample::new(now + ms(i * 10), if i <= 10 { 15.0 } else { then });
    (1..=100).map(reading).collect()
}

#[test]
fn only_what_reaches_the_output_counts() {
    // The sensor breaks and sends nonsense. That leads to no decision, so the heater stays on.
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let logic = Threshold::new(20.0, 25.0).repeating().then(map(thermostat));
    let rider = Rider::new(
        OnTime::new(readings(f32::NAN)),
        logic,
        Valve::new(&log, "heat"),
    );
    let rider = rider.guarded_by(&halt).trip_if_idle(ms(50), Fault::Silent);
    let mut rider = pin!(rider.run());
    assert!(pass(rider.as_mut(), ms(149)).is_pending());
    assert_eq!((halt.cause(), log.borrow().len()), (None, 10));
    assert!(pass(rider.as_mut(), ms(1)).is_pending());
    assert_eq!(halt.cause(), Some(Fault::Silent));
    assert_eq!(log.borrow().last().unwrap(), "heat safe");
}

#[test]
fn silence_that_is_reported_is_still_silence() {
    // `Timeout` turns silence into items, which must not count as commands.
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let input = Timeout::new(OnTime::new(commands(5)), ms(10));
    let logic = ride_fn(|heard: Heard<Sample<u64>>| match heard {
        Heard::Item(command) => Some(command.value),
        Heard::Silent => None,
    });
    let rider = Rider::new(input, logic, Valve::new(&log, "valve"));
    let rider = rider.guarded_by(&halt).trip_if_idle(ms(25), Fault::Silent);
    assert!(pass(pin!(rider.run()), ms(80)).is_pending());
    assert_eq!(halt.cause(), Some(Fault::Silent));
}

#[test]
fn a_decision_that_repeats_itself_keeps_going() {
    // Between the limits nothing changes, but the readings are fine.
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let logic = Threshold::new(20.0, 25.0).repeating().then(map(thermostat));
    let rider = Rider::new(OnTime::new(readings(22.0)), logic, Valve::new(&log, "heat"));
    let rider = rider.guarded_by(&halt).trip_if_idle(ms(50), Fault::Silent);
    let mut rider = pin!(rider.run());
    assert!(pass(rider.as_mut(), ms(1_000)).is_pending());
    assert_eq!((halt.cause(), log.borrow().len()), (None, 100));
}

#[test]
fn others_go_on_after_a_fault() {
    // A heater and a log listen to the same wave, which waits for its slowest receiver.
    let _turn = clock();
    for overflow in [Overflow::Block, Overflow::DropOldest] {
        let halt = Halt::<1>::new();
        let log = RefCell::new(vec![]);
        let written = Cell::new(0);
        let wave = Broadcast::<u64, 4, 2>::new(overflow);
        let logic = ride_fn(|s: Sample<u64>| Some(s.value));
        let source = Rider::new(OnTime::new(commands(100)), logic, wave.tx());
        let mut heater = Valve::new(&log, "heater");
        // Even if it never becomes safe.
        heater.hangs_when_closing = true;
        let heater = Rider::new(wave.rx(), Pass, heater).guarded_by(&halt);
        let count = ride_fn(|_| {
            written.set(written.get() + 1);
            None::<u64>
        });
        let mut nothing = Vec::<u64>::new();
        let logger = Rider::new(wave.rx(), count, Collect(&mut nothing));
        halt.trip(Fault::First);
        let mut all = pin!(join3(source.run(), heater.run(), logger.run()));
        assert!(pass(all.as_mut(), ms(1_000)).is_pending());
        assert_eq!(written.get(), 100, "{overflow:?}");
    }
}

#[test]
fn stress_finds_the_time_limit() {
    // Commands every 10 ms and a limit of 45 ms. A gap of 30 ms swallows three commands at
    // most, which leaves 40 ms of silence. A gap of 40 ms makes it 50.
    let _turn = clock();
    let run = |gap: &u64, rng: &mut stress::Rng| {
        let halt = Halt::<1>::new();
        let log = RefCell::new(vec![]);
        let mut data = commands(40);
        let end = data.last().unwrap().at;
        stress::gap(&mut data, ms(*gap), rng);
        // Gaps at the very end cannot be told from the end of the recording.
        data.push(Sample::new(end, 99));
        let logic = ride_fn(|s: Sample<u64>| Some(s.value));
        let rider = Rider::new(OnTime::new(data), logic, Valve::new(&log, "valve"));
        let rider = rider.guarded_by(&halt).trip_if_idle(ms(45), Fault::Silent);
        assert!(pass(pin!(rider.run()), ms(410)).is_pending());
        halt.cause()
    };
    let report = stress::margin(&None, (0..=60).step_by(10), 60, run, |a, b| a == b);
    assert_eq!(report.safe_up_to(), Some(&30), "{report}");
}

#[test]
fn the_watchdog_is_fed_while_everyone_answers() {
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let fed = Cell::new(0);
    let queue = Queue::<u32, 1>::new(Overflow::Block);
    // Idle, but alive.
    let rider = Rider::new(queue.rx(), Pass, Valve::new(&log, "valve")).guarded_by(&halt);
    let supervise = halt.supervise(ms(10), ms(20), Fault::Stuck, || fed.set(fed.get() + 1));
    let mut both = pin!(join(rider.run(), supervise));
    assert!(pass(both.as_mut(), ms(95)).is_pending());
    assert_eq!((fed.get(), halt.cause()), (10, None));

    // After a fault that was handled well, it goes on.
    halt.trip(Fault::First);
    assert!(pass(both.as_mut(), ms(100)).is_pending());
    assert_eq!(*log.borrow(), ["valve safe"]);
    assert!((20..=22).contains(&fed.get()), "{}", fed.get());
}

#[test]
fn the_watchdog_is_not_fed_when_a_rider_hangs() {
    let _turn = clock();
    let halt = Halt::<2>::new();
    let log = RefCell::new(vec![]);
    let fed = Cell::new(0);
    let queue = Queue::<u32, 1>::new(Overflow::Block);
    let rider = |name| Rider::new(queue.rx(), Pass, Valve::new(&log, name)).guarded_by(&halt);
    let good = rider("good");
    let mut hung = pin!(rider("hung").run());
    assert!(run_until_stalled(hung.as_mut()).is_pending());
    // From here on `hung` gets no processor time.
    let supervise = halt.supervise(ms(10), ms(20), Fault::Stuck, || fed.set(fed.get() + 1));
    let mut both = pin!(embassy_futures::select::select(good.run(), supervise));
    let start = Instant::now();
    let ended = pass(both.as_mut(), ms(1_000));
    let Poll::Ready(embassy_futures::select::Either::Second(not_safe)) = ended else {
        panic!("it should have given up");
    };
    assert_eq!(not_safe, NotSafe { riders: 1 });
    assert_eq!((halt.cause(), fed.get()), (Some(Fault::Stuck), 1));
    // Noticed after 10 ms, given up after 20 more. The healthy rider was made safe.
    assert_eq!(Instant::now() - start, ms(30));
    assert_eq!(*log.borrow(), ["good safe"]);
}

/// Polls like a real executor does: only the task that was woken.
struct Task {
    woken: Arc<Flag>,
}

struct Flag(AtomicBool);

impl Wake for Flag {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::SeqCst);
    }
}

impl Task {
    fn new() -> Self {
        Self {
            woken: Arc::new(Flag(AtomicBool::new(false))),
        }
    }

    fn poll<F: Future>(&self, future: Pin<&mut F>) -> Poll<F::Output> {
        let waker = Waker::from(self.woken.clone());
        future.poll(&mut Context::from_waker(&waker))
    }

    /// Whether it was woken since the last time.
    fn was_woken(&self) -> bool {
        self.woken.0.swap(false, Ordering::SeqCst)
    }
}

#[test]
fn everyone_who_waits_is_woken_and_nobody_else() {
    let _turn = clock();
    let halt = Halt::<2>::new();
    let log = RefCell::new(vec![]);
    let queue = Queue::<u32, 1>::new(Overflow::Block);
    let rider = |name| Rider::new(queue.rx(), Pass, Valve::new(&log, name)).guarded_by(&halt);
    let (mut a, mut b) = (pin!(rider("a").run()), pin!(rider("b").run()));
    let mut supervise = pin!(halt.supervise(ms(10), ms(20), Fault::Stuck, || {}));
    let mut logger = pin!(halt.tripped());
    let tasks = [Task::new(), Task::new(), Task::new(), Task::new()];

    assert!(tasks[0].poll(a.as_mut()).is_pending());
    assert!(tasks[1].poll(b.as_mut()).is_pending());
    assert!(tasks[2].poll(supervise.as_mut()).is_pending());
    assert!(tasks[3].poll(logger.as_mut()).is_pending());
    // The supervisor called the roll. Otherwise they leave each other alone.
    assert_eq!(
        tasks.each_ref().map(Task::was_woken),
        [true, true, false, false]
    );
    assert!(tasks[0].poll(a.as_mut()).is_pending());
    assert!(tasks[1].poll(b.as_mut()).is_pending());
    assert_eq!(tasks.each_ref().map(Task::was_woken), [false; 4]);

    halt.trip(Fault::First);
    assert_eq!(tasks.each_ref().map(Task::was_woken), [true; 4]);
    assert!(tasks[2].poll(supervise.as_mut()).is_pending());
    assert_eq!(tasks[3].poll(logger.as_mut()), Poll::Ready(Fault::First));
    // The supervisor hears of every rider that has become safe.
    assert!(tasks[0].poll(a.as_mut()).is_pending());
    assert_eq!(
        tasks.each_ref().map(Task::was_woken),
        [false, false, true, false]
    );
    assert!(tasks[2].poll(supervise.as_mut()).is_pending());
    assert!(tasks[1].poll(b.as_mut()).is_pending());
    assert_eq!(
        tasks.each_ref().map(Task::was_woken),
        [false, false, true, false]
    );
    assert_eq!(*log.borrow(), ["a safe", "b safe"]);
}

#[test]
fn recordings_can_play_on_time() {
    let _turn = clock();
    let start = Instant::now();
    let mut seen = vec![];
    {
        let stamp = ride_fn(|s: Sample<u64>| Some((s.value, Instant::now() - start)));
        let rider = Rider::new(OnTime::new(commands(3)), stamp, Collect(&mut seen));
        assert!(pass(pin!(rider.run()), ms(25)).is_pending());
    }
    assert_eq!(seen, [(1, ms(10)), (2, ms(20))]);
}

#[test]
fn an_actuator_with_logic_in_front_can_be_made_safe() {
    let _turn = clock();
    let halt = Halt::<1>::new();
    let log = RefCell::new(vec![]);
    let heater = Heater {
        log: &log,
        moment: &|| (),
    };
    let limited = ride_fn(|power: u32| Some(power.min(3))).put_into(heater);
    let rider = Rider::new(Replay::new([9]), Pass, limited).guarded_by(&halt);
    let mut rider = pin!(rider.run());
    let _ = pass(rider.as_mut(), ms(5));
    halt.trip(Fault::First);
    let _ = pass(rider, ms(5));
    assert_eq!(*log.borrow(), [Did::Begin(3), Did::Finish(3), Did::Safe]);
}
