//! A loop with a hard deadline next to solvers that misbehave, on an emulated Cortex-M4F.
//!
//! Something falls over by itself, and a loop holds it up, every millisecond and inside of an interrupt. It
//! follows plans that an `Mpc` makes in the background. Then the solver gets slow, blocks the processor, gets
//! nonsense, or never finishes. The loop must not miss a single millisecond, or this ends with an error.
//!
//! There is a second loop that only counts. It shares the executor with the solver, to show what would
//! happen without an interrupt.
#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(target_os = "none")]
#[path = "../clock.rs"]
mod clock;

#[cfg(target_os = "none")]
use chip::interrupt;

#[cfg(target_os = "none")]
mod chip {
    use core::{
        cell::{Cell, RefCell},
        panic::PanicInfo,
        pin::pin,
        task::Poll,
    };

    use cortex_m_semihosting::{
        debug::{self, EXIT_FAILURE, EXIT_SUCCESS},
        hprintln,
    };
    use critical_section::Mutex;
    use embassy_executor::Spawner;
    use embassy_futures::poll_once;
    use embassy_time::{Duration, Instant, Timer};
    use surf::{
        Counter, Rider, Sample, Sink, Source,
        background::{Background, Follow},
        launch,
        nalgebra::{Matrix1, Matrix2, Vector1, Vector2},
        ride_fn,
        skeg::{
            Anytime, Controller, Elapsed,
            design::{lqr, sample},
            feedback::StateFeedback,
            optimize::{
                Decision, Mpc, MpcState, Number, Plan, Task,
                sets::{Range, Set},
            },
            real::{Real, real},
        },
        time::{Meter, Ticks},
        wave::{Latest, LatestRx},
    };

    /// Something that falls over by itself within a third of a second, with a motor.
    #[derive(Clone, Copy, Debug)]
    struct Stick;

    const STEPS: usize = 20;
    const STEP: f32 = 0.02;

    fn fall<S: Real, T: Number<S>>(x: &Vector2<T>, push: T, seconds: S) -> Vector2<T> {
        let speeding = x[0] * T::constant(9.0) + push;
        Vector2::new(x[0] + x[1] * seconds, x[1] + speeding * seconds)
    }

    impl<S: Real> Task<S, 2, 1> for Stick {
        fn next<T: Number<S>>(&self, x: &Vector2<T>, u: &Vector1<T>) -> Vector2<T> {
            fall(x, u[0], real(f64::from(STEP)))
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

    type Solver = Mpc<f32, Stick, 2, 1, STEPS>;
    type StickPlan = Plan<f32, Stick, 2, 1, STEPS>;

    /// How the solver behaves.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Mood {
        Fine,
        /// Each portion blocks the processor for 20 ms.
        Slow,
        /// The first portion blocks it for 300 ms. A plan is good for 400 ms, so it expires before the next.
        Stuck,
        /// It gets a state at which all numbers overflow.
        Nonsense,
        /// It never finishes, and does not listen either.
        Endless,
    }

    static MOOD: Mutex<Cell<Mood>> = Mutex::new(Cell::new(Mood::Fine));

    fn mood() -> Mood {
        critical_section::with(|cs| MOOD.borrow(cs).get())
    }

    /// Blocks everything but interrupts.
    fn block(time: Duration) {
        let end = Instant::now() + time;
        while Instant::now() < end {}
    }

    struct Moody {
        solver: Solver,
        is_first: bool,
    }

    impl Controller for Moody {
        type Scalar = f32;
        type Input = Vector2<f32>;
        type Output = Decision<f32, 1>;
        type State = MpcState<f32, 2, 1, STEPS, 0>;

        fn step(&mut self, x: &Vector2<f32>, time: Elapsed<f32>) -> Option<Self::Output> {
            self.solver.step(x, time)
        }
        fn state(&self) -> Self::State {
            self.solver.state()
        }
        fn restore(&mut self, state: Self::State) {
            self.solver.restore(state);
        }
    }

    impl Anytime for Moody {
        fn begin(&mut self, x: &Vector2<f32>, time: Elapsed<f32>) -> bool {
            self.is_first = true;
            let x = if mood() == Mood::Nonsense {
                Vector2::repeat(1e38)
            } else {
                *x
            };
            self.solver.begin(&x, time)
        }

        fn advance(&mut self) -> Poll<Option<Self::Output>> {
            let is_first = core::mem::replace(&mut self.is_first, false);
            match mood() {
                Mood::Slow => block(Duration::from_millis(20)),
                Mood::Stuck if is_first => block(Duration::from_millis(300)),
                Mood::Endless => {
                    block(Duration::from_millis(1));
                    return Poll::Pending;
                }
                Mood::Fine | Mood::Stuck | Mood::Nonsense => {}
            }
            self.solver.advance()
        }

        fn wrap_up(&mut self) {
            self.solver.wrap_up();
        }
    }

    static STATE: Latest<Sample<Vector2<f32>>, 1> = Latest::new();
    static PLAN: Latest<Sample<StickPlan>, 1> = Latest::new();
    static FALLBACKS: Counter = Counter::new();
    static OUT_OF_TIME: Counter = Counter::new();
    /// Readings without a command.
    static SILENT: Counter = Counter::new();
    static FAST: Meter = Meter::new(Duration::from_micros(100));
    static SHARED: Meter = Meter::new(Duration::from_micros(500));

    /// The loop with the hard deadline, and the simulated world.
    struct Fast {
        logic: Follow<StickPlan, StateFeedback<f32, 2, 1>>,
        plans: LatestRx<'static, Sample<StickPlan>, 1>,
        world: Vector2<f32>,
        /// The furthest that it leaned.
        most: f32,
        calls: u32,
    }

    static FAST_LOOP: Mutex<RefCell<Option<Fast>>> = Mutex::new(RefCell::new(None));

    /// Comes every 100 µs. Every tenth is for the loop.
    pub(crate) fn interrupt() {
        critical_section::with(|cs| {
            if let Some(fast) = FAST_LOOP.borrow_ref_mut(cs).as_mut() {
                fast.tick();
            }
        });
    }

    impl Fast {
        fn tick(&mut self) {
            self.calls += 1;
            if !self.calls.is_multiple_of(10) {
                return;
            }
            // The interrupt was due when this period began.
            let due = Instant::from_micros(Instant::now().as_micros() / 100 * 100);
            if let Poll::Ready(plan) = poll_once(pin!(self.plans.next())) {
                self.logic.use_policy(plan);
            }
            let state = Sample::new(due, self.world);
            let push = if let Some(command) = self.logic.command(&state) {
                command.value[0]
            } else {
                SILENT.count();
                0.0
            };
            // Somebody leans against it all the time.
            self.world = fall(&self.world, push + 0.2, 1e-3);
            self.most = self.most.max(self.world[0].abs());
            assert!(poll_once(pin!(STATE.tx().put(state))).is_ready());
            FAST.done(due);
        }
    }

    /// The furthest that it leaned since the last time.
    fn most() -> f32 {
        critical_section::with(|cs| {
            FAST_LOOP
                .borrow_ref_mut(cs)
                .as_mut()
                .map_or(f32::INFINITY, |fast| core::mem::take(&mut fast.most))
        })
    }

    /// Does nothing, on time or not.
    struct Nowhere;

    impl Sink<Sample<()>> for Nowhere {
        async fn put(&mut self, _: Sample<()>) {}
    }

    #[embassy_executor::main]
    async fn main(spawner: Spawner) {
        let Some(chip) = cortex_m::Peripherals::take() else {
            panic!("somebody else has the timer");
        };
        crate::clock::start(chip.SYST);

        let rates = Matrix2::new(0.0, 1.0, 9.0, 0.0);
        let system = sample(&rates, &Vector2::new(0.0, 1.0), 1e-3);
        let Ok(gain) = lqr(&system, &Matrix2::identity(), &Matrix1::new(0.01_f32)) else {
            panic!("there is a gain for this");
        };
        let fallback = StateFeedback::new(gain).with_limit(6.0);
        critical_section::with(|cs| {
            FAST_LOOP.replace(
                cs,
                Some(Fast {
                    logic: Follow::new(fallback).count_fallbacks(&FALLBACKS),
                    plans: PLAN.rx(),
                    world: Vector2::new(0.1, 0.0),
                    most: 0.0,
                    calls: 0,
                }),
            )
        });
        launch!(
            spawner,
            plan = Background::new(
                STATE.rx(),
                Moody {
                    solver: Mpc::new(Stick, STEP)
                        .with_feedback(Vector2::new(1.0, 0.1), Vector1::new(0.01)),
                    is_first: true,
                },
                |moody: &Moody, _| Some(moody.solver.plan()),
                PLAN.tx(),
            )
            .stop_after(Duration::from_millis(60))
            .count_out_of_time(&OUT_OF_TIME)
        );
        launch!(
            spawner,
            shared = Rider::new(
                Ticks::every(Duration::from_millis(1)),
                ride_fn(|at| Some(Sample::new(at, ()))),
                SHARED.on(Nowhere)
            )
        );

        for (mood, needs_fallback) in [
            (Mood::Fine, Some(false)),
            (Mood::Slow, Some(false)),
            (Mood::Stuck, None),
            (Mood::Nonsense, Some(true)),
            (Mood::Endless, Some(true)),
            // It recovers.
            (Mood::Fine, Some(false)),
        ] {
            check(mood, needs_fallback).await;
        }
        hprintln!("all is well after {} ms", Instant::now().as_millis());
        debug::exit(EXIT_SUCCESS);
    }

    /// Lets a solver in this mood run for a second. `needs_fallback` says whether the loop has to use the
    /// fallback always or never.
    async fn check(mood: Mood, needs_fallback: Option<bool>) {
        critical_section::with(|cs| MOOD.borrow(cs).set(mood));
        // The last plan is good for 400 ms.
        Timer::after(Duration::from_millis(700)).await;
        let _ = most();
        FAST.reset();
        SHARED.reset();
        let (begin, silent, fallbacks) = (Instant::now(), SILENT.get(), FALLBACKS.get());
        let late = OUT_OF_TIME.get();
        Timer::after(Duration::from_secs(1)).await;
        let (fast, shared, most) = (FAST.timing(), SHARED.timing(), most());
        let millis = (Instant::now() - begin).as_millis() as u32;
        let fallbacks = FALLBACKS.get() - fallbacks;

        assert!(fast.count.abs_diff(millis) <= 2, "{fast:?} in {millis} ms");
        assert_eq!(fast.late, 0, "{fast:?}");
        assert!(fast.gap < Duration::from_micros(1_100), "{fast:?}");
        assert_eq!(SILENT.get(), silent, "it did not know what to do");
        assert!(
            most < 0.05,
            "it leaned by {most}. {fast:?}, {fallbacks} fallbacks"
        );
        match needs_fallback {
            Some(true) => assert!(fallbacks + 2 >= fast.count, "{fallbacks}"),
            Some(false) => assert_eq!(fallbacks, 0),
            None => assert!(fallbacks > 0 && fallbacks < fast.count, "{fallbacks}"),
        }
        hprintln!(
            "ok: {:<8} {} commands, {} from the fallback, each within {} us, {} plans were stopped",
            Name(mood),
            fast.count,
            fallbacks,
            fast.delay.as_micros(),
            OUT_OF_TIME.get() - late,
        );
        hprintln!(
            "             next to the solver, it would have been late by {} us",
            shared.gap.as_micros().saturating_sub(1_000)
        );
        if matches!(mood, Mood::Slow | Mood::Stuck) {
            assert!(
                shared.gap > Duration::from_millis(15),
                "this proves nothing"
            );
        }
    }

    struct Name(Mood);

    impl core::fmt::Display for Name {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.pad(match self.0 {
                Mood::Fine => "fine",
                Mood::Slow => "slow",
                Mood::Stuck => "stuck",
                Mood::Nonsense => "nonsense",
                Mood::Endless => "endless",
            })
        }
    }

    #[panic_handler]
    fn panic(info: &PanicInfo) -> ! {
        hprintln!("{}", info);
        debug::exit(EXIT_FAILURE);
        loop {
            cortex_m::asm::wfi();
        }
    }
}

#[cfg(not(target_os = "none"))]
fn main() {
    println!(
        "This is for a chip. `tests/background.rs` in the library does the same on a computer."
    );
}
