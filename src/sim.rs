//! Run riders against a simulated world, with a clock that the simulation controls.
//!
//! A simulated minute passes as fast as the computer can calculate it, and the same run gives the same
//! result every time, however busy the computer is. Riders do not notice: they are launched on a normal
//! Embassy executor, and wait for normal timers.
//!
//! You bring the world, such as a few equations or a physics engine, as a [`World`]. [`Sim`] is a handle to
//! it. Sensors and motors for the riders keep a copy of that, and are written like those for real hardware:
//!
//! ```
//! use embassy_time::{Duration, Timer};
//! use surf::{Pass, Rider, Sample, Sink, launch, ops::map, sim::{Sim, World}, time::{Sampler, Sensor}};
//!
//! /// A tank that leaks.
//! struct Tank {
//!     /// In liters.
//!     water: f32,
//!     /// In liters per second.
//!     inflow: f32,
//! }
//!
//! impl World for Tank {
//!     fn step(&mut self, time: Duration) {
//!         let seconds = time.as_micros() as f32 * 1e-6;
//!         self.water += (self.inflow - 0.1 * self.water) * seconds;
//!     }
//! }
//!
//! struct Gauge(Sim<Tank>);
//!
//! impl Sensor for Gauge {
//!     type Value = f32;
//!
//!     async fn read(&mut self) -> f32 {
//!         self.0.with(|tank| tank.water)
//!     }
//! }
//!
//! struct Pump(Sim<Tank>);
//!
//! impl Sink<Sample<f32>> for Pump {
//!     async fn put(&mut self, inflow: Sample<f32>) {
//!         // What a chip needs to compute the command. In a simulation, that takes no time by itself.
//!         Timer::after_millis(3).await;
//!         self.0.with(|tank| tank.inflow = inflow.value);
//!     }
//! }
//!
//! let sim = Sim::new(Tank { water: 0.0, inflow: 0.0 }, Duration::from_millis(1));
//! let (gauge, pump, tank) = (Gauge(sim.clone()), Pump(sim.clone()), sim.clone());
//! let water = sim.run(async move |spawner| {
//!     launch!(spawner, fill[gauge: Gauge, pump: Pump] = Rider::new(
//!         Sampler::every(Duration::from_millis(100), gauge),
//!         map(|water: f32| 2.0 * (5.0 - water) + 0.5),
//!         pump,
//!     ));
//!     Timer::after_secs(60).await;
//!     tank.with(|tank| tank.water)
//! });
//! assert!((water - 5.0).abs() < 0.01);
//! ```
//!
//! # Whose turn it is
//!
//! 1. Riders run until all of them wait for something. No time passes meanwhile.
//! 2. The world moves on by one step.
//! 3. The clock moves on by the same step, and wakes those who have waited for that.
//!
//! So a reading shows the world exactly at its timestamp, and what a motor does counts from that instant on.
//!
//! # What takes time
//!
//! Computing takes none, although it does on a chip. Often, that delay decides whether a controller works. So
//! state it, as in the pump above: `Timer::after(delay).await` before the command takes effect. As on a chip, the
//! rider cannot take the next reading meanwhile, and a [`Halt`](crate::halt::Halt) stops a command
//! that is still on its way.
//!
//! For the same reason, a [`Background`](crate::background::Background) never runs out of time here. Its worker has to
//! end by itself, for example after a number of passes.
//!
//! # What to look out for
//!
//! - **Only for simulations.** The feature `sim` turns on the `mock-driver` of `embassy-time`. A program has one clock, so
//!   it cannot be linked together with `embassy-time/std` or with the clock of a chip. Cargo joins the
//!   features of all packages that it builds together, so keep simulations in a package that you build on its own.
//! - **One at a time.** The whole program shares that clock. If tests run two simulations at the same time, they
//!   panic. Let each test take a lock, or put each into a file of its own.
//! - **Timers wake up with a step,** and never in between. Choose one that fits a whole number of times into all periods
//!   and delays. Otherwise, riders are late by up to a step.
//! - **Riders have to wait for something.** One that never does holds up the simulation forever, as it would hold up
//!   a chip. If the simulated clock stands still for 5 real seconds, a message on the standard error output says so.
//! - **No `generic-queue-N` of `embassy-time`,** unless `N` is larger than the number of tasks that wait for a timer. With more of
//!   them, tasks push each other out of that queue all the time, and the clock stands still as well. Without the feature,
//!   there is no limit. Another package that is built together with yours can turn it on.
//! - **The same result** needs a world that always does the same, with random numbers from a fixed seed. What comes from
//!   other threads or a network, such as a [`Port`](crate::port), comes at a different simulated time in each run.
//! - A task can be launched once per program, and so can a lineup made with [`launch!`](crate::launch). To run one twice,
//!   start the program twice, or build the riders inside of the story and join them.
//! - **Do not spawn a task in a second simulation,** even if it had finished in the first one. If it had left a timer behind, such
//!   as that of a time limit that was not needed, Embassy still takes it for one that waits, and none of its timers wakes
//!   it again. The clock goes on, so nothing can tell that from a task that has nothing to do. For that, too, start the
//!   program twice.

use core::{
    cell::{Cell, RefCell},
    future::poll_fn,
    pin::{Pin, pin},
    task::Waker,
};
use std::{
    boxed::Box,
    eprintln,
    rc::Rc,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    thread,
    time::Instant as RealInstant,
};

use embassy_executor::{Executor, Spawner};
use embassy_time::{Duration, Instant, MockDriver};

use crate::opaque::opaque;

/// How long a step may take in real time before somebody has to hear of it.
const STANDSTILL: std::time::Duration = std::time::Duration::from_secs(5);

/// Something that changes as time passes, such as a robot in its surroundings.
pub trait World {
    /// Lets `time` pass. It is always the step that was given to [`Sim::new`].
    ///
    /// The clock still shows the beginning of the step.
    fn step(&mut self, time: Duration);
}

/// Nothing happens. For riders that only need time to pass, and for worlds that look at the clock by themselves.
impl World for () {
    fn step(&mut self, _: Duration) {}
}

/// A handle to a simulated world and its clock. Copies of it lead to the same world. See the
/// [module docs](self).
pub struct Sim<W> {
    world: Rc<RefCell<W>>,
    step: Duration,
}

opaque!([W] Sim<W> as "Sim", step);

impl<W> Clone for Sim<W> {
    fn clone(&self) -> Self {
        Self {
            world: self.world.clone(),
            step: self.step,
        }
    }
}

impl<W> Sim<W> {
    /// Does something with the world: looks at it, moves a motor, or pushes something over by hand.
    ///
    /// # Panics
    ///
    /// If it is called inside of itself or inside of [`World::step`].
    pub fn with<R>(&self, f: impl FnOnce(&mut W) -> R) -> R {
        f(&mut self.world.borrow_mut())
    }
}

impl<W: World + 'static> Sim<W> {
    /// A world that moves on in steps of `step`. Sets the clock of the whole program to 0.
    ///
    /// # Panics
    ///
    /// If `step` is 0.
    pub fn new(world: W, step: Duration) -> Self {
        assert!(step.as_ticks() > 0, "time has to pass");
        MockDriver::get().reset();
        Self {
            world: Rc::new(RefCell::new(world)),
            step,
        }
    }

    /// Tells a story, and returns how it ends. Time passes until then.
    ///
    /// `story` is what `main` is in a real program: it launches riders, waits, changes something, and looks at what
    /// has become of it. When it ends, all riders stop where they are.
    ///
    /// Each run keeps a little memory for good, because Embassy wants executors to live forever.
    ///
    /// # Panics
    ///
    /// If the story or a rider does, or if somebody else moves the clock, such as another simulation.
    pub fn run<F>(self, story: impl FnOnce(Spawner) -> F) -> F::Output
    where
        F: Future<Output: 'static> + 'static,
    {
        let end = Rc::new(RefCell::new(None));
        let waker = Rc::new(Cell::new(Waker::noop().clone()));
        let mut now = Instant::now();

        // No code of ours runs while riders keep the executor busy, so a thread looks after it.
        let steps = Arc::new(AtomicU64::new(0));
        let watch = {
            let steps = Arc::downgrade(&steps);
            thread::spawn(move || {
                let mut last = (0, RealInstant::now());
                while let Some(steps) = steps.upgrade() {
                    let steps = steps.load(Ordering::Relaxed);
                    if steps != last.0 {
                        last = (steps, RealInstant::now());
                    } else if last.1.elapsed() >= STANDSTILL {
                        complain();
                        return;
                    }
                    thread::park_timeout(STANDSTILL / 5);
                }
            })
        };

        let init = |spawner: Spawner| {
            let (story, end, waker) = (story(spawner), end.clone(), waker.clone());
            let story = tell(Box::pin(async move {
                let mut story = pin!(story);
                let ended = poll_fn(|cx| {
                    waker.set(cx.waker().clone());
                    story.as_mut().poll(cx)
                });
                *end.borrow_mut() = Some(ended.await);
            }));
            #[expect(clippy::expect_used, reason = "nobody runs that many at once")]
            spawner.spawn(story.expect("fewer simulations that have failed or still run"));
        };
        // The executor asks this whenever no rider has anything left to do. That is so only with its feature
        // `scheduler-priority`. Without it, some may still have to run at this instant.
        let next = || {
            if end.borrow().is_some() {
                return true;
            }
            assert!(
                Instant::now() == now,
                "somebody else moves the clock, such as another simulation in this program"
            );
            self.with(|world| world.step(self.step));
            MockDriver::get().advance(self.step);
            now += self.step;
            steps.fetch_add(1, Ordering::Relaxed);
            // If no timer has woken anybody, the executor would wait forever.
            waker.replace(Waker::noop().clone()).wake();
            false
        };
        Box::leak(Box::new(Executor::new())).run_until(init, next);
        drop(steps);
        watch.thread().unpark();

        let end = end.take();
        #[expect(clippy::expect_used, reason = "the executor only stops after the end")]
        end.expect("every story ends")
    }
}

fn complain() {
    let now = Instant::now().as_micros();
    eprintln!(
        "the simulated clock has stood still at {now} µs for {} s. Does a rider never wait, does the world take that long, or \
         do more tasks wait than `generic-queue-N` of `embassy-time` has room for? See \"What to look out for\" in `surf::sim`",
        STANDSTILL.as_secs()
    );
}

/// Embassy's tasks cannot be generic. There is room for some that have failed, as tests do.
#[embassy_executor::task(pool_size = 64)]
async fn tell(story: Pin<Box<dyn Future<Output = ()>>>) {
    story.await;
}
