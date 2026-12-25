//! Riders in simulated time.
#![cfg(feature = "sim")]

use std::{
    cell::RefCell,
    env,
    io::{BufRead as _, BufReader},
    panic::{AssertUnwindSafe, catch_unwind},
    process::{self, Command, Stdio},
    rc::Rc,
    sync::{Mutex, MutexGuard, PoisonError},
    thread,
};

use embassy_futures::join::join3;
use embassy_time::{Duration, Instant, MockDriver, Timer};
use surf::{
    Pass, Rider, Sample, Sink, Source as _,
    halt::{Halt, SafeState},
    launch,
    ops::map,
    sim::{Sim, World},
    stress::Rng,
    time::{Sampler, Sensor},
    wave::{Broadcast, Overflow, Queue},
};

/// There is one clock.
static CLOCK: Mutex<()> = Mutex::new(());

fn alone() -> MutexGuard<'static, ()> {
    CLOCK.lock().unwrap_or_else(PoisonError::into_inner)
}

const fn ms(ms: u64) -> Duration {
    Duration::from_millis(ms)
}

/// Something that a motor moves along a line. It counts in whole numbers, so that nothing is rounded.
#[derive(Debug, Default)]
struct Slider {
    /// In µm.
    place: i64,
    /// In µm per ms.
    speed: i64,
    /// When the motor got something to do, and what.
    commands: Vec<(Instant, i64)>,
    /// In ms.
    age: u64,
}

impl World for Slider {
    fn step(&mut self, time: Duration) {
        // The clock still shows the beginning of the step.
        assert_eq!(Instant::now().as_millis(), self.age);
        self.age += time.as_millis();
        self.place += self.speed * time.as_millis() as i64;
    }
}

struct Ruler(Sim<Slider>);

impl Sensor for Ruler {
    type Value = i64;

    async fn read(&mut self) -> i64 {
        self.0.with(|slider| slider.place)
    }
}

struct Motor {
    slider: Sim<Slider>,
    delay: Duration,
}

impl Motor {
    fn set(&self, speed: i64) {
        self.slider.with(|slider| {
            slider.speed = speed;
            slider.commands.push((Instant::now(), speed));
        });
    }
}

impl Sink<Sample<i64>> for Motor {
    async fn put(&mut self, speed: Sample<i64>) {
        Timer::after(self.delay).await;
        self.set(speed.value);
    }
}

impl SafeState for Motor {
    async fn make_safe(&mut self) {
        self.set(0);
    }
}

type Seen<T> = Rc<RefCell<Vec<T>>>;

struct Note<T>(Seen<T>);

impl<T> Sink<T> for Note<T> {
    async fn put(&mut self, item: T) {
        self.0.borrow_mut().push(item);
    }
}

#[test]
fn a_reading_shows_the_world_at_its_timestamp() {
    let _alone = alone();
    let start = Slider {
        speed: 3,
        ..Slider::default()
    };
    let sim = Sim::new(start, ms(1));
    let (ruler, seen) = (Ruler(sim.clone()), Seen::default());
    let note = Note(seen.clone());
    let end = sim.run(async move |spawner| {
        launch!(spawner, look[ruler: Ruler, note: Note<Sample<i64>>] =
            Rider::new(Sampler::every(ms(7), ruler), Pass, note));
        Timer::after_secs(1).await;
        Instant::now()
    });
    assert_eq!(end, Instant::from_secs(1));
    let expected = (1..=142).map(|i| Sample::new(Instant::from_millis(7 * i), 21 * i as i64));
    assert_eq!(*seen.borrow(), expected.collect::<Vec<_>>());
}

#[test]
fn a_command_takes_effect_after_the_delay() {
    let _alone = alone();
    for delay in [0, 4] {
        let sim = Sim::new(Slider::default(), ms(1));
        let slider = sim.clone();
        let (ruler, motor) = (
            Ruler(sim.clone()),
            Motor {
                slider: sim.clone(),
                delay: ms(delay),
            },
        );
        let (place, commands) = sim.run(async move |_| {
            // Full speed until it has gone 100 µm, as far as it knows.
            let logic = map(|place| if place < 100 { 5 } else { 0 });
            let rider = Rider::new(Sampler::every(ms(10), ruler), logic, motor);
            embassy_futures::select::select(rider.run(), Timer::after_millis(105)).await;
            slider.with(|slider| (slider.place, slider.commands.clone()))
        });
        // On at 10 ms. It has gone 100 µm by the reading at 30 ms, but only 80 µm if it started late.
        let off = if delay == 0 { 30 } else { 40 };
        let at = |at| Instant::from_millis(at + delay);
        assert_eq!(commands[0], (at(10), 5));
        let first_off = commands.iter().find(|(_, speed)| *speed == 0);
        assert_eq!(first_off, Some(&(at(off), 0)));
        assert_eq!(place, 5 * (off as i64 - 10));
        assert_eq!(commands.len(), 10);
    }
}

type Line = Queue<u32, 4>;
static LINES: [Line; 5] = [const { Line::new(Overflow::Block) }; 5];

/// However many riders pass something on, that takes no time.
#[test]
fn time_waits_until_every_rider_is_done() {
    let _alone = alone();
    let arrived = Sim::new((), ms(1)).run(async move |spawner| {
        // The last one first, and the others in between, so that the order of the tasks does not help.
        launch!(spawner, d = Rider::new(LINES[3].rx(), Pass, LINES[4].tx()));
        launch!(spawner, b = Rider::new(LINES[1].rx(), Pass, LINES[2].tx()));
        launch!(spawner, c = Rider::new(LINES[2].rx(), Pass, LINES[3].tx()));
        launch!(spawner, a = Rider::new(LINES[0].rx(), Pass, LINES[1].tx()));
        let (mut first, mut last) = (LINES[0].tx(), LINES[4].rx());
        let mut arrived = vec![];
        for i in 0..3 {
            Timer::after_millis(5).await;
            first.put(i).await;
            arrived.push((last.next().await, Instant::now().as_millis()));
        }
        arrived
    });
    assert_eq!(arrived, [(0, 5), (1, 10), (2, 15)]);
}

/// Three riders with noise, long enough for thousands of chances to differ.
fn noisy() -> (i64, Vec<Sample<i64>>) {
    let sim = Sim::new(Slider::default(), ms(1));
    let slider = sim.clone();
    let seen = Seen::default();
    let note = Note(seen.clone());
    let place = sim.run(async move |_| {
        let readings = Broadcast::<Sample<i64>, 4, 2>::new(Overflow::DropOldest);
        let mut noise = Rng::new(1);
        let motor = Motor {
            slider: slider.clone(),
            delay: ms(2),
        };
        let riders = join3(
            Rider::new(
                Sampler::every(ms(5), Ruler(slider.clone())),
                map(|place: i64| place + (30.0 * noise.normal()) as i64),
                readings.tx(),
            )
            .run(),
            Rider::new(readings.rx(), map(|place: i64| -place / 20 + 1), motor).run(),
            Rider::new(readings.rx(), Pass, note).run(),
        );
        embassy_futures::select::select(riders, Timer::after_secs(20)).await;
        slider.with(|slider| slider.place)
    });
    (place, seen.take())
}

#[test]
fn two_runs_are_the_same() {
    let _alone = alone();
    let (place, readings) = noisy();
    assert_eq!(readings.len(), 4_000);
    assert_eq!(noisy(), (place, readings));
}

/// A chip that still computes a command must not switch the motor on after somebody has switched it off.
#[test]
fn a_command_on_its_way_does_not_survive_a_halt() {
    static HALT: Halt<(), 1> = Halt::new();
    let _alone = alone();
    let sim = Sim::new(Slider::default(), ms(1));
    let slider = sim.clone();
    let (ruler, motor) = (
        Ruler(sim.clone()),
        Motor {
            slider: sim.clone(),
            delay: ms(5),
        },
    );
    let commands = sim.run(async move |spawner| {
        launch!(spawner, go[ruler: Ruler, motor: Motor] =
            Rider::new(Sampler::every(ms(10), ruler), map(|_| 1), motor).guarded_by(&HALT));
        Timer::after_millis(32).await;
        HALT.trip(());
        Timer::after_millis(100).await;
        slider.with(|slider| slider.commands.clone())
    });
    let expected = [(15, 1), (25, 1), (32, 0)];
    let expected = expected.map(|(at, speed)| (Instant::from_millis(at), speed));
    assert_eq!(commands, expected);
}

#[embassy_executor::task(pool_size = 100)]
async fn tick() {
    loop {
        Timer::after_millis(10).await;
    }
}

/// More timers than the queue in `Cargo.toml` has room for. That never ends, so another program does it.
#[test]
fn a_clock_that_stands_still_is_reported() {
    const STUCK: &str = "SURF_STUCK";
    const NAME: &str = "a_clock_that_stands_still_is_reported";
    if env::var_os(STUCK).is_some() {
        thread::spawn(|| {
            thread::sleep(std::time::Duration::from_secs(30));
            process::exit(1);
        });
        return Sim::new((), ms(1)).run(async |spawner| {
            for _ in 0..100 {
                spawner.spawn(tick().unwrap());
            }
            Timer::after_secs(1).await;
        });
    }
    let mut program = Command::new(env::current_exe().unwrap())
        .args(["--exact", NAME, "--nocapture"])
        .env(STUCK, "1")
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // This ends with the program, if it does not get stuck.
    let mut lines = BufReader::new(program.stderr.take().unwrap()).lines();
    let message = lines.find_map(|line| line.ok().filter(|line| line.contains("stood still")));
    program.kill().unwrap();
    program.wait().unwrap();
    assert!(message.unwrap().contains("generic-queue-N"));
}

#[test]
fn two_simulations_at_once_are_noticed() {
    let _alone = alone();
    let result = catch_unwind(AssertUnwindSafe(|| {
        Sim::new((), ms(1)).run(async |_| {
            Timer::after_millis(5).await;
            MockDriver::get().advance(ms(1));
            Timer::after_millis(5).await;
        });
    }));
    let message = *result.unwrap_err().downcast::<&str>().unwrap();
    assert!(message.contains("somebody else"), "{message}");
}
