//! The firmware of a fan controller, which also runs on your computer.
//!
//! Start these in the `demo` folder, each in its own terminal:
//!
//! - `cargo run` for this one
//! - `cargo run --bin plotter` to see a plot, and to change settings with keys
//! - `cargo run --bin subscriber` for a small program to copy from
//!
//! What they say to each other is defined once, in `messages/src/lib.rs`.
//!
//! After 20 seconds the thermometer has a loose contact for a while. The checks on its rider
//! notice that and send a warning. After a minute it dies. Watch the fan go to its safe state,
//! which is not "off", while the rest keeps running.
//!
//! On a chip, only `Thermometer`, `Fan`, `Port`, the watchdog and the executor setup would
//! change.

use std::net::TcpListener;

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant};
use fan_messages::{FAN, Fault};
use surf::{
    Either, Merge, Pass, Ride, RideExt, Rider, Sample, Sink, Uncertain,
    codec::Heatshrink,
    halt::{Halt, SafeState},
    launch,
    link::{Commands, Link, Order, Setting, State},
    ops::{Decimate, RollingStats, Stats, map},
    port::Port,
    ride_fn,
    time::{Sampler, Sensor},
    watch::{Check, Checks, Warning},
    wave::{Broadcast, Overflow, Queue},
};

/// Where other programs find it.
const ADDRESS: &str = "127.0.0.1:9870";

static HALT: Halt<Fault, 1> = Halt::new();
static LINK: Link<8_192> = Link::new(1);

/// In degrees Celsius. The check keeps typing mistakes away from the fan.
static LIMIT: Setting<f32> = Setting::new(27.0).checked(|t| (15.0..=40.0).contains(t));
static PEAK: Commands<(), Option<f32>> = Commands::new();
static STOP: Commands<()> = Commands::new();

static ON: State<bool> = State::new(false);
static FAULT: State<Option<Fault>> = State::new(None);

static RAW: Broadcast<Sample<f32>, 8, 2> = Broadcast::new(Overflow::DropOldest);
static SMOOTH: Broadcast<Sample<Uncertain<f32>>, 8, 3> = Broadcast::new(Overflow::DropOldest);

static WARNINGS: Queue<Sample<Warning>, 16> = Queue::new(Overflow::DropOldest);

/// What to check on every reading. The temperature goes up and down on purpose, so there is no
/// normal state to compare it with.
const THERMOMETER: Checks<f32, 32> = Checks::new()
    .range(-40.0, 125.0)
    .jump(8.0)
    .interval(Duration::from_millis(200))
    .window::<32>()
    .spread(0.1, 8.0);

/// Pretends to be a sensor in a room that heats up and cools down.
struct Thermometer {
    reads: u32,
}

impl Sensor for Thermometer {
    type Value = f32;

    async fn read(&mut self) -> f32 {
        self.reads += 1;
        if self.reads > 1_200 {
            std::future::pending::<()>().await;
        }
        // A loose contact.
        if (400..460).contains(&self.reads) && self.reads.is_multiple_of(7) {
            return 0.0;
        }
        let noise = if self.reads.is_multiple_of(2) {
            0.8
        } else {
            -0.8
        };
        25.0 + 6.0 * (self.reads as f32 / 15.0).sin() + noise
    }
}

type Temperature = Sample<Uncertain<f32>>;

/// Decides for every temperature whether the fan runs, so that silence means something is wrong.
struct Thermostat {
    on: bool,
}

impl Ride<Temperature> for Thermostat {
    type Out = Sample<bool>;

    fn ride(&mut self, temperature: Temperature) -> Option<Sample<bool>> {
        // Not an input of its own through `Merge`. A change of the limit would then look like
        // a sign of life from the thermometer.
        let limit = LIMIT.get().value;
        // Between the two limits it stays as it is.
        self.on = match temperature.value.value {
            t if t >= limit => true,
            t if t <= limit - 3.0 => false,
            _ => self.on,
        };
        Some(temperature.map(|_| self.on))
    }
}

struct Fan;

impl Fan {
    fn switch(on: bool) {
        // This would set a pin.
        let now = Instant::now();
        let state = if on { "ON" } else { "OFF" };
        println!("{:>6} ms  fan {state}", now.as_millis());
        ON.set(on);
    }
}

impl Sink<Sample<bool>> for Fan {
    async fn put(&mut self, on: Sample<bool>) {
        if on.value != ON.get().value {
            Self::switch(on.value);
        }
    }
}

impl SafeState for Fan {
    async fn make_safe(&mut self) {
        // Nobody knows how hot it is now, so cool as much as possible.
        Self::switch(true);
    }
}

/// Remembers the highest temperature until someone asks for it.
struct Peak(Option<f32>);

type AskForPeak = Sample<Order<(), Option<f32>>>;

impl Sink<Either<Temperature, AskForPeak>> for Peak {
    async fn put(&mut self, input: Either<Temperature, AskForPeak>) {
        match input {
            Either::First(temperature) => {
                let new = temperature.value.value;
                self.0 = Some(self.0.map_or(new, |peak| peak.max(new)));
            }
            Either::Second(ask) => {
                ask.value.answer(self.0.take());
            }
        }
    }
}

struct Log;

impl Sink<Temperature> for Log {
    async fn put(&mut self, s: Temperature) {
        println!("{:>6} ms  {:.1} C", s.at.as_millis(), s.value.value);
    }
}

impl Sink<Sample<Warning>> for Log {
    async fn put(&mut self, warning: Sample<Warning>) {
        println!("{:>6} ms  {}", warning.at.as_millis(), warning.value);
    }
}

/// Most warnings are for people. This one means that the fan cannot trust the temperature any more.
fn distrust(warning: Sample<Warning>) -> Option<Fault> {
    let Warning { check, active, .. } = warning.value;
    (active && check == Check::Range).then_some(Fault::Nonsense)
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let thermometer = Thermometer { reads: 0 };

    launch!(spawner, acquire[thermometer: Thermometer] = Rider::new(
        Sampler::every(Duration::from_millis(50), thermometer),
        Pass,
        (RAW.tx(), LINK.tx(FAN.temperature)),
    )
    .watched(
        "thermometer",
        // The decision comes first. In a queue, other warnings could push out the one that matters.
        (
            ride_fn(distrust).put_into(&HALT),
            (WARNINGS.tx(), LINK.tx(FAN.warnings)),
        ),
        THERMOMETER,
    ));
    launch!(spawner, warn = Rider::new(WARNINGS.rx(), Pass, Log));
    launch!(
        spawner,
        filter = Rider::new(
            RAW.rx(),
            RollingStats::<f32, 8>::new().then(map(|stats: Stats<f32>| Uncertain {
                value: stats.mean,
                // The scatter of the readings, not of their mean, to be careful.
                sigma: stats.variance.sqrt(),
            })),
            (SMOOTH.tx(), LINK.tx(FAN.smooth).with(Heatshrink)),
        )
    );
    launch!(
        spawner,
        cool = Rider::new(SMOOTH.rx(), Thermostat { on: false }, Fan)
            .guarded_by(&HALT)
            .trip_if_idle(Duration::from_millis(500), Fault::NoTemperature)
    );
    launch!(
        spawner,
        store = Rider::new(SMOOTH.rx(), Decimate::new(10), Log)
    );
    launch!(
        spawner,
        peak = Rider::new(
            Merge::new(SMOOTH.rx(), LINK.rx(FAN.peak, &PEAK)),
            Pass,
            Peak(None)
        )
    );
    launch!(
        spawner,
        stop = Rider::new(
            LINK.rx(FAN.stop, &STOP),
            ride_fn(|stop: Sample<Order<()>>| {
                // This means that the request has arrived. The fan reports itself.
                stop.value.answer(());
                Some(Fault::Requested)
            }),
            &HALT
        )
    );
    launch!(
        spawner,
        report = Rider::new(
            &HALT,
            map(|fault: Fault| {
                println!("           FAULT: {fault:?}");
                Some(fault)
            }),
            &FAULT
        )
    );
    // The link tells every program what these are, and when they change.
    LINK.show(FAN.on, &ON);
    LINK.show(FAN.fault, &FAULT);
    LINK.rx(FAN.limit, &LIMIT);
    spawner.spawn(stream().unwrap());

    // On a chip, the closure would feed the hardware watchdog.
    let every = Duration::from_millis(100);
    let not_safe = HALT.supervise(every, every, Fault::RiderStuck, || {}).await;
    panic!("{not_safe}, so a chip would reset now");
}

#[embassy_executor::task]
async fn stream() {
    match TcpListener::bind(ADDRESS).and_then(Port::listen) {
        Ok(port) => {
            println!("streaming to {ADDRESS}");
            // On a chip, this would be in a loop, because cables get unplugged.
            let (to, from) = port.split();
            LINK.connect(to, from).await;
        }
        Err(error) => {
            eprintln!("not streaming, because {ADDRESS} is not available: {error}");
        }
    }
}
