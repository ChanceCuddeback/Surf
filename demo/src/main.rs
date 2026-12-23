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

use embassy_executor::Spawner;
use embassy_futures::select::select;
use embassy_time::{Duration, Instant, Timer};
use fan_messages::{FAN, FAN_ON_ABOVE, Fault};
use port::{Ear, Port};
use surf::{
    Either, Merge, Pass, Ride, RideExt, Rider, Sample, Sink, Uncertain,
    codec::Heatshrink,
    halt::{Halt, SafeState},
    launch,
    link::{Commands, Link, LinkTx, Order, Setting},
    ops::{Decimate, RollingStats, Stats, map},
    ride_fn,
    time::{Sampler, Sensor},
    watch::{Check, Checks, Warning},
    wave::{Broadcast, Overflow, Queue},
};

static HALT: Halt<Fault, 1> = Halt::new();
static LINK: Link<8_192> = Link::new(1);

/// In degrees Celsius. The check keeps typing mistakes away from the fan.
static LIMIT: Setting<f32> = Setting::checked(|t| (15.0..=40.0).contains(t));
static PEAK: Commands<(), Option<f32>> = Commands::new();
static STOP: Commands<()> = Commands::new();

static RAW: Broadcast<Sample<f32>, 8, 2> = Broadcast::new(Overflow::DropOldest);
static SMOOTH: Broadcast<Sample<Uncertain<f32>>, 8, 3> = Broadcast::new(Overflow::DropOldest);

static WARNINGS: Queue<Sample<Warning>, 16> = Queue::new(Overflow::DropOldest);

/// What to check on every reading. The temperature goes up and down on purpose, so there is no
/// normal state to compare it with.
const THERMOMETER: Checks<f32, 32> = Checks::new()
    .range(-40.0, 125.0)
    .jump(8.0)
    .gap(Duration::from_millis(200))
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

/// What the fan should do, and from which temperature on it runs.
#[derive(Clone, Copy)]
struct Decision {
    on: bool,
    limit: f32,
}

/// Decides for every temperature, so that silence means something is wrong.
struct Thermostat {
    on: bool,
}

impl Ride<Temperature> for Thermostat {
    type Out = Sample<Decision>;

    fn ride(&mut self, temperature: Temperature) -> Option<Sample<Decision>> {
        // Not an input of its own through `Merge`. A change of the limit would then look like
        // a sign of life from the thermometer.
        let limit = LIMIT.get().map_or(FAN_ON_ABOVE, |limit| limit.value);
        // Between the two limits it stays as it is.
        self.on = match temperature.value.value {
            t if t >= limit => true,
            t if t <= limit - 3.0 => false,
            _ => self.on,
        };
        Some(temperature.map(|_| Decision { on: self.on, limit }))
    }
}

struct Fan {
    on: bool,
    /// Tell the computer what counts right now, whoever has changed it.
    state: LinkTx<'static, bool>,
    limit: LinkTx<'static, f32>,
}

impl Fan {
    fn switch(&mut self, on: bool) {
        self.on = on;
        let now = Instant::now();
        let state = if on { "ON" } else { "OFF" };
        println!("{:>6} ms  fan {state}", now.as_millis());
    }
}

impl Sink<Sample<Decision>> for Fan {
    async fn put(&mut self, decision: Sample<Decision>) {
        if decision.value.on != self.on {
            self.switch(decision.value.on);
        }
        // Even if nothing has changed, because someone may have just started to listen.
        self.state.send(&decision.map(|d| d.on));
        self.limit.send(&decision.map(|d| d.limit));
    }
}

impl SafeState for Fan {
    async fn make_safe(&mut self) {
        // Nobody knows how hot it is now, so cool as much as possible.
        self.switch(true);
        self.state.send(&Sample::new(Instant::now(), true));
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

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let thermometer = Thermometer { reads: 0 };

    launch!(spawner, acquire[thermometer: Thermometer] = Rider::new(
        Sampler::every(Duration::from_millis(50), thermometer),
        Pass,
        (RAW.tx(), LINK.tx(FAN.temperature)),
    )
    .watched("thermometer", (WARNINGS.tx(), LINK.tx(FAN.warnings)), THERMOMETER));
    launch!(
        spawner,
        warn = Rider::new(
            WARNINGS.rx(),
            ride_fn(|warning: Sample<Warning>| {
                println!("{:>6} ms  {}", warning.at.as_millis(), warning.value);
                // Most warnings are for people. This one means that the fan cannot trust the
                // temperature any more.
                let Warning { check, active, .. } = warning.value;
                (active && check == Check::Range).then_some(Fault::Nonsense)
            }),
            &HALT,
        )
    );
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
        cool = Rider::new(
            SMOOTH.rx(),
            Thermostat { on: false },
            Fan {
                on: false,
                state: LINK.tx(FAN.on),
                limit: LINK.tx(FAN.limit)
            }
        )
        .guarded_by(&HALT)
        .within(Duration::from_millis(500), Fault::NoTemperature)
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
    // The thermostat looks at it whenever it needs it.
    LINK.rx(FAN.fan_on_above, &LIMIT);
    spawner.spawn(report(LINK.tx(FAN.fault)).unwrap());
    spawner.spawn(stream(Port::open("127.0.0.1:9870")).unwrap());

    // On a chip, the closure would feed the hardware watchdog.
    let every = Duration::from_millis(100);
    let not_safe = HALT.supervise(every, every, Fault::RiderStuck, || {}).await;
    panic!("{not_safe}, so a chip would reset now");
}

#[embassy_executor::task]
async fn report(link: LinkTx<'static, Fault>) {
    let fault = HALT.tripped().await;
    link.send(&Sample::new(Instant::now(), fault));
    println!("           FAULT: {fault:?}");
    loop {
        // For those who start to listen later.
        Timer::after(Duration::from_secs(1)).await;
        link.send(&Sample::new(Instant::now(), fault));
    }
}

#[embassy_executor::task]
async fn stream(ends: (Port, Ear)) {
    let (mut port, mut ear) = ends;
    select(LINK.run(&mut port), LINK.listen(&mut ear, &mut [0; 128])).await;
}
