//! A fan controller you can run on your computer: `cargo run` in this folder.
//!
//! After a few seconds the thermometer dies. Watch the fan go to its safe state, which is
//! not "off", while the rest keeps running.
//!
//! It also streams everything to port 9870. To see it live, start this in the `view` folder:
//! `cargo run -- tcp:127.0.0.1:9870`. There you can type messages to the fan controller:
//!
//! - `fan_on_above 30` changes the temperature at which the fan starts.
//! - `peak` asks for the highest temperature so far and forgets it.
//! - `stop` puts everything into its safe state. Nothing can undo that but a restart.
//!
//! On a chip, only `Thermometer`, `Fan`, `Port`, the watchdog and the executor setup would
//! change.

mod port;

use embassy_executor::Spawner;
use embassy_futures::select::select;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Raw;
use embassy_time::{Duration, Instant};
use postcard_schema::Schema;
use serde::Serialize;
use surf::{
    Either, Merge, Pass, RideExt, Rider, Sample, Sink, Uncertain,
    codec::{Heatshrink, Plain},
    halt::{Halt, SafeState},
    launch,
    link::{Commands, Link, LinkTx, Order, Setting},
    ops::{Decimate, RollingStats, Stats},
    ride_fn,
    time::{Sampler, Sensor},
    wave::{Broadcast, Overflow},
};

use crate::port::{Ear, Port};

#[derive(Clone, Copy, Debug, Serialize, Schema)]
enum Fault {
    Requested,
    NoTemperature,
    RiderStuck,
}

static HALT: Halt<Raw, Fault, 1> = Halt::new();
static LINK: Link<Raw, 8_192> = Link::new(1);

/// In degrees Celsius. The check keeps typing mistakes away from the fan.
static FAN_ON_ABOVE: Setting<Raw, f32> = Setting::checked(|t| (15.0..=40.0).contains(t));
static PEAK: Commands<Raw, (), Option<f32>> = Commands::new();
static STOP: Commands<Raw, ()> = Commands::new();

static RAW: Broadcast<Raw, Sample<f32>, 8, 2> = Broadcast::new();
static SMOOTH: Broadcast<Raw, Sample<Uncertain<f32>>, 8, 3> = Broadcast::new();

/// Sends to a channel of the link.
type Tx<T, C = Plain> = LinkTx<'static, T, C, Raw, 8_192, 512, 16>;

/// Pretends to be a sensor in a room that heats up and cools down.
struct Thermometer {
    reads: u32,
}

impl Sensor for Thermometer {
    type Value = f32;

    async fn read(&mut self) -> f32 {
        self.reads += 1;
        if self.reads > 200 {
            std::future::pending::<()>().await;
        }
        let noise = if self.reads.is_multiple_of(2) {
            0.8
        } else {
            -0.8
        };
        25.0 + 6.0 * (self.reads as f32 / 15.0).sin() + noise
    }
}

struct Fan {
    on: bool,
    link: Tx<bool>,
}

impl Fan {
    fn switch(&mut self, on: bool) {
        self.on = on;
        let now = Instant::now();
        self.link.send(&Sample::new(now, on));
        let state = if on { "ON" } else { "OFF" };
        println!("{:>6} ms  fan {state}", now.as_millis());
    }
}

/// Gets every temperature, so that silence means something is wrong.
impl Sink<Sample<Uncertain<f32>>> for Fan {
    async fn put(&mut self, temperature: Sample<Uncertain<f32>>) {
        let limit = FAN_ON_ABOVE.get().map_or(27.0, |limit| limit.value);
        // Between the two limits it stays as it is.
        let on = match temperature.value.value {
            t if t >= limit => true,
            t if t <= limit - 3.0 => false,
            _ => self.on,
        };
        if on != self.on {
            self.switch(on);
        }
    }
}

impl SafeState for Fan {
    async fn make_safe(&mut self) {
        // Nobody knows how hot it is now, so cool as much as possible.
        self.switch(true);
    }
}

/// Remembers the highest temperature until someone asks for it.
struct Peak(Option<f32>);

type Temperature = Sample<Uncertain<f32>>;

impl Sink<Either<Temperature, Sample<Order<(), Option<f32>>>>> for Peak {
    async fn put(&mut self, input: Either<Temperature, Sample<Order<(), Option<f32>>>>) {
        match input {
            Either::First(temperature) => {
                let new = temperature.value.value;
                self.0 = Some(self.0.map_or(new, |peak| peak.max(new)));
            }
            Either::Second(order) => {
                order.value.answer(self.0.take());
            }
        }
    }
}

struct Log;

impl Sink<Sample<Uncertain<f32>>> for Log {
    async fn put(&mut self, s: Sample<Uncertain<f32>>) {
        println!("{:>6} ms  {:.1} C", s.at.as_millis(), s.value.value);
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let thermometer = Thermometer { reads: 0 };

    launch!(spawner, acquire[thermometer: Thermometer] = Rider::new(
        Sampler::every(Duration::from_millis(50), thermometer),
        Pass,
        (RAW.tx(Overflow::DropOldest).unwrap(), LINK.tx("temperature")),
    ));
    launch!(
        spawner,
        filter = Rider::new(
            RAW.rx().unwrap(),
            RollingStats::<f32, 8>::new().then(ride_fn(|s: Sample<Stats<f32>>| {
                // The scatter of the readings, not of their mean, to be careful.
                Some(s.map(|stats| Uncertain {
                    value: stats.mean,
                    sigma: stats.variance.sqrt(),
                }))
            })),
            (
                SMOOTH.tx(Overflow::DropOldest).unwrap(),
                LINK.tx("smooth").with(Heatshrink)
            ),
        )
    );
    launch!(
        spawner,
        cool = Rider::new(
            SMOOTH.rx().unwrap(),
            Pass,
            Fan {
                on: false,
                link: LINK.tx("fan")
            }
        )
        .guarded_by(&HALT)
        .within(Duration::from_millis(500), Fault::NoTemperature)
    );
    launch!(
        spawner,
        store = Rider::new(SMOOTH.rx().unwrap(), Decimate::new(10), Log)
    );
    launch!(
        spawner,
        peak = Rider::new(
            Merge::new(SMOOTH.rx().unwrap(), LINK.rx("peak", &PEAK)),
            Pass,
            Peak(None)
        )
    );
    LINK.rx("fan_on_above", &FAN_ON_ABOVE);
    spawner.spawn(stop(LINK.rx("stop", &STOP)).unwrap());
    spawner.spawn(report(LINK.tx("fault")).unwrap());
    spawner.spawn(stream(Port::open("127.0.0.1:9870")).unwrap());

    // On a chip, the closure would feed the hardware watchdog.
    let every = Duration::from_millis(100);
    let not_safe = HALT.supervise(every, every, Fault::RiderStuck, || {}).await;
    panic!("{not_safe}, so a chip would reset now");
}

#[embassy_executor::task]
async fn report(link: Tx<Fault>) {
    let fault = HALT.tripped().await;
    link.send(&Sample::new(Instant::now(), fault));
    println!("           FAULT: {fault:?}");
}

#[embassy_executor::task]
async fn stop(stop: &'static Commands<Raw, ()>) {
    // The answer means that the request has arrived. The fan reports itself.
    stop.serve(async |()| {
        HALT.trip(Fault::Requested);
    })
    .await;
}

#[embassy_executor::task]
async fn stream(ends: (Port, Ear)) {
    let (mut port, mut ear) = ends;
    select(LINK.run(&mut port), LINK.listen(&mut ear, &mut [0; 128])).await;
}
