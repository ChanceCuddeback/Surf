//! A fan controller you can run on your computer: `cargo run` in this folder.
//!
//! After a few seconds the thermometer dies. Watch the fan go to its safe state, which is
//! not "off", while the rest keeps running.
//!
//! It also streams everything to port 9870. To see it live, start this in the `view` folder:
//! `cargo run -- tcp:127.0.0.1:9870`.
//!
//! On a chip, only `Thermometer`, `Fan`, `Port`, the watchdog and the executor setup would
//! change.

mod port;

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Raw;
use embassy_time::{Duration, Instant};
use postcard_schema::Schema;
use serde::Serialize;
use surf::{
    Pass, RideExt, Rider, Sample, Sink, Uncertain,
    codec::{Heatshrink, Plain},
    halt::{Halt, SafeState},
    launch,
    link::{Link, LinkTx},
    ops::{Decimate, RollingStats, Stats},
    ride_fn,
    time::{Sampler, Sensor},
    wave::{Broadcast, Overflow},
};

use crate::port::Port;

#[derive(Clone, Copy, Debug, Serialize, Schema)]
enum Fault {
    NoTemperature,
    RiderStuck,
}

static HALT: Halt<Raw, Fault, 1> = Halt::new();
static LINK: Link<Raw, 8_192> = Link::new(1);

static RAW: Broadcast<Raw, Sample<f32>, 8, 2> = Broadcast::new();
static SMOOTH: Broadcast<Raw, Sample<Uncertain<f32>>, 8, 2> = Broadcast::new();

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
        // Between the two limits it stays as it is.
        let on = match temperature.value.value {
            t if t >= 27.0 => true,
            t if t <= 24.0 => false,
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
async fn stream(mut port: Port) {
    LINK.run(&mut port).await;
}
