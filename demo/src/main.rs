//! A fan controller you can run on your computer: `cargo run` in this folder.
//!
//! After a few seconds the thermometer dies. Watch the fan go to its safe state, which is
//! not "off", while the rest keeps running.
//!
//! On a chip, only `Thermometer`, `Fan`, the watchdog and the executor setup would change.

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Duration;
use surf::{
    Pass, Rider, Sample, Sink,
    halt::{Halt, SafeState},
    launch,
    ops::{Decimate, RollingMean},
    time::{Sampler, Sensor},
    wave::{Broadcast, Overflow},
};

#[derive(Clone, Debug)]
enum Fault {
    NoTemperature,
    RiderStuck,
}

static HALT: Halt<CriticalSectionRawMutex, Fault, 1> = Halt::new();

type Celsius = Broadcast<CriticalSectionRawMutex, Sample<f32>, 8, 2>;

static RAW: Celsius = Broadcast::new();
static SMOOTH: Celsius = Broadcast::new();

/// Pretends to be a sensor in a room that heats up and cools down.
struct Thermometer {
    reads: u32,
}

impl Sensor for Thermometer {
    type Value = f32;

    async fn read(&mut self) -> f32 {
        self.reads += 1;
        if self.reads > 80 {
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
}

/// Gets every temperature, so that silence means something is wrong.
impl Sink<Sample<f32>> for Fan {
    async fn put(&mut self, temperature: Sample<f32>) {
        // Between the two limits it stays as it is.
        let on = match temperature.value {
            t if t >= 27.0 => true,
            t if t <= 24.0 => false,
            _ => self.on,
        };
        if on != self.on {
            self.on = on;
            let state = if on { "ON" } else { "OFF" };
            println!("{:>6} ms  fan {state}", temperature.at.as_millis());
        }
    }
}

impl SafeState for Fan {
    async fn make_safe(&mut self) {
        // Nobody knows how hot it is now, so cool as much as possible.
        println!("           fan ON for safety");
    }
}

struct Log;

impl Sink<Sample<f32>> for Log {
    async fn put(&mut self, s: Sample<f32>) {
        println!("{:>6} ms  {:.1} C", s.at.as_millis(), s.value);
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let thermometer = Thermometer { reads: 0 };

    launch!(spawner, acquire[thermometer: Thermometer] = Rider::new(
        Sampler::every(Duration::from_millis(50), thermometer),
        Pass,
        RAW.tx(Overflow::DropOldest).unwrap(),
    ));
    launch!(
        spawner,
        filter = Rider::new(
            RAW.rx().unwrap(),
            RollingMean::<f32, 8>::new(),
            SMOOTH.tx(Overflow::DropOldest).unwrap(),
        )
    );
    launch!(
        spawner,
        cool = Rider::new(SMOOTH.rx().unwrap(), Pass, Fan { on: false })
            .guarded_by(&HALT)
            .within(Duration::from_millis(500), Fault::NoTemperature)
    );
    launch!(
        spawner,
        store = Rider::new(SMOOTH.rx().unwrap(), Decimate::new(10), Log)
    );
    spawner.spawn(report().unwrap());

    // On a chip, the closure would feed the hardware watchdog.
    let every = Duration::from_millis(100);
    let not_safe = HALT.supervise(every, every, Fault::RiderStuck, || {}).await;
    panic!("{not_safe}, so a chip would reset now");
}

#[embassy_executor::task]
async fn report() {
    println!("           FAULT: {:?}", HALT.tripped().await);
}
