//! A fan controller you can run on your computer: `cargo run` in this folder.
//!
//! On a chip, only `Thermometer`, `Fan` and the executor setup would change.

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Duration;
use surf::{
    Pass, Rider, Sample, Sink, launch,
    ops::{Crossing, RollingMean, Threshold},
    time::{Sampler, Sensor},
    wave::{Broadcast, Overflow},
};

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
        let noise = if self.reads.is_multiple_of(2) {
            0.8
        } else {
            -0.8
        };
        25.0 + 6.0 * (self.reads as f32 / 15.0).sin() + noise
    }
}

struct Fan;

impl Sink<Sample<Crossing>> for Fan {
    async fn put(&mut self, event: Sample<Crossing>) {
        let state = match event.value {
            Crossing::Rising => "ON",
            Crossing::Falling => "OFF",
        };
        println!("{:>6} ms  fan {state}", event.at.as_millis());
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
        decide = Rider::new(SMOOTH.rx().unwrap(), Threshold::new(24.0, 27.0), Fan,)
    );
    launch!(
        spawner,
        store = Rider::new(SMOOTH.rx().unwrap(), surf::ops::Decimate::new(10), Log,)
    );
}
