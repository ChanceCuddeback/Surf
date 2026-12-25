//! A force sensor: `cargo run --bin force-sensor` in the `demo` folder.
//!
//! It reads a load cell, turns the raw counts into newtons and streams them. The load cell is
//! simulated. On a chip, only `LoadCell` and `Port` would change.

use std::net::TcpListener;

use embassy_executor::Spawner;
use embassy_time::Duration;
use force::FORCE;
use surf::{
    Rider, launch,
    link::Link,
    ops::map,
    port::Port,
    stress::Rng,
    time::{Sampler, Sensor},
    watch::Checks,
};

/// Where the subscriber finds it.
const ADDRESS: &str = "127.0.0.1:9871";

static LINK: Link<8_192> = Link::new(1);

/// From a calibration: what the load cell shows without a load, and for every newton.
const ZERO: i32 = 84_000;
const PER_NEWTON: f32 = 8_000.0;

/// The load cell can take 100 N. It never reads much below zero unless it is wired wrong.
const CHECKS: Checks<f32> = Checks::new()
    .range(-2.0, 100.0)
    .interval(Duration::from_millis(50));

/// Pretends that someone presses on a load cell every 3 seconds, and much too hard the fifth
/// time.
struct LoadCell {
    reads: u32,
    noise: Rng,
}

impl Sensor for LoadCell {
    type Value = i32;

    async fn read(&mut self) -> i32 {
        let (press, moment) = (self.reads / 240, self.reads % 240);
        self.reads += 1;
        let strength = if press == 4 { 130.0 } else { 30.0 };
        // Half of the time it rests.
        let newtons = strength
            * (moment as f32 / 120.0 * std::f32::consts::PI)
                .sin()
                .max(0.0);
        let noise = 400.0 * self.noise.normal() as f32;
        ZERO + (newtons * PER_NEWTON + noise) as i32
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let cell = LoadCell {
        reads: 0,
        noise: Rng::new(1),
    };
    launch!(spawner, measure[cell: LoadCell] = Rider::new(
        Sampler::every(Duration::from_micros(12_500), cell),
        map(|counts| (counts - ZERO) as f32 / PER_NEWTON),
        LINK.tx(FORCE.newtons),
    )
    .watched("force", LINK.tx(FORCE.warnings), CHECKS));

    println!("Listen to it with `cargo run --bin force-subscriber`.");
    match TcpListener::bind(ADDRESS).and_then(Port::listen) {
        Ok(port) => {
            println!("streaming to {ADDRESS}");
            LINK.run(port.split().0).await;
        }
        Err(error) => {
            eprintln!("not streaming, because {ADDRESS} is not available: {error}");
        }
    }
}
