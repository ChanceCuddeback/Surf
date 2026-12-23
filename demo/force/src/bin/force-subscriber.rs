//! Shows what the force sensor measures: `cargo run --bin force-subscriber` in the `demo`
//! folder, while `force-sensor` runs there.

use std::{io::Read, net::TcpStream};

use anyhow::Context;
use force::FORCE;
use surf::link::Receiver;

fn main() -> anyhow::Result<()> {
    let sensor = TcpStream::connect("127.0.0.1:9871");
    let mut sensor = sensor.context("start `cargo run --bin force-sensor` first")?;
    let mut receiver = Receiver::new();
    let mut buffer = [0; 4_096];
    let mut readings = 0;
    loop {
        let size = sensor.read(&mut buffer)?;
        if size == 0 {
            anyhow::bail!("the sensor hung up");
        }
        receiver.feed(&buffer[..size], |event| {
            if let Some(force) = FORCE.newtons.read(&event) {
                readings += 1;
                // Ten lines per second are enough to read.
                if readings % 8 == 0 {
                    let bar = "#".repeat(force.value.max(0.0) as usize / 2);
                    println!("{:7.2} s {:6.1} N  {bar}", force.at, force.value);
                }
            }
            if let Some(warning) = FORCE.warnings.read(&event) {
                println!("{:7.2} s  WARNING: {}", warning.at, warning.value);
            }
        });
    }
}
