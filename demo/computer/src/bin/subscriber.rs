//! Listens to the fan controller, and asks it something from time to time.
//!
//! `cargo run --bin subscriber` in the `demo` folder, while the controller runs there.

use std::time::{Duration, Instant};

use anyhow::Context;
use fan_messages::FAN;
use surf::link::{Answer, Client};

fn main() -> anyhow::Result<()> {
    let device = Client::tcp("127.0.0.1:9870", &FAN);
    let mut device = device.context("start the controller first, with `cargo run`")?;
    println!("connected");

    let mut next = Instant::now();
    let mut asked = None;
    let mut shown = 0.0;
    loop {
        device.poll(|event| {
            // Each of these knows its type, and ignores everything else.
            if let Some(smooth) = FAN.smooth.read(event)
                && smooth.at - shown >= 1.0
            {
                shown = smooth.at;
                let (value, sigma) = (smooth.value.value, smooth.value.sigma);
                println!("{:7.2} s  {value:.1} C, give or take {sigma:.1}", smooth.at);
            }
            // These come when they change, and once after connecting.
            if let Some(fan) = FAN.on.read(event) {
                let state = if fan.value { "runs" } else { "rests" };
                println!("{:7.2} s  the fan {state}", fan.at);
            }
            if let Some(warning) = FAN.warnings.read(event) {
                println!("{:7.2} s  {}", warning.at, warning.value);
            }
            if let Some(limit) = FAN.limit.read(event) {
                println!(
                    "{:7.2} s  the fan starts above {:.1} C",
                    limit.at, limit.value
                );
            }
            if let Some(fault) = FAN.fault.read(event)
                && let Some(cause) = fault.value
            {
                println!("{:7.2} s  FAULT: {cause:?}", fault.at);
            }
        })?;

        if next <= Instant::now() {
            next += Duration::from_secs(5);
            asked = Some(device.send(FAN.peak, &(), Duration::from_secs(1))?);
        }
        if let Some(answer) = asked.and_then(|asked| device.answer_to(asked)) {
            match answer {
                Answer::Done(Some(peak)) => println!("           highest so far: {peak:.1} C"),
                Answer::Done(None) => println!("           nothing measured since"),
                other => println!("           no peak: {other}"),
            }
        }
    }
}
