//! Plots what the fan controller measures, right in the terminal, and controls it with keys.
//!
//! `cargo run --bin plotter` in the `demo` folder, while the controller runs there.

use std::{net::TcpStream, time::Duration};

use anyhow::Context;
use fan_computer::{Action, Plot};
use fan_messages::FAN;
use ratatui::crossterm::event::{self, Event, KeyEventKind};
use surf::link::Client;

/// The controller must not start with a message that is older than this.
const LIMIT: Duration = Duration::from_secs(1);

fn main() -> anyhow::Result<()> {
    let mut plot = Plot::default();
    let device = Client::tcp("127.0.0.1:9870", &FAN);
    let mut device = device.context("start the controller first, with `cargo run`")?;
    let mut terminal = ratatui::init();
    let result = run(&mut terminal, &mut device, &mut plot);
    ratatui::restore();
    result
}

fn run(
    terminal: &mut ratatui::DefaultTerminal,
    device: &mut Client<TcpStream>,
    plot: &mut Plot,
) -> anyhow::Result<()> {
    let (mut limit, mut peak, mut stop) = (None, None, None);
    loop {
        // This waits a little, so the loop does not keep the computer busy.
        device.poll(|event| plot.hear(event))?;
        while event::poll(Duration::ZERO)? {
            let Event::Key(key) = event::read()? else {
                continue;
            };
            if key.kind == KeyEventKind::Release {
                continue;
            }
            match plot.key(key) {
                Some(Action::Quit) => return Ok(()),
                Some(Action::Limit(value)) => limit = Some(device.send(FAN.limit, &value, LIMIT)?),
                Some(Action::Peak) => peak = Some(device.send(FAN.peak, &(), LIMIT)?),
                Some(Action::Stop) => stop = Some(device.send(FAN.stop, &(), LIMIT)?),
                None => {}
            }
        }
        // Every answer has the type from the definition.
        if let Some(answer) = limit.and_then(|receipt| device.answer_to(receipt)) {
            plot.say(format!("limit: {answer}"));
        }
        if let Some(answer) = peak.and_then(|receipt| device.answer_to(receipt)) {
            plot.peak(&answer);
        }
        if let Some(answer) = stop.and_then(|receipt| device.answer_to(receipt)) {
            plot.say(format!("stop: {answer}"));
        }
        terminal.draw(|frame| plot.draw(frame))?;
    }
}
