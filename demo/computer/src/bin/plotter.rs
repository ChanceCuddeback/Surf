//! Plots what the fan controller measures, right in the terminal, and controls it with keys.
//!
//! `cargo run --bin plotter` in the `demo` folder, while the controller runs there.

use fan_computer::{Action, Device, Plot};
use fan_messages::FAN;
use ratatui::crossterm::event::{self, Event, KeyEventKind};
use std::time::Duration;

fn main() -> anyhow::Result<()> {
    let mut plot = Plot::default();
    let mut device = Device::connect("127.0.0.1:9870", &FAN, |event| plot.hear(event))?;
    let mut terminal = ratatui::init();
    let result = run(&mut terminal, &mut device, &mut plot);
    ratatui::restore();
    result
}

fn run(
    terminal: &mut ratatui::DefaultTerminal,
    device: &mut Device,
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
                Some(Action::Limit(value)) => limit = Some(device.send(FAN.fan_on_above, &value)?),
                Some(Action::Peak) => peak = Some(device.send(FAN.peak, &())?),
                Some(Action::Stop) => stop = Some(device.send(FAN.stop, &())?),
                None => {}
            }
        }
        // Every answer has the type from the definition.
        let remote = &mut device.remote;
        if let Some(answer) = limit.and_then(|receipt| remote.answer_to(receipt)) {
            plot.say(format!("limit: {answer}"));
        }
        if let Some(answer) = peak.and_then(|receipt| remote.answer_to(receipt)) {
            plot.peak(&answer);
        }
        if let Some(answer) = stop.and_then(|receipt| remote.answer_to(receipt)) {
            plot.say(format!("stop: {answer}"));
        }
        terminal.draw(|frame| plot.draw(frame))?;
    }
}
