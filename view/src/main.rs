//! Shows what a device streams, live or from a file, and sends messages to it.

mod args;
mod connection;
mod mail;

use std::{
    fs::File,
    io::{BufRead, ErrorKind},
    process::ExitCode,
    sync::mpsc::{Receiver as Lines, channel},
    thread::{self, sleep},
    time::{Duration, Instant},
};

use anyhow::bail;
use crabsurf_view::{Painter, RerunCanvas, Target, describe_input};
use surf::link::{Client, Event};

use crate::{
    args::Args,
    connection::{Cable, Source},
    mail::{Mail, inputs},
};

/// How long to wait for a device to introduce itself.
const INTRODUCTION: Duration = Duration::from_secs(5);

fn main() -> anyhow::Result<ExitCode> {
    let Some(args) = Args::parse(std::env::args().skip(1))? else {
        return Ok(ExitCode::SUCCESS);
    };
    let mail = Mail::new(args.limit);
    if args.messages.is_empty() {
        show(&args.source, args.target, args.record, mail)?;
        Ok(ExitCode::SUCCESS)
    } else {
        send(&args.source, &args.messages, mail)
    }
}

/// Sends messages one after the other and waits for the answers.
fn send(source: &Source, messages: &[String], mut mail: Mail) -> anyhow::Result<ExitCode> {
    if matches!(source, Source::File(_)) {
        bail!("a file does not take messages");
    }
    let mut cable = Cable::default();
    cable.plug(source)?;
    let mut device = Client::new(cable);
    let start = Instant::now();
    for message in messages {
        let name = message.split_whitespace().next().unwrap_or_default();
        let mut sent = false;
        while !sent || device.remote().is_waiting() {
            device.poll(|_| {})?;
            let known = device.remote().inputs().any(|input| input.name == name);
            if !sent && (known || start.elapsed() > INTRODUCTION) {
                mail.send(message, device.remote_mut())?;
                sent = true;
            }
            mail.answers(device.remote_mut());
        }
        // The next one may depend on this one.
        if mail.failed {
            return Ok(ExitCode::FAILURE);
        }
    }
    Ok(ExitCode::SUCCESS)
}

/// Lines that someone types.
fn typed() -> Lines<String> {
    let (tx, rx) = channel();
    thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });
    rx
}

fn show(
    source: &Source,
    target: Target,
    record: Option<File>,
    mut mail: Mail,
) -> anyhow::Result<()> {
    if let Source::File(path) = source
        && !path.exists()
    {
        bail!("there is no file {}", path.display());
    }
    let mut painter = Painter::new(RerunCanvas::new("crabsurf", target)?);
    // One for all connections, so that it notices whether the device has restarted.
    let mut device = Client::new(Cable::new(record));
    let mut waiting = false;
    let lines = typed();
    loop {
        // Devices come and go, so keep trying.
        if let Err(error) = device.port_mut().plug(source) {
            if !waiting {
                eprintln!("waiting for the device ({error})");
                waiting = true;
            }
            sleep(Duration::from_secs(1));
            for line in lines.try_iter().filter(|line| !line.trim().is_empty()) {
                eprintln!("{line}: not sent, because the device is not connected");
            }
            continue;
        }
        eprintln!("connected");
        waiting = false;
        loop {
            let result = device.poll(|event| {
                if let Event::Accepts(input) = event {
                    eprintln!("the device takes {}", describe_input(input));
                }
                painter.event(event);
            });
            device.port_mut().recorded()?;
            match result {
                Err(error) if error.kind() == ErrorKind::UnexpectedEof => break,
                Err(error) => {
                    eprintln!("the connection broke ({error})");
                    break;
                }
                Ok(()) => {}
            }
            if matches!(source, Source::File(_)) {
                continue;
            }
            for line in lines.try_iter() {
                if line.trim().is_empty() {
                    eprint!("{}", inputs(device.remote()));
                } else if let Err(error) = mail.send(&line, device.remote_mut()) {
                    eprintln!("{error:#}");
                }
            }
            mail.answers(device.remote_mut());
        }
        if matches!(source, Source::File(_)) {
            return painter.finish().flush();
        }
        sleep(Duration::from_secs(1));
    }
}
