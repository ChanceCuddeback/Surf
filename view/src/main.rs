//! Shows what a device streams, live or from a file, and sends messages to it.

mod args;
mod connection;
mod mail;

use std::{
    fs::File,
    io::{BufRead, Write},
    process::ExitCode,
    sync::mpsc::{Receiver as Lines, channel},
    thread::{self, sleep},
    time::{Duration, Instant},
};

use anyhow::bail;
use crabsurf_view::{Painter, RerunCanvas, Target, describe_input};
use surf::link::{Event, Receiver};

use crate::{
    args::Args,
    connection::{Source, read},
    mail::Mail,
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
    let (mut from, Some(mut to)) = source.open()? else {
        bail!("a file does not take messages");
    };
    let mut receiver = Receiver::new();
    let mut buffer = vec![0; 64 * 1024];
    let start = Instant::now();
    for message in messages {
        let name = message.split_whitespace().next().unwrap_or_default();
        let mut sent = false;
        while !sent || mail.remote.is_waiting() {
            let Some(size) = read(&mut *from, &mut buffer)? else {
                bail!("the device hung up");
            };
            let now = Instant::now();
            receiver.feed(&buffer[..size], |event| mail.remote.hear(&event, now));
            let known = mail.remote.inputs().any(|input| input.name == name);
            if !sent && (known || start.elapsed() > INTRODUCTION) {
                mail.send(message)?;
                sent = true;
            }
            mail.exchange(&mut to)?;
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
    mut record: Option<File>,
    mut mail: Mail,
) -> anyhow::Result<()> {
    if let Source::File(path) = source
        && !path.exists()
    {
        bail!("there is no file {}", path.display());
    }
    let mut painter = Painter::new(RerunCanvas::new("crabsurf", target)?);
    let mut receiver = Receiver::new();
    let mut buffer = vec![0; 64 * 1024];
    let mut waiting = false;
    let lines = typed();
    loop {
        // Devices come and go, so keep trying.
        let (mut from, mut to) = match source.open() {
            Ok(connection) => connection,
            Err(error) => {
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
        };
        eprintln!("connected");
        waiting = false;
        loop {
            let size = match read(&mut *from, &mut buffer) {
                Ok(Some(size)) => size,
                Ok(None) => break,
                Err(error) => {
                    eprintln!("the connection broke ({error})");
                    break;
                }
            };
            if let Some(file) = &mut record {
                file.write_all(&buffer[..size])?;
            }
            let now = Instant::now();
            receiver.feed(&buffer[..size], |event| {
                if let Event::Accepts(input) = &event {
                    eprintln!("the device takes {}", describe_input(input));
                }
                mail.remote.hear(&event, now);
                painter.event(&event);
            });
            let Some(to) = &mut to else { continue };
            for line in lines.try_iter() {
                if line.trim().is_empty() {
                    eprint!("{}", mail.inputs());
                } else if let Err(error) = mail.send(&line) {
                    eprintln!("{error:#}");
                }
            }
            if let Err(error) = mail.exchange(to) {
                eprintln!("the connection broke ({error})");
                break;
            }
        }
        if matches!(source, Source::File(_)) {
            return painter.finish().flush();
        }
        sleep(Duration::from_secs(1));
    }
}
