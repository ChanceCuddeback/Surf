//! Shows what a device streams, live or from a file, and sends messages to it.

use std::{
    collections::HashMap,
    fs::File,
    io::{BufRead, ErrorKind, Read, Write},
    net::TcpStream,
    path::PathBuf,
    process::ExitCode,
    sync::mpsc::{Receiver as Lines, channel},
    thread::{self, sleep},
    time::{Duration, Instant},
};

use anyhow::{Context, bail};
use crabsurf_view::{Painter, RerunCanvas, Target, describe, describe_input, parse};
use surf::link::{Answer, Event, Receipt, Receiver, Remote};

const HELP: &str = "\
Shows what a crabsurf device streams, in the Rerun viewer, and sends messages to it.

Usage: crabsurf-view SOURCE [--save FILE.rrd] [--record FILE.surf]
       crabsurf-view SOURCE --send MESSAGE...

Sources:
  tcp:HOST:PORT        a network connection, for example tcp:127.0.0.1:9870
  serial:PORT[@BAUD]   a serial or USB port, for example serial:/dev/ttyACM0
  FILE                 a stream that was recorded with --record

Options:
  --save FILE.rrd      write a file for the Rerun viewer and do not open it
  --record FILE.surf   also keep the raw stream
  --send MESSAGE...    send these one after the other, then exit without opening the viewer.
                       It fails if one of them was not carried out
  --limit MS           the device must not start with a message after this time (1000)

Messages:
  The name of an input and a value, for example: gain 0.5
  Values are JSON. Words do not need quotes. While the viewer runs, type messages here. An
  empty line shows what the device takes.
";

/// How long to wait for a device to introduce itself.
const INTRODUCTION: Duration = Duration::from_secs(5);
/// How often to look for something to send.
const TICK: Duration = Duration::from_millis(20);

enum Source {
    Tcp(String),
    Serial(String, u32),
    File(PathBuf),
}

type Connection = (Box<dyn Read>, Option<Box<dyn Write>>);

impl Source {
    fn parse(text: &str) -> anyhow::Result<Self> {
        Ok(if let Some(address) = text.strip_prefix("tcp:") {
            Self::Tcp(address.trim_start_matches('/').to_owned())
        } else if let Some(port) = text.strip_prefix("serial:") {
            match port.rsplit_once('@') {
                Some((port, baud)) => {
                    let baud = baud.parse().context("the baud rate is not a number")?;
                    Self::Serial(port.to_owned(), baud)
                }
                None => Self::Serial(port.to_owned(), 115_200),
            }
        } else {
            Self::File(text.into())
        })
    }

    fn open(&self) -> anyhow::Result<Connection> {
        Ok(match self {
            Self::Tcp(address) => {
                let stream = TcpStream::connect(address)?;
                stream.set_read_timeout(Some(TICK))?;
                stream.set_nodelay(true)?;
                (Box::new(stream.try_clone()?), Some(Box::new(stream)))
            }
            Self::Serial(port, baud) => {
                let port = serialport::new(port, *baud).timeout(TICK).open()?;
                (Box::new(port.try_clone()?), Some(Box::new(port)))
            }
            Self::File(path) => (Box::new(File::open(path)?), None),
        })
    }
}

/// Messages on their way to the device.
struct Mail {
    remote: Remote,
    limit: Duration,
    sent: HashMap<Receipt, String>,
    /// Something was not carried out.
    failed: bool,
}

impl Mail {
    fn inputs(&self) -> String {
        let inputs = self.remote.inputs().map(describe_input);
        let inputs: Vec<_> = inputs.map(|input| format!("  {input}\n")).collect();
        if inputs.is_empty() {
            "the device takes no messages\n".into()
        } else {
            format!("the device takes:\n{}", inputs.concat())
        }
    }

    /// Sends a message such as `gain 0.5`.
    fn send(&mut self, line: &str) -> anyhow::Result<()> {
        let (name, value) = line.trim().split_once(' ').unwrap_or((line.trim(), ""));
        let Some(input) = self.remote.inputs().find(|input| input.name == name) else {
            bail!("there is no input {name}. {}", self.inputs().trim_end());
        };
        let bytes = parse(&input.schema, value)?;
        let now = Instant::now();
        let receipt = self.remote.send_bytes(name, bytes, self.limit, now)?;
        self.sent.insert(receipt, line.trim().into());
        Ok(())
    }

    /// Writes what is due, and prints the answers that have come in.
    fn exchange(&mut self, to: &mut dyn Write) -> std::io::Result<()> {
        let due = self.remote.due(Instant::now());
        if !due.is_empty() {
            to.write_all(&due)?;
            to.flush()?;
        }
        while let Some((receipt, answer)) = self.remote.answer() {
            let message = self.sent.remove(&receipt).unwrap_or_default();
            let result = match &answer {
                Answer::Done(reply) => reply.value().map(|value| describe(&value)),
                _ => {
                    self.failed = true;
                    None
                }
            };
            match result.filter(|result| !result.is_empty()) {
                Some(result) => println!("{message}: {result}"),
                None => println!("{message}: {answer}"),
            }
        }
        Ok(())
    }
}

fn main() -> anyhow::Result<ExitCode> {
    let mut source = None;
    let mut target = Target::Spawn;
    let mut record = None;
    let mut messages = vec![];
    let mut limit = Duration::from_secs(1);
    let mut args = std::env::args().skip(1).peekable();
    while let Some(arg) = args.next() {
        let mut value = || args.next().with_context(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "-h" | "--help" => {
                print!("{HELP}");
                return Ok(ExitCode::SUCCESS);
            }
            "--save" => target = Target::Save(value()?.into()),
            "--record" => {
                let path = value()?;
                let file = File::create(&path);
                record = Some(file.with_context(|| format!("could not write {path}"))?);
            }
            "--limit" => {
                let ms = value()?.parse().context("the limit is not a number")?;
                limit = Duration::from_millis(ms);
            }
            "--send" => {
                messages.push(value()?);
                while let Some(message) = args.next_if(|arg| !arg.starts_with("--")) {
                    messages.push(message);
                }
            }
            _ if arg.starts_with('-') || source.is_some() => bail!("what is {arg}?\n\n{HELP}"),
            _ => source = Some(Source::parse(&arg)?),
        }
    }
    let Some(source) = source else {
        bail!("no source given\n\n{HELP}");
    };
    let mail = Mail {
        remote: Remote::new(),
        limit,
        sent: HashMap::new(),
        failed: false,
    };
    if messages.is_empty() {
        show(&source, target, record, mail)?;
        Ok(ExitCode::SUCCESS)
    } else {
        send(&source, &messages, mail)
    }
}

/// Reads what is there, or nothing if that takes too long. `None` at the end.
fn read(from: &mut dyn Read, buffer: &mut [u8]) -> std::io::Result<Option<usize>> {
    match from.read(buffer) {
        Ok(0) => Ok(None),
        Ok(size) => Ok(Some(size)),
        Err(e)
            if matches!(
                e.kind(),
                ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted
            ) =>
        {
            Ok(Some(0))
        }
        Err(error) => Err(error),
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
