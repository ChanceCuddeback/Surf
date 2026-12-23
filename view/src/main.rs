//! Shows what a device streams, live or from a file.

use std::{
    fs::File,
    io::{ErrorKind, Read, Write},
    net::TcpStream,
    path::PathBuf,
    thread::sleep,
    time::Duration,
};

use anyhow::{Context, bail};
use crabsurf_view::{Painter, RerunCanvas, Target};
use surf::link::Receiver;

const HELP: &str = "\
Shows what a crabsurf device streams, in the Rerun viewer.

Usage: crabsurf-view SOURCE [--save FILE.rrd] [--record FILE.surf]

Sources:
  tcp:HOST:PORT        a network connection, for example tcp:127.0.0.1:9870
  serial:PORT[@BAUD]   a serial or USB port, for example serial:/dev/ttyACM0
  FILE                 a stream that was recorded with --record

Options:
  --save FILE.rrd      write a file for the Rerun viewer and do not open it
  --record FILE.surf   also keep the raw stream
";

enum Source {
    Tcp(String),
    Serial(String, u32),
    File(PathBuf),
}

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

    fn open(&self) -> anyhow::Result<Box<dyn Read>> {
        Ok(match self {
            Self::Tcp(address) => Box::new(TcpStream::connect(address)?),
            Self::Serial(port, baud) => {
                let port = serialport::new(port, *baud).timeout(Duration::from_secs(1));
                Box::new(port.open()?)
            }
            Self::File(path) => Box::new(File::open(path)?),
        })
    }
}

fn main() -> anyhow::Result<()> {
    let mut source = None;
    let mut target = Target::Spawn;
    let mut record = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut value = || args.next().with_context(|| format!("{arg} needs a file"));
        match arg.as_str() {
            "-h" | "--help" => {
                print!("{HELP}");
                return Ok(());
            }
            "--save" => target = Target::Save(value()?.into()),
            "--record" => {
                let path = value()?;
                let file = File::create(&path);
                record = Some(file.with_context(|| format!("could not write {path}"))?);
            }
            _ if arg.starts_with('-') || source.is_some() => bail!("what is {arg}?\n\n{HELP}"),
            _ => source = Some(Source::parse(&arg)?),
        }
    }
    let Some(source) = source else {
        bail!("no source given\n\n{HELP}");
    };
    show(&source, target, record)
}

fn show(source: &Source, target: Target, mut record: Option<File>) -> anyhow::Result<()> {
    if let Source::File(path) = source
        && !path.exists()
    {
        bail!("there is no file {}", path.display());
    }
    let mut painter = Painter::new(RerunCanvas::new("crabsurf", target)?);
    let mut receiver = Receiver::new();
    let mut buffer = vec![0; 64 * 1024];
    let mut waiting = false;
    loop {
        // Devices come and go, so keep trying.
        let mut input = match source.open() {
            Ok(input) => input,
            Err(error) => {
                if !waiting {
                    eprintln!("waiting for the device ({error})");
                    waiting = true;
                }
                sleep(Duration::from_secs(1));
                continue;
            }
        };
        eprintln!("connected");
        waiting = false;
        loop {
            match input.read(&mut buffer) {
                Ok(0) => break,
                Ok(size) => {
                    if let Some(file) = &mut record {
                        file.write_all(&buffer[..size])?;
                    }
                    receiver.feed(&buffer[..size], |event| painter.event(&event));
                }
                Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::Interrupted) => {}
                Err(error) => {
                    eprintln!("the connection broke ({error})");
                    break;
                }
            }
        }
        if matches!(source, Source::File(_)) {
            return painter.finish().flush();
        }
        sleep(Duration::from_secs(1));
    }
}
