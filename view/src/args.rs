//! What the program was asked to do.

use std::{fs::File, time::Duration};

use anyhow::{Context, bail};
use crabsurf_view::Target;

use crate::connection::Source;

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

/// The arguments of the program.
pub(crate) struct Args {
    pub(crate) source: Source,
    pub(crate) target: Target,
    pub(crate) record: Option<File>,
    /// Messages to send before leaving. The viewer opens if there are none.
    pub(crate) messages: Vec<String>,
    pub(crate) limit: Duration,
}

impl Args {
    /// `None` if it was only asked for help, which is then printed.
    pub(crate) fn parse(args: impl Iterator<Item = String>) -> anyhow::Result<Option<Self>> {
        let mut source = None;
        let mut target = Target::Spawn;
        let mut record = None;
        let mut messages = vec![];
        let mut limit = Duration::from_secs(1);
        let mut args = args.peekable();
        while let Some(arg) = args.next() {
            let mut value = || args.next().with_context(|| format!("{arg} needs a value"));
            match arg.as_str() {
                "-h" | "--help" => {
                    print!("{HELP}");
                    return Ok(None);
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
        Ok(Some(Self {
            source,
            target,
            record,
            messages,
            limit,
        }))
    }
}
