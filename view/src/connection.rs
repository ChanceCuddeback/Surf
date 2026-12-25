//! Where a stream comes from.

use std::{
    fs::File,
    io::{self, ErrorKind, Read, Write},
    path::PathBuf,
};

use anyhow::Context;
use surf::port;

/// Where the stream comes from.
pub(crate) enum Source {
    Tcp(String),
    Serial(String, u32),
    File(PathBuf),
}

impl Source {
    pub(crate) fn parse(text: &str) -> anyhow::Result<Self> {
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

    fn open(&self) -> io::Result<End> {
        Ok(match self {
            Self::Tcp(address) => End::Device(Box::new(port::tcp(address)?)),
            Self::Serial(path, baud) => End::Device(Box::new(port::serial(path, *baud)?)),
            Self::File(path) => End::File(File::open(path)?),
        })
    }
}

trait Device: Read + Write {}

impl<T: Read + Write> Device for T {}

/// What is at the other end.
enum End {
    Device(Box<dyn Device>),
    File(File),
}

/// A connection that can be plugged in again, and that keeps a copy of what comes in.
#[derive(Default)]
pub(crate) struct Cable {
    end: Option<End>,
    record: Option<File>,
    /// Why the copy could not be written. This should end the program.
    failed: Option<io::Error>,
}

impl Cable {
    pub(crate) fn new(record: Option<File>) -> Self {
        Self {
            record,
            ..Self::default()
        }
    }

    pub(crate) fn plug(&mut self, source: &Source) -> anyhow::Result<()> {
        self.end = Some(source.open()?);
        Ok(())
    }

    /// Reports whether the copy is complete so far.
    pub(crate) fn recorded(&mut self) -> anyhow::Result<()> {
        match self.failed.take() {
            Some(error) => Err(error).context("cannot record"),
            None => Ok(()),
        }
    }
}

impl Read for Cable {
    fn read(&mut self, to: &mut [u8]) -> io::Result<usize> {
        let size = match &mut self.end {
            Some(End::Device(device)) => device.read(to)?,
            Some(End::File(file)) => file.read(to)?,
            None => return Err(ErrorKind::NotConnected.into()),
        };
        if let Some(file) = &mut self.record
            && let Err(error) = file.write_all(&to[..size])
        {
            self.failed = Some(error);
        }
        Ok(size)
    }
}

impl Write for Cable {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        match &mut self.end {
            Some(End::Device(device)) => device.write(bytes),
            Some(End::File(_)) => Err(io::Error::other("a file does not take messages")),
            None => Err(ErrorKind::NotConnected.into()),
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        match &mut self.end {
            Some(End::Device(device)) => device.flush(),
            _ => Ok(()),
        }
    }
}
