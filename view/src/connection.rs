//! Where a stream comes from.

use std::{
    fs::File,
    io::{self, ErrorKind, Read, Write},
    net::TcpStream,
    path::PathBuf,
    time::Duration,
};

use anyhow::Context;

/// How often to look for something to send.
const TICK: Duration = Duration::from_millis(20);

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

    fn open(&self) -> anyhow::Result<Ends> {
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

/// The second one is missing if messages cannot be sent there.
type Ends = (Box<dyn Read>, Option<Box<dyn Write>>);

/// A connection that can be plugged in again, and that keeps a copy of what comes in.
#[derive(Default)]
pub(crate) struct Cable {
    ends: Option<Ends>,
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
        self.ends = Some(source.open()?);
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
        let (from, _) = self.ends.as_mut().ok_or(ErrorKind::NotConnected)?;
        let size = from.read(to)?;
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
        match &mut self.ends {
            Some((_, Some(to))) => to.write(bytes),
            Some((_, None)) => Err(io::Error::other("a file does not take messages")),
            None => Err(ErrorKind::NotConnected.into()),
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        match &mut self.ends {
            Some((_, Some(to))) => to.flush(),
            _ => Ok(()),
        }
    }
}
