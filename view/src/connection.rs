//! Where a stream comes from.

use std::{
    fs::File,
    io::{ErrorKind, Read, Write},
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

/// The second one is missing if messages cannot be sent there.
pub(crate) type Connection = (Box<dyn Read>, Option<Box<dyn Write>>);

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

    pub(crate) fn open(&self) -> anyhow::Result<Connection> {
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

/// Reads what is there, or nothing if that takes too long. `None` at the end.
pub(crate) fn read(from: &mut dyn Read, buffer: &mut [u8]) -> std::io::Result<Option<usize>> {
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
