use std::{
    io::{ErrorKind, Read, Write},
    net::TcpStream,
    time::{Duration, Instant},
};

use anyhow::{Context, bail};
use surf::{
    def::{Input, Messages},
    link::{Event, Receiver, Remote},
};

/// How long the device may take to describe itself.
const INTRODUCTION: Duration = Duration::from_secs(5);

/// A connection to the device. For a serial port, only the type of `port` would change.
#[derive(Debug)]
pub struct Device {
    port: TcpStream,
    receiver: Receiver,
    /// Sends messages and keeps the answers.
    pub remote: Remote,
    buffer: Vec<u8>,
    /// What arrived while connecting. The first [`poll`](Self::poll) hands it over.
    early: Vec<u8>,
}

impl Device {
    /// Connects, and makes sure that the device has the same definitions as this program.
    ///
    /// Nothing gets lost: what the device sends meanwhile comes with the first
    /// [`poll`](Self::poll).
    ///
    /// # Errors
    ///
    /// If there is no device, if it says nothing, or if its definitions are different.
    pub fn connect(address: &str, messages: &impl Messages) -> anyhow::Result<Self> {
        let port = TcpStream::connect(address);
        let port = port.with_context(|| {
            format!("nothing at {address}. Start the controller with `cargo run` in `demo`")
        })?;
        port.set_read_timeout(Some(Duration::from_millis(10)))?;
        port.set_nodelay(true)?;
        let mut device = Self {
            port,
            receiver: Receiver::new(),
            remote: Remote::new(),
            buffer: vec![0; 16 * 1024],
            early: vec![],
        };
        let mut receiver = Receiver::new();
        let start = Instant::now();
        loop {
            let size = device.read()?;
            let now = Instant::now();
            let bytes = &device.buffer[..size];
            receiver.feed(bytes, |event| device.remote.hear(&event, now));
            device.early.extend(bytes);
            match device.remote.check(messages) {
                Some(differences) if differences.is_empty() => return Ok(device),
                Some(differences) => {
                    let list: Vec<_> = differences.iter().map(|d| format!("\n  {d}")).collect();
                    bail!(
                        "the device has another version of the messages:{}",
                        list.concat()
                    );
                }
                None if start.elapsed() > INTRODUCTION => bail!("the device says nothing"),
                None => {}
            }
        }
    }

    /// Hands what has arrived to `each` and sends what is due. Waits up to 10 ms.
    ///
    /// # Errors
    ///
    /// If the connection is gone.
    pub fn poll(&mut self, mut each: impl FnMut(&Event<'_>)) -> anyhow::Result<()> {
        // The remote has heard these already.
        let early = std::mem::take(&mut self.early);
        self.receiver.feed(&early, |event| each(&event));

        let size = self.read()?;
        let now = Instant::now();
        self.receiver.feed(&self.buffer[..size], |event| {
            self.remote.hear(&event, now);
            each(&event);
        });
        self.port.write_all(&self.remote.due(now))?;
        Ok(())
    }

    fn read(&mut self) -> anyhow::Result<usize> {
        match self.port.read(&mut self.buffer) {
            Ok(0) => bail!("the device hung up"),
            Ok(size) => Ok(size),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => Ok(0),
            Err(error) => Err(error.into()),
        }
    }

    /// Sends a message that the device has to start with within a second.
    ///
    /// # Errors
    ///
    /// If the device does not take it.
    pub fn send<D: Input>(
        &mut self,
        to: D,
        value: &D::Value,
    ) -> anyhow::Result<surf::link::Receipt<D::Answer>>
    where
        D::Value: surf::serde::Serialize,
    {
        let limit = Duration::from_secs(1);
        Ok(self.remote.send(to, value, limit, Instant::now())?)
    }
}
