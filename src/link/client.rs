//! A connection to a device, for programs on a computer.

use std::{
    fmt::Write as _,
    io::{self, ErrorKind, Read, Write},
    net::{TcpStream, ToSocketAddrs},
    string::String,
    time::{Duration, Instant},
    vec,
    vec::Vec,
};

use serde::{Serialize, de::DeserializeOwned};

use super::{Answer, Difference, Event, Receipt, Receiver, Remote, SendError};
use crate::{
    codec::Codec,
    def::{self, Messages},
};

/// How long a device may take to describe itself.
const INTRODUCTION: Duration = Duration::from_secs(5);
/// How long one read may take.
const TICK: Duration = Duration::from_millis(20);
const CHUNK: usize = 16 * 1024;

/// Talks to a device: hears what it sends, and sends messages to it.
///
/// ```no_run
/// # use std::time::Duration;
/// # use surf::link::Client;
/// surf::messages! {
///     pub PUMP: Pump {
///         temperature: Stream<f32>,
///         gain: Setting<f32>,
///     }
/// }
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut pump = Client::tcp("127.0.0.1:9870", &PUMP)?;
/// let receipt = pump.send(PUMP.gain, &0.5, Duration::from_secs(1))?;
/// loop {
///     pump.poll(|event| {
///         if let Some(reading) = PUMP.temperature.read(event) {
///             println!("{:.2} s: {:.1} C", reading.at, reading.value);
///         }
///     })?;
///     if let Some(answer) = pump.answer_to(receipt) {
///         println!("gain: {answer}");
///     }
/// }
/// # }
/// ```
///
/// # Other connections
///
/// `P` can be anything that reads and writes, such as a serial port. Its reads have to give up
/// after about 20 ms if nothing arrives. Without such a timeout, messages to the device wait until
/// it says something. If reads do not wait at all, [`poll`](Self::poll) returns at once, and your
/// loop has to pause by itself.
///
/// If you cannot use `Read` and `Write`, for example in an async program, use [`Receiver`] and
/// [`Remote`], which do no input or output.
#[derive(Debug)]
pub struct Client<P> {
    port: P,
    receiver: Receiver,
    remote: Remote,
    buffer: Vec<u8>,
    /// What arrived while connecting. The first `poll` hands it over.
    early: Vec<u8>,
}

/// Why a [`Client`] could not do what it was asked for.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ClientError {
    /// The connection does not work.
    #[error("the connection failed")]
    Port(#[from] io::Error),
    /// The device did not describe itself within 5 seconds.
    #[error("the device says nothing")]
    Silent,
    /// The device and this program define messages differently.
    #[error("the device has another version of the messages:{}", list(.0))]
    Different(Vec<Difference>),
    /// The message cannot be sent.
    #[error(transparent)]
    Send(#[from] SendError),
}

fn list(differences: &[Difference]) -> String {
    differences.iter().fold(String::new(), |mut text, one| {
        let _ = write!(text, "\n  {one}");
        text
    })
}

impl Client<TcpStream> {
    /// Connects over a network, and otherwise does the same as [`connect`](Self::connect).
    ///
    /// # Errors
    ///
    /// [`ClientError`], if there is no connection or if the definitions are different.
    pub fn tcp(address: impl ToSocketAddrs, messages: &impl Messages) -> Result<Self, ClientError> {
        let port = TcpStream::connect(address)?;
        port.set_read_timeout(Some(TICK))?;
        // Small messages should not wait for more.
        port.set_nodelay(true)?;
        Self::connect(port, messages)
    }
}

impl<P: Read + Write> Client<P> {
    /// Makes sure that the device has the same definitions as this program. This takes up to a
    /// second, or 5 seconds if the device says nothing.
    ///
    /// Nothing gets lost: what the device sends meanwhile comes with the first
    /// [`poll`](Self::poll).
    ///
    /// # Errors
    ///
    /// [`ClientError`], if the connection fails or if the definitions are different.
    pub fn connect(port: P, messages: &impl Messages) -> Result<Self, ClientError> {
        Self::introduced(port, messages, INTRODUCTION)
    }

    /// For programs without definitions, which work with any device. The device describes itself
    /// within a second.
    #[must_use]
    pub fn new(port: P) -> Self {
        Self {
            port,
            receiver: Receiver::new(),
            remote: Remote::new(),
            buffer: vec![0; CHUNK],
            early: Vec::new(),
        }
    }

    fn introduced(port: P, messages: &impl Messages, limit: Duration) -> Result<Self, ClientError> {
        let mut client = Self::new(port);
        // Not the one for `poll`, which should report everything from the beginning.
        let mut receiver = Receiver::new();
        let start = Instant::now();
        loop {
            let size = client.read()?;
            let bytes = &client.buffer[..size];
            let now = Instant::now();
            receiver.feed(bytes, |event| client.remote.hear(&event, now));
            client.early.extend(bytes);
            match client.remote.check(messages) {
                Some(differences) if differences.is_empty() => return Ok(client),
                Some(differences) => return Err(ClientError::Different(differences)),
                None if start.elapsed() > limit => return Err(ClientError::Silent),
                None => {}
            }
        }
    }

    /// Hands what has arrived to `each`, and sends what is due. Call it all the time, in a loop.
    /// It waits until something arrives, but not longer than one read of the port takes.
    ///
    /// # Errors
    ///
    /// If the connection is gone. The kind is `UnexpectedEof` if the other side has closed it.
    /// To go on, replace the port. See [`port_mut`](Self::port_mut).
    pub fn poll(&mut self, mut each: impl FnMut(&Event<'_>)) -> io::Result<()> {
        // The remote has heard these already.
        let early = core::mem::take(&mut self.early);
        self.receiver.feed(&early, |event| each(&event));

        self.write()?;
        let size = self.read()?;
        let now = Instant::now();
        self.receiver.feed(&self.buffer[..size], |event| {
            self.remote.hear(&event, now);
            each(&event);
        });
        self.write()
    }

    fn read(&mut self) -> io::Result<usize> {
        match self.port.read(&mut self.buffer) {
            Ok(0) => Err(io::Error::new(
                ErrorKind::UnexpectedEof,
                "the device hung up",
            )),
            Err(error)
                if matches!(
                    error.kind(),
                    ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted
                ) =>
            {
                Ok(0)
            }
            result => result,
        }
    }

    fn write(&mut self) -> io::Result<()> {
        let due = self.remote.due(Instant::now());
        if due.is_empty() {
            return Ok(());
        }
        self.port.write_all(&due)?;
        self.port.flush()
    }

    /// Sends a message, and waits until it is known what became of it. `each` gets what the
    /// device sends meanwhile.
    ///
    /// The device must not start with it after `limit`, which can be up to 10 seconds. The answer
    /// can take longer, if the device works on it for longer.
    ///
    /// # Errors
    ///
    /// [`ClientError`], if the message cannot be sent or if the connection breaks. In the second
    /// case, it is not known whether the message was carried out.
    pub fn ask<D: def::ToDevice>(
        &mut self,
        to: D,
        value: &D::Value,
        limit: Duration,
        mut each: impl FnMut(&Event<'_>),
    ) -> Result<Answer<D::Answer>, ClientError>
    where
        D::Value: Serialize,
        D::Answer: DeserializeOwned,
    {
        let receipt = self.send(to, value, limit)?;
        loop {
            self.poll(&mut each)?;
            if let Some(answer) = self.answer_to(receipt) {
                return Ok(answer);
            }
        }
    }
}

impl<P> Client<P> {
    /// Adds a codec of your own, for channels that use it. Do this before the first
    /// [`poll`](Self::poll).
    #[must_use]
    pub fn with_codec(mut self, codec: impl Codec + Send + 'static) -> Self {
        self.receiver = self.receiver.with(codec);
        self
    }

    /// Sends a message with the next [`poll`](Self::poll). See [`Remote::send`].
    ///
    /// # Errors
    ///
    /// [`SendError`], if the device has no such input or defines it differently, or if `limit` is
    /// more than 10 seconds. Then nothing is sent.
    pub fn send<D: def::ToDevice>(
        &mut self,
        to: D,
        value: &D::Value,
        limit: Duration,
    ) -> Result<Receipt<D::Answer>, SendError>
    where
        D::Value: Serialize,
    {
        self.remote.send(to, value, limit, Instant::now())
    }

    /// The answer to this message, if it has come in. It is given only once.
    pub fn answer_to<R: DeserializeOwned>(&mut self, receipt: Receipt<R>) -> Option<Answer<R>> {
        self.remote.answer_to(receipt)
    }

    /// What is known about the inputs of the device and about messages to it.
    pub const fn remote(&self) -> &Remote {
        &self.remote
    }

    /// For messages whose types are not known to this program.
    pub const fn remote_mut(&mut self) -> &mut Remote {
        &mut self.remote
    }

    /// The connection itself.
    ///
    /// If it is gone, put a new one in its place: `*client.port_mut() = port`. Everything that is
    /// known about the device stays, and messages without an answer are sent again. If the device
    /// has restarted meanwhile, that is noticed.
    pub const fn port_mut(&mut self) -> &mut P {
        &mut self.port
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    crate::messages! {
        PUMP: Pump { gain: Setting<f32> }
    }

    /// Nobody is there.
    #[derive(Debug)]
    struct Silence;

    impl Read for Silence {
        fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
            Err(ErrorKind::TimedOut.into())
        }
    }

    impl Write for Silence {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> {
            panic!("there is nothing to say");
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn a_silent_device_is_given_up() {
        let start = Instant::now();
        let limit = Duration::from_millis(30);
        let result = Client::introduced(Silence, &PUMP, limit);
        assert!(matches!(result, Err(ClientError::Silent)));
        assert!(start.elapsed() > limit);
    }
}
