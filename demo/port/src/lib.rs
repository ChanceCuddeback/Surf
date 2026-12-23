//! Stands in for the USB or serial port of a chip: whoever connects gets what is sent from then on, and can
//! send something back.

use std::{
    convert::Infallible,
    io::{Read as _, Write as _},
    net::{TcpListener, TcpStream},
    sync::mpsc::{Receiver, SyncSender, TryRecvError, sync_channel},
    thread,
    time::Duration,
};

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embedded_io_async::{ErrorType, Read, Write};

/// What came in, in whole frames.
static INCOMING: Channel<CriticalSectionRawMutex, Vec<u8>, 64> = Channel::new();

/// The end of the port that sends.
#[derive(Debug)]
pub struct Port(Option<SyncSender<Vec<u8>>>);

/// The end of the port that receives.
#[derive(Debug)]
pub struct Ear {
    rest: Vec<u8>,
}

impl Port {
    /// Waits for programs that connect to `address`. A program has one of these at most.
    #[must_use]
    pub fn open(address: &str) -> (Self, Ear) {
        let ear = Ear { rest: vec![] };
        let listener = match TcpListener::bind(address) {
            Ok(listener) => listener,
            Err(error) => {
                eprintln!("not streaming, because {address} is not available: {error}");
                return (Self(None), ear);
            }
        };
        println!("streaming to {address}");
        let (tx, rx) = sync_channel(256);
        thread::spawn(move || serve(&listener, &rx));
        (Self(Some(tx)), ear)
    }
}

/// Passes on whole frames, so that those of several viewers do not get mixed.
fn hear(mut viewer: TcpStream) {
    let (mut chunk, mut frames) = ([0; 1_024], vec![]);
    while let Ok(size) = viewer.read(&mut chunk)
        && size > 0
    {
        frames.extend(&chunk[..size]);
        if let Some(end) = frames.iter().rposition(|byte| *byte == 0) {
            // If the device is too slow, the viewer sends it again.
            let _ = INCOMING.try_send(frames.drain(..=end).collect());
        }
        // Nobody sends frames that long.
        frames.truncate(65_536);
    }
}

fn serve(listener: &TcpListener, bytes: &Receiver<Vec<u8>>) {
    listener.set_nonblocking(true).expect("a normal socket");
    let mut viewers: Vec<TcpStream> = vec![];
    loop {
        if let Ok((viewer, _)) = listener.accept()
            && viewer.set_nonblocking(false).is_ok()
        {
            if let Ok(viewer) = viewer.try_clone() {
                thread::spawn(move || hear(viewer));
            }
            viewers.push(viewer);
        }
        match bytes.try_recv() {
            // Forget those that are gone.
            Ok(bytes) => viewers.retain_mut(|viewer| viewer.write_all(&bytes).is_ok()),
            Err(TryRecvError::Empty) => thread::sleep(Duration::from_millis(5)),
            Err(TryRecvError::Disconnected) => return,
        }
    }
}

impl ErrorType for Port {
    type Error = Infallible;
}

impl Write for Port {
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Infallible> {
        if let Some(tx) = &self.0 {
            // A full queue means that the viewer is too slow. The receiver notices the gap.
            let _ = tx.try_send(bytes.to_vec());
        }
        Ok(bytes.len())
    }

    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

impl ErrorType for Ear {
    type Error = Infallible;
}

impl Read for Ear {
    async fn read(&mut self, to: &mut [u8]) -> Result<usize, Infallible> {
        while self.rest.is_empty() {
            self.rest = INCOMING.receive().await;
        }
        let size = to.len().min(self.rest.len());
        to[..size].copy_from_slice(&self.rest[..size]);
        self.rest.drain(..size);
        Ok(size)
    }
}
