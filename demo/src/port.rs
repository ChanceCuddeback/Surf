//! Stands in for a USB or serial port: whoever connects gets what is sent from then on.

use std::{
    convert::Infallible,
    io::Write as _,
    net::{TcpListener, TcpStream},
    sync::mpsc::{Receiver, SyncSender, TryRecvError, sync_channel},
    thread,
    time::Duration,
};

use embedded_io_async::{ErrorType, Write};

pub struct Port(Option<SyncSender<Vec<u8>>>);

impl Port {
    pub fn open(address: &str) -> Self {
        let listener = match TcpListener::bind(address) {
            Ok(listener) => listener,
            Err(error) => {
                eprintln!("not streaming, because {address} is not available: {error}");
                return Self(None);
            }
        };
        println!("streaming to {address}");
        let (tx, rx) = sync_channel(256);
        thread::spawn(move || serve(&listener, &rx));
        Self(Some(tx))
    }
}

fn serve(listener: &TcpListener, bytes: &Receiver<Vec<u8>>) {
    listener.set_nonblocking(true).expect("a normal socket");
    let mut viewers: Vec<TcpStream> = vec![];
    loop {
        if let Ok((viewer, _)) = listener.accept()
            && viewer.set_nonblocking(false).is_ok()
        {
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
