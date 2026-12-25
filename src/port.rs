//! Connections for programs on a computer: TCP, UDP and serial ports.
//!
//! On a chip, a [`Link`](crate::link::Link) talks through a driver for USB or a serial port. On a computer, such as the
//! one inside of a robot, a [`Port`] takes its place:
//!
//! ```no_run
//! use std::net::TcpListener;
//! use surf::{Counter, link::Link, port::Port};
//!
//! static LINK: Link<8_192> = Link::new(1);
//! static LOST: Counter = Counter::new();
//!
//! # async fn stream() -> std::io::Result<()> {
//! // Whoever connects gets the stream from then on, and can send messages.
//! let port = Port::listen(TcpListener::bind("127.0.0.1:9870")?)?;
//! let (to, from) = port.count_lost(&LOST).split();
//! LINK.connect(to, from).await;
//! # Ok(())
//! # }
//! ```
//!
//! | Connection | The device | Another program, with a [`Client`](crate::link::Client) |
//! |---|---|---|
//! | TCP | [`Port::listen`], for any number of programs | [`Client::tcp`](crate::link::Client::tcp) |
//! | TCP | [`Port::connect`], if the device has to call | `Client::new(stream)`, with a stream from a `TcpListener` |
//! | UDP | [`Port::udp`] | `Client::connect(port::udp(socket)?, …)` |
//! | serial, with the feature `serial` | `Port::serial` | `Client::connect(port::serial(path, baud)?, …)` |
//!
//! A port never holds up a rider, because its own threads do the waiting, and others get a turn after each piece, however
//! much comes in. The threads end soon after both of its
//! ends are dropped.
//!
//! # What can get lost
//!
//! - If a connection is too slow, the link notices and drops its oldest records, which it
//!   [counts](crate::link::Link::lost). If there are several viewers, that would punish all of them for the slowest.
//!   So [`Port::listen`] keeps up to 256 frames for each, and one that needs more misses some.
//! - A frame that was on its way when a connection broke is gone. The same goes for those that still waited for a
//!   viewer that left, or for a connection when the port was dropped.
//!
//! [`Port::count_lost`] counts both, and the receiver reports a gap. Two losses cannot be counted here: what
//! a network does with a datagram, and what is still inside of the operating system when a connection breaks.
//!
//! While nobody listens to [`Port::listen`], what is sent goes nowhere, and that does not count.
//!
//! # Good to know
//!
//! - It is made for the frames of a link, which end with a zero byte.
//! - Nothing is encrypted, and anyone who can connect can send. `127.0.0.1` only lets in programs on the same
//!   computer.

use core::{convert::Infallible, fmt, future::poll_fn, task::Poll};
use std::{
    boxed::Box,
    collections::VecDeque,
    io::{self, ErrorKind, Read, Write},
    net::{TcpListener, TcpStream, ToSocketAddrs, UdpSocket},
    sync::{
        Arc, Condvar, Mutex, MutexGuard, OnceLock, PoisonError, Weak,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
    vec,
    vec::Vec,
};

use embassy_futures::yield_now;
use socket2::{SockRef, TcpKeepalive};

use crate::{Counter, opaque::opaque};

/// How long a thread waits before it looks whether it is still needed. Also how long one read of a [`Client`] may
/// take.
///
/// [`Client`]: crate::link::Client
const TICK: Duration = Duration::from_millis(20);
/// From one attempt to connect again to the next, and how long one may take for each address.
const RETRY: Duration = Duration::from_secs(1);
/// After so long without a sign of life, the other computer is gone.
const GONE: Duration = Duration::from_secs(30);
/// How many frames wait for each viewer.
const VIEWER_ROOM: usize = 256;
/// How many frames wait for a single connection. Few, because the link keeps the newest ones by itself.
const ROOM: usize = 4;
/// How many pieces wait until the rider takes them.
const INCOMING: usize = 64;
/// Longer than any frame.
const LONGEST: usize = 65_536;

type Chunk = Arc<[u8]>;

/// Exists for as long as somebody uses the port. The threads look at a [`Weak`] one.
type InUse = Arc<()>;

fn unused(port: &Weak<()>) -> bool {
    port.strong_count() == 0
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    // Nothing in here panics halfway through a change.
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

fn start(work: impl FnOnce() + Send + 'static) -> io::Result<thread::JoinHandle<()>> {
    thread::Builder::new().name("surf port".into()).spawn(work)
}

/// Nothing has happened yet, so try again.
fn is_pause(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted
    )
}

/// Between a thread, which can wait, and a rider, which must not hold up others.
struct Queue {
    chunks: Mutex<Waiting>,
    changed: Condvar,
    room: usize,
}

#[derive(Default)]
struct Waiting {
    chunks: VecDeque<Chunk>,
    /// Nobody will take anything out any more.
    closed: bool,
    /// The rider at one of the ends, if it waits.
    rider: Option<core::task::Waker>,
}

impl Queue {
    fn new(room: usize) -> Arc<Self> {
        Arc::new(Self {
            chunks: Mutex::default(),
            changed: Condvar::new(),
            room,
        })
    }

    fn tell(&self, mut waiting: MutexGuard<'_, Waiting>) {
        let rider = waiting.rider.take();
        drop(waiting);
        self.changed.notify_all();
        if let Some(rider) = rider {
            rider.wake();
        }
    }

    /// `false` if it is full or closed.
    fn offer(&self, chunk: &Chunk) -> bool {
        let mut waiting = lock(&self.chunks);
        let fits = waiting.chunks.len() < self.room && !waiting.closed;
        if fits {
            waiting.chunks.push_back(chunk.clone());
            self.tell(waiting);
        }
        fits
    }

    /// For riders. Waits for room.
    async fn put(&self, chunk: &Chunk) {
        poll_fn(|cx| {
            let mut waiting = lock(&self.chunks);
            if waiting.chunks.len() < self.room {
                waiting.chunks.push_back(chunk.clone());
                self.tell(waiting);
                Poll::Ready(())
            } else {
                waiting.rider = Some(cx.waker().clone());
                Poll::Pending
            }
        })
        .await;
    }

    /// For riders.
    async fn next(&self) -> Chunk {
        poll_fn(|cx| {
            let mut waiting = lock(&self.chunks);
            if let Some(chunk) = waiting.chunks.pop_front() {
                self.tell(waiting);
                Poll::Ready(chunk)
            } else {
                waiting.rider = Some(cx.waker().clone());
                Poll::Pending
            }
        })
        .await
    }

    fn is_closed(&self) -> bool {
        lock(&self.chunks).closed
    }

    /// Throws away what still waits, and says how much that was.
    fn close(&self) -> usize {
        let mut waiting = lock(&self.chunks);
        waiting.closed = true;
        let left = waiting.chunks.len();
        waiting.chunks.clear();
        self.tell(waiting);
        left
    }

    /// For threads. Waits for a [`TICK`] at most.
    fn wait_for_next(&self) -> Option<Chunk> {
        self.wait_while(|waiting| waiting.chunks.is_empty());
        let mut waiting = lock(&self.chunks);
        let chunk = waiting.chunks.pop_front();
        if chunk.is_some() {
            self.tell(waiting);
        }
        chunk
    }

    /// For threads. Waits for a [`TICK`] at most.
    fn wait_for_room(&self) {
        self.wait_while(|waiting| waiting.chunks.len() >= self.room);
    }

    fn wait_while(&self, useless: impl Fn(&Waiting) -> bool) {
        let result = self
            .changed
            .wait_timeout_while(lock(&self.chunks), TICK, |waiting| useless(waiting));
        drop(result);
    }
}

/// Where a port counts, if anybody wants to know.
#[derive(Clone, Default)]
struct Lost(Arc<OnceLock<&'static Counter>>);

impl Lost {
    fn count(&self, frames: usize) {
        if let Some(counter) = self.0.get() {
            for _ in 0..frames {
                counter.count();
            }
        }
    }
}

/// The incoming side, for threads.
#[derive(Clone)]
struct Inlet {
    /// Gone if nobody wants to know what comes in.
    queue: Weak<Queue>,
    lost: Lost,
}

impl Inlet {
    /// Waits until there is room, unless `stop` says that it is pointless.
    fn put(&self, bytes: &[u8], stop: impl Fn() -> bool) {
        let chunk = Chunk::from(bytes);
        while let Some(queue) = self.queue.upgrade() {
            if queue.offer(&chunk) {
                return;
            }
            if stop() {
                self.lost.count(1);
                return;
            }
            queue.wait_for_room();
        }
    }
}

/// A connection for a [`Link`](crate::link::Link) in a program on a computer. See the [module docs](self).
pub struct Port {
    tx: PortTx,
    rx: PortRx,
    lost: Lost,
}

/// The end of a [`Port`] that sends.
///
/// It gives away what was written with each `flush`. A [`Link`](crate::link::Link) does that after every frame.
pub struct PortTx {
    to: Outgoing,
    frame: Vec<u8>,
    in_use: InUse,
}

/// The end of a [`Port`] that receives. Dropping it means that nobody is interested, and what comes in is ignored.
///
/// Nothing gets lost if a read is given up.
pub struct PortRx {
    queue: Arc<Queue>,
    chunk: Chunk,
    /// How much of `chunk` has been read.
    read: usize,
    #[expect(dead_code, reason = "the threads run as long as it exists")]
    in_use: InUse,
}

opaque!([] Port as "Port");
opaque!([] PortTx as "PortTx");
opaque!([] PortRx as "PortRx");

enum Outgoing {
    /// Waits if the connection is slow.
    One(Arc<Queue>),
    /// Never waits.
    All(Arc<Viewers>),
}

impl Port {
    /// Waits for programs that connect. Each one gets what is sent from then on, and can send something back.
    ///
    /// They do not get into each other's way: one that is slow or gone does not hold up the others, and
    /// their messages arrive frame by frame.
    ///
    /// A program may be as slow as it likes, and even stop reading for a while. If its computer was switched off or is out of
    /// reach, that looks the same for a long time. The system gives up on it after about a quarter of an hour. Until then, its
    /// frames count as lost.
    ///
    /// # Errors
    ///
    /// If the system does not let it wait for them.
    pub fn listen(listener: TcpListener) -> io::Result<Self> {
        // So that the thread can end without a last visitor.
        listener.set_nonblocking(true)?;
        let viewers = Arc::new(Viewers::default());
        let (port, inlet) = Self::new(Outgoing::All(viewers.clone()), viewers.lost.clone());
        let in_use = port.in_use();
        start(move || {
            while !unused(&in_use) {
                match listener.accept() {
                    // If it fails right away, it can connect again.
                    Ok((viewer, _)) => drop(viewers.welcome(viewer, &inlet, &in_use)),
                    Err(_) => thread::sleep(TICK),
                }
            }
        })?;
        Ok(port)
    }

    /// Connects to a program that waits for it, such as one with a `TcpListener`.
    ///
    /// If the connection breaks later, it connects again as soon as possible, and tries that once per second. The
    /// link goes on from there and keeps the newest records meanwhile.
    ///
    /// It also calls again if the other program has taken nothing for 30 seconds, because its computer may be off, or
    /// out of reach. A program that has to pause for longer should go on reading meanwhile.
    ///
    /// This waits until there is a connection, for up to a second for each address that `address` stands for. If that is a
    /// name, looking it up can take longer. So call it before there are riders that must not be late.
    ///
    /// # Errors
    ///
    /// If the first attempt fails. Try again if the other program may start later.
    pub fn connect(address: impl ToSocketAddrs + Send + 'static) -> io::Result<Self> {
        Self::over(Some(GONE), move || {
            let stream = call(&address)?;
            stream.set_write_timeout(Some(TICK))?;
            Ok((Box::new(stream.try_clone()?), Box::new(stream)))
        })
    }

    /// Sends each frame as one datagram to the address that `socket` is connected to, and hears what comes from
    /// there.
    ///
    /// That suits a radio that loses data: a lost frame is only a gap, and the next one does not have to wait until it
    /// was sent again. Messages to the device are repeated by themselves until there is an answer. A frame
    /// of more than about 1400 bytes travels in pieces, and is gone if one of them is.
    ///
    /// If the network swaps two datagrams, the receiver takes that for a restart of the device. It then skips
    /// all samples until the device has introduced itself again, which takes up to a second. That is rare in a network
    /// of your own, but do not use this across the internet.
    ///
    /// ```no_run
    /// # fn main() -> std::io::Result<()> {
    /// use std::net::UdpSocket;
    ///
    /// let socket = UdpSocket::bind("0.0.0.0:9870")?;
    /// socket.connect("192.168.1.20:9871")?;
    /// let port = surf::port::Port::udp(socket)?;
    /// # Ok(())
    /// # }
    /// ```
    ///
    /// # Errors
    ///
    /// If the socket is not connected to an address, or cannot be used.
    pub fn udp(socket: UdpSocket) -> io::Result<Self> {
        Self::over(None, move || {
            let end = || udp(socket.try_clone()?);
            Ok((Box::new(end()?), Box::new(end()?)))
        })
    }

    /// Opens a serial port, or a USB port that acts like one. `path` is `/dev/ttyACM0`, `COM3` or similar.
    ///
    /// If it is unplugged later, it is opened again as soon as it is back, if it still has the same name.
    ///
    /// # Errors
    ///
    /// If it cannot be opened now.
    #[cfg(feature = "serial")]
    pub fn serial(path: impl Into<std::string::String>, baud: u32) -> io::Result<Self> {
        let path = path.into();
        // It takes nothing while nobody reads at the other end, and to open it again would not change that.
        Self::over(None, move || {
            let port = serial(&path, baud)?;
            Ok((Box::new(Serial(port.0.try_clone()?)), Box::new(port)))
        })
    }

    /// Counts the frames that get lost here. The [module docs](self) say which ones can.
    ///
    /// Only the first counter counts.
    #[must_use]
    pub fn count_lost(self, counter: &'static Counter) -> Self {
        let _ = self.lost.0.set(counter);
        self
    }

    /// Both ends, for [`Link::connect`](crate::link::Link::connect).
    ///
    /// If the link takes no messages, drop the second one, and use the first for
    /// [`Link::run`](crate::link::Link::run). If you keep the second one and never read from it, a port with a single
    /// connection may not notice that it broke.
    #[must_use]
    pub fn split(self) -> (PortTx, PortRx) {
        (self.tx, self.rx)
    }

    fn new(to: Outgoing, lost: Lost) -> (Self, Inlet) {
        let in_use = InUse::default();
        let queue = Queue::new(INCOMING);
        let inlet = Inlet {
            queue: Arc::downgrade(&queue),
            lost: lost.clone(),
        };
        let tx = PortTx {
            to,
            frame: Vec::new(),
            in_use: in_use.clone(),
        };
        let rx = PortRx {
            queue,
            chunk: Chunk::default(),
            read: 0,
            in_use,
        };
        (Self { tx, rx, lost }, inlet)
    }

    fn in_use(&self) -> Weak<()> {
        Arc::downgrade(&self.tx.in_use)
    }

    /// A single connection, which `open` opens again if it breaks, or if it takes nothing for as long as `patience`.
    fn over(
        patience: Option<Duration>,
        mut open: impl FnMut() -> io::Result<Ends> + Send + 'static,
    ) -> io::Result<Self> {
        let mut called = Instant::now();
        let first = open()?;
        let (queue, lost) = (Queue::new(ROOM), Lost::default());
        let (port, inlet) = Self::new(Outgoing::One(queue.clone()), lost.clone());
        let in_use = port.in_use();
        start(move || {
            let mut ends = first;
            loop {
                let (from, to) = ends;
                let broken = Arc::new(AtomicBool::new(false));
                let reader = {
                    let (broken, inlet, in_use) = (broken.clone(), inlet.clone(), in_use.clone());
                    start(move || {
                        let stop = || broken.load(Ordering::Relaxed) || unused(&in_use);
                        receive(from, &inlet, stop);
                        broken.store(true, Ordering::Relaxed);
                    })
                };
                if let Ok(reader) = reader {
                    let is_broken = || broken.load(Ordering::Relaxed);
                    send(to, &queue, &lost, patience, is_broken, &in_use);
                    broken.store(true, Ordering::Relaxed);
                    // Nothing old may come behind something new. And a serial port can only be opened again
                    // after everybody has let go of it.
                    let _ = reader.join();
                }
                // Ends the frame that was cut off, so that it does not spoil the next one.
                inlet.put(&[0], || unused(&in_use));
                ends = loop {
                    if unused(&in_use) {
                        lost.count(queue.close());
                        return;
                    }
                    // Not without a break either if somebody hangs up at once.
                    if called.elapsed() < RETRY {
                        thread::sleep(TICK);
                        continue;
                    }
                    called = Instant::now();
                    if let Ok(ends) = open() {
                        break ends;
                    }
                };
            }
        })?;
        Ok(port)
    }
}

/// The two directions of a connection.
type Ends = (Box<dyn Read + Send>, Box<dyn Write + Send>);

/// Passes on what comes in until the connection is gone.
fn receive(mut from: impl Read, inlet: &Inlet, stop: impl Fn() -> bool) {
    let mut chunk = vec![0; 4_096];
    while !stop() {
        match from.read(&mut chunk) {
            Ok(0) => return,
            Ok(size) => inlet.put(&chunk[..size], &stop),
            Err(error) if is_pause(&error) => {}
            Err(_) => return,
        }
    }
}

/// Sends what is in the queue until the connection is gone, or until nobody uses the port and all is sent.
fn send(
    mut to: impl Write,
    queue: &Queue,
    lost: &Lost,
    patience: Option<Duration>,
    broken: impl Fn() -> bool,
    port: &Weak<()>,
) {
    while !broken() {
        if let Some(chunk) = queue.wait_for_next() {
            if send_all(&mut to, &chunk, patience, || broken() || unused(port)).is_err() {
                lost.count(1);
                return;
            }
        } else if unused(port) {
            return;
        }
    }
}

/// Like `write_all`, but goes on if the connection is just slow, unless not a single byte gets through for as long as
/// `patience`.
fn send_all(
    to: &mut impl Write,
    mut bytes: &[u8],
    patience: Option<Duration>,
    stop: impl Fn() -> bool,
) -> io::Result<()> {
    let mut last = Instant::now();
    while !bytes.is_empty() {
        match to.write(bytes) {
            Ok(0) => return Err(ErrorKind::WriteZero.into()),
            Ok(size) => {
                bytes = &bytes[size..];
                last = Instant::now();
            }
            Err(error)
                if is_pause(&error)
                    && !stop()
                    && patience.is_none_or(|patience| last.elapsed() < patience) => {}
            Err(error) => return Err(error),
        }
    }
    Ok(())
}

/// The programs that are connected to [`Port::listen`].
#[derive(Default)]
struct Viewers {
    /// What waits for each of them. Closed together with the connection.
    all: Mutex<Vec<Arc<Queue>>>,
    lost: Lost,
}

impl Viewers {
    fn welcome(&self, mut viewer: TcpStream, inlet: &Inlet, port: &Weak<()>) -> io::Result<()> {
        // Some systems hand on the mode of the listener.
        viewer.set_nonblocking(false)?;
        viewer.set_nodelay(true)?;
        viewer.set_read_timeout(Some(TICK))?;
        // So that the thread can end although the viewer does not read.
        viewer.set_write_timeout(Some(TICK))?;
        notice_silence(&viewer)?;

        let from = viewer.try_clone()?;
        let queue = Queue::new(VIEWER_ROOM);
        {
            let (queue, port, lost) = (queue.clone(), port.clone(), self.lost.clone());
            start(move || {
                // One that sends nothing any more may still listen.
                send(&mut viewer, &queue, &lost, None, || false, &port);
                lost.count(queue.close());
            })?;
        }
        lock(&self.all).push(queue.clone());
        let (inlet, port) = (inlet.clone(), port.clone());
        start(move || {
            receive_frames(from, &inlet, || queue.is_closed() || unused(&port));
        })?;
        Ok(())
    }

    fn send(&self, frame: &Chunk) {
        lock(&self.all).retain(|viewer| {
            if !viewer.offer(frame) {
                if viewer.is_closed() {
                    return false;
                }
                self.lost.count(1);
            }
            true
        });
    }
}

/// Passes on whole frames, so that those of several viewers do not get mixed.
fn receive_frames(mut from: impl Read, inlet: &Inlet, stop: impl Fn() -> bool) {
    let (mut chunk, mut frames) = (vec![0; 1_024], vec![]);
    while !stop() {
        match from.read(&mut chunk) {
            Ok(0) => return,
            Ok(size) => frames.extend(&chunk[..size]),
            Err(error) if is_pause(&error) => continue,
            Err(_) => return,
        }
        if let Some(end) = frames.iter().rposition(|byte| *byte == 0) {
            inlet.put(&frames[..=end], &stop);
            frames.drain(..=end);
        }
        // Nobody sends frames that long. What is left is damaged, and the link ignores it.
        frames.truncate(LONGEST);
    }
}

impl embedded_io_async::ErrorType for PortTx {
    type Error = Infallible;
}

impl embedded_io_async::Write for PortTx {
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Infallible> {
        if self.frame.len() >= LONGEST {
            self.flush().await?;
        }
        self.frame.extend(bytes);
        Ok(bytes.len())
    }

    async fn flush(&mut self) -> Result<(), Infallible> {
        if self.frame.is_empty() {
            return Ok(());
        }
        // There is nearly always room, so without this, a link with much to say would never let others have a turn.
        yield_now().await;
        let frame = Chunk::from(&self.frame[..]);
        match &self.to {
            Outgoing::One(queue) => queue.put(&frame).await,
            Outgoing::All(viewers) => viewers.send(&frame),
        }
        self.frame.clear();
        Ok(())
    }
}

impl embedded_io_async::ErrorType for PortRx {
    type Error = Infallible;
}

impl embedded_io_async::Read for PortRx {
    async fn read(&mut self, to: &mut [u8]) -> Result<usize, Infallible> {
        if to.is_empty() {
            return Ok(0);
        }
        if self.read == self.chunk.len() {
            // If the other side never stops to send, the next one is always there already. Others need a turn as well.
            yield_now().await;
            self.chunk = self.queue.next().await;
            self.read = 0;
        }
        let rest = &self.chunk[self.read..];
        let size = to.len().min(rest.len());
        to[..size].copy_from_slice(&rest[..size]);
        self.read += size;
        Ok(size)
    }
}

/// Connects over a network, for a [`Client`](crate::link::Client).
///
/// Reads give up after 20 ms, and small messages do not wait for more.
///
/// # Errors
///
/// If there is no connection.
pub fn tcp(address: impl ToSocketAddrs) -> io::Result<TcpStream> {
    let stream = TcpStream::connect(address)?;
    stream.set_read_timeout(Some(TICK))?;
    stream.set_nodelay(true)?;
    Ok(stream)
}

/// The same for a [`Port`], and without much patience: an unanswered call takes minutes otherwise, and the thread could not
/// end meanwhile.
fn call(address: impl ToSocketAddrs) -> io::Result<TcpStream> {
    let mut last = ErrorKind::InvalidInput.into();
    for address in address.to_socket_addrs()? {
        match TcpStream::connect_timeout(&address, RETRY) {
            Ok(stream) => {
                stream.set_read_timeout(Some(TICK))?;
                stream.set_nodelay(true)?;
                notice_silence(&stream)?;
                // What the system has taken but nobody has confirmed. `send_all` cannot see that.
                #[cfg(any(target_os = "android", target_os = "linux"))]
                SockRef::from(&stream).set_tcp_user_timeout(Some(GONE))?;
                return Ok(stream);
            }
            Err(error) => last = error,
        }
    }
    Err(last)
}

/// Lets the system ask the other computer from time to time whether it is still there. It only does that while there is
/// nothing to send.
fn notice_silence(stream: &TcpStream) -> io::Result<()> {
    let questions = TcpKeepalive::new().with_time(GONE / 3);
    // After 10 s without a word, 4 questions at intervals of 5 s.
    #[cfg(any(
        target_os = "android",
        target_os = "linux",
        target_os = "macos",
        target_os = "windows"
    ))]
    let questions = questions.with_interval(GONE / 6).with_retries(4);
    SockRef::from(stream).set_tcp_keepalive(&questions)
}

/// Exchanges datagrams with the address that `socket` is connected to, for a [`Client`](crate::link::Client).
/// [`Port::udp`] explains when that is a good idea.
///
/// # Errors
///
/// If the socket is not connected to an address, or cannot be used.
pub fn udp(socket: UdpSocket) -> io::Result<Udp> {
    socket.peer_addr()?;
    socket.set_nonblocking(false)?;
    socket.set_read_timeout(Some(TICK))?;
    Ok(Udp {
        socket,
        frames: Vec::new(),
        datagram: vec![0; LONGEST],
        unread: 0..0,
    })
}

/// A connection with one frame in each datagram. Made by [`udp`].
///
/// It cannot tell whether anybody is there, so a lost connection is not an error.
pub struct Udp {
    socket: UdpSocket,
    /// What was written, until a frame is complete.
    frames: Vec<u8>,
    datagram: Vec<u8>,
    unread: core::ops::Range<usize>,
}

impl fmt::Debug for Udp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Udp").field(&self.socket).finish()
    }
}

/// Some systems report that nobody took an earlier datagram. The next one may arrive.
fn is_nobody_there(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        ErrorKind::ConnectionRefused | ErrorKind::ConnectionReset
    )
}

impl Read for Udp {
    fn read(&mut self, to: &mut [u8]) -> io::Result<usize> {
        if self.unread.is_empty() {
            self.unread = match self.socket.recv(&mut self.datagram) {
                // An empty datagram is not the end.
                Ok(0) => return Err(ErrorKind::WouldBlock.into()),
                Ok(size) => 0..size,
                Err(error) if is_nobody_there(&error) => return Err(ErrorKind::WouldBlock.into()),
                Err(error) => return Err(error),
            };
        }
        let unread = &self.datagram[self.unread.clone()];
        let size = to.len().min(unread.len());
        to[..size].copy_from_slice(&unread[..size]);
        self.unread.start += size;
        Ok(size)
    }
}

impl Write for Udp {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.frames.extend(bytes);
        while let Some(end) = self.frames.iter().position(|byte| *byte == 0) {
            let frame = &self.frames[..=end];
            let sent = match self.socket.send(frame) {
                // This was about an earlier one, and the system has not sent this one in its place.
                Err(error) if is_nobody_there(&error) => self.socket.send(frame),
                sent => sent,
            };
            // Not kept if that fails. A datagram is sent once.
            self.frames.drain(..=end);
            match sent {
                Err(error) if !is_nobody_there(&error) => return Err(error),
                _ => {}
            }
        }
        self.frames.truncate(LONGEST);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Opens a serial port, or a USB port that acts like one, for a [`Client`](crate::link::Client). `path` is
/// `/dev/ttyACM0`, `COM3` or similar.
///
/// Reads give up after 20 ms, and writes after a second in which nothing could be sent.
///
/// # Errors
///
/// If it cannot be opened.
#[cfg(feature = "serial")]
pub fn serial(path: &str, baud: u32) -> io::Result<Serial> {
    Ok(Serial(serialport::new(path, baud).timeout(TICK).open()?))
}

/// An open serial port. Made by [`serial`].
#[cfg(feature = "serial")]
pub struct Serial(Box<dyn serialport::SerialPort>);

#[cfg(feature = "serial")]
impl fmt::Debug for Serial {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Serial").field(&self.0.name()).finish()
    }
}

#[cfg(feature = "serial")]
impl Read for Serial {
    fn read(&mut self, to: &mut [u8]) -> io::Result<usize> {
        self.0.read(to)
    }
}

#[cfg(feature = "serial")]
impl Write for Serial {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        // The timeout for reads also counts for writes, and a slow port with a full buffer needs longer.
        let start = Instant::now();
        loop {
            match self.0.write(bytes) {
                Err(error) if is_pause(&error) && start.elapsed() < RETRY => {}
                result => return result,
            }
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Takes a byte once in a while, and otherwise nothing.
    struct Slow {
        pause: Duration,
        next: Instant,
        taken: usize,
    }

    impl Slow {
        fn new(pause: Duration) -> Self {
            Self {
                pause,
                next: Instant::now(),
                taken: 0,
            }
        }
    }

    impl Write for Slow {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> {
            if self.next > Instant::now() {
                thread::sleep(Duration::from_millis(1));
                return Err(ErrorKind::WouldBlock.into());
            }
            self.next = Instant::now() + self.pause;
            self.taken += 1;
            Ok(1)
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn a_slow_connection_is_kept_and_a_dead_one_is_not() {
        let patience = Duration::from_millis(400);
        // Longer than that in all, but there is always something.
        let mut slow = Slow::new(patience / 8);
        assert!(send_all(&mut slow, &[1; 12], Some(patience), || false).is_ok());

        let mut dead = Slow::new(Duration::from_secs(3_600));
        let start = Instant::now();
        assert!(send_all(&mut dead, &[1; 12], Some(patience), || false).is_err());
        assert!(start.elapsed() >= patience && dead.taken == 1);
    }

    /// Whether they work takes a network that swallows everything. This only makes sure that they are on.
    #[cfg(target_os = "linux")]
    #[test]
    fn the_system_looks_for_silence() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let caller = call(listener.local_addr().unwrap()).unwrap();
        let caller = SockRef::from(&caller);
        assert_eq!(caller.tcp_user_timeout().unwrap(), Some(GONE));
        assert!(caller.keepalive().unwrap());

        let (viewer, _) = listener.accept().unwrap();
        let viewers = Viewers::default();
        let (_port, inlet) = Port::new(Outgoing::One(Queue::new(1)), Lost::default());
        let copy = viewer.try_clone().unwrap();
        viewers.welcome(viewer, &inlet, &Weak::new()).unwrap();
        let viewer = SockRef::from(&copy);
        assert!(viewer.keepalive().unwrap());
        let asked = viewer.tcp_keepalive_time().unwrap()
            + viewer.tcp_keepalive_interval().unwrap() * viewer.tcp_keepalive_retries().unwrap();
        assert_eq!(asked, GONE);
        // One that is alive and does not read has to be allowed to.
        assert_eq!(viewer.tcp_user_timeout().unwrap(), None);
    }
}
