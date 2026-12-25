//! Real connections on this computer.
#![cfg(all(feature = "std", feature = "stream"))]

use std::{
    cell::Cell,
    future::Future,
    io::{Read as _, Write as _},
    net::{SocketAddr, TcpListener, TcpStream, UdpSocket},
    pin::{Pin, pin},
    sync::{Mutex, MutexGuard, PoisonError},
    task::{Context, Poll, Waker},
    thread::{self, sleep},
    time::{Duration, Instant},
};

use embassy_time::MockDriver;
use embedded_io_async::{Read as _, Write as _};
use surf::{
    Counter, Sample,
    link::{Answer, Client, Event, Link, Receiver, Setting},
    port::{self, Port, PortRx, PortTx},
    replay::run_until_stalled,
};

const LIMIT: Duration = Duration::from_secs(20);

surf::messages! {
    LAMP: Lamp {
        light: Stream<u32>,
        level: Setting<u32>,
    }
}

/// There is one clock for all links, and messages have time limits.
static CLOCK: Mutex<()> = Mutex::new(());

fn alone() -> MutexGuard<'static, ()> {
    CLOCK.lock().unwrap_or_else(PoisonError::into_inner)
}

fn listener() -> (TcpListener, SocketAddr) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    (listener, address)
}

/// Lets a rider run until it is done, however often it has to wait for a thread.
fn wait_for<T>(future: impl Future<Output = T>) -> T {
    let (mut future, start) = (pin!(future), Instant::now());
    loop {
        if let Poll::Ready(value) = run_until_stalled(future.as_mut()) {
            return value;
        }
        assert!(start.elapsed() < LIMIT, "nothing happens");
        sleep(Duration::from_micros(200));
    }
}

fn poll<F: Future>(future: Pin<&mut F>) -> Poll<F::Output> {
    future.poll(&mut Context::from_waker(Waker::noop()))
}

/// Whether a rider waits for somebody else, and does not only let others have a turn.
fn is_stuck(mut future: Pin<&mut impl Future>) -> bool {
    poll(future.as_mut()).is_pending() && poll(future).is_pending()
}

/// Waits for something that other threads do.
fn until(mut done: impl FnMut() -> bool) {
    let start = Instant::now();
    while !done() {
        assert!(start.elapsed() < LIMIT, "it never happens");
        sleep(Duration::from_millis(1));
    }
}

/// A frame of this size with a number.
fn frame(number: u32, size: usize) -> Vec<u8> {
    let mut frame = format!("{number:0>width$}", width = size - 1).into_bytes();
    frame.push(0);
    frame
}

async fn send(port: &mut PortTx, frame: &[u8]) {
    let Ok(()) = port.write_all(frame).await;
    let Ok(()) = port.flush().await;
}

fn numbers(bytes: &[u8]) -> Vec<u32> {
    let frames = bytes.split(|byte| *byte == 0).filter(|f| !f.is_empty());
    let text = frames.map(|frame| str::from_utf8(frame).unwrap());
    text.map(|text| text.parse().unwrap()).collect()
}

/// Reads whole frames.
fn read(from: &mut impl std::io::Read, frames: usize, size: usize) -> Vec<u32> {
    let mut bytes = vec![0; frames * size];
    let (mut read, start) = (0, Instant::now());
    while read < bytes.len() {
        assert!(start.elapsed() < LIMIT, "only {read} bytes came");
        match from.read(&mut bytes[read..]) {
            Ok(0) => panic!("the connection is gone"),
            Ok(more) => read += more,
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(error) if error.kind() == std::io::ErrorKind::TimedOut => {}
            // Nobody has opened the other end of the cable yet.
            Err(error) if error.kind() == std::io::ErrorKind::BrokenPipe => {
                sleep(Duration::from_millis(1));
            }
            Err(error) => panic!("{error}"),
        }
    }
    numbers(&bytes)
}

fn device() -> (&'static Link<8_192>, &'static Setting<u32>) {
    let link: &'static Link<8_192> = Box::leak(Box::new(Link::new(1)));
    let level = Box::leak(Box::new(Setting::<u32>::new(5)));
    (link, link.rx(LAMP.level, level))
}

/// A device that sends numbers and takes a setting, while another program does something. Returns what
/// that returns.
fn serve<T: Send + 'static>(
    ends: (PortTx, PortRx),
    program: impl FnOnce() -> T + Send + 'static,
) -> (T, u32) {
    let (link, level) = device();
    let light = link.tx(LAMP.light);
    let mut running = pin!(link.connect(ends.0, ends.1));
    let program = thread::spawn(program);
    let mut sent = 0;
    while !program.is_finished() {
        light.send(&Sample::new(embassy_time::Instant::now(), sent));
        sent += 1;
        assert!(run_until_stalled(running.as_mut()).is_pending());
        MockDriver::get().advance(embassy_time::Duration::from_millis(5));
        sleep(Duration::from_millis(1));
    }
    (program.join().unwrap(), level.get().value)
}

/// Listens to the lamp and changes its level.
fn talk<P: std::io::Read + std::io::Write>(mut lamp: Client<P>) -> Vec<u32> {
    let mut seen = vec![];
    let answer = lamp.ask(LAMP.level, &8, Duration::from_secs(5), |event| {
        seen.extend(LAMP.light.read(event).map(|light| light.value));
    });
    assert!(matches!(answer, Ok(Answer::Done(()))), "{answer:?}");
    while seen.len() < 50 {
        let poll = lamp.poll(|event| {
            seen.extend(LAMP.light.read(event).map(|light| light.value));
        });
        poll.unwrap();
    }
    seen
}

fn assert_in_order(seen: &[u32]) {
    assert!(seen.windows(2).all(|pair| pair[1] == pair[0] + 1));
}

#[test]
fn a_program_connects_to_a_device_and_talks_to_it() {
    static LOST: Counter = Counter::new();
    let _alone = alone();
    let (listener, address) = listener();
    let port = Port::listen(listener).unwrap().count_lost(&LOST);
    let program = move || talk(Client::tcp(address, &LAMP).unwrap());
    let (seen, level) = serve(port.split(), program);
    assert_in_order(&seen);
    assert_eq!((level, LOST.get()), (8, 0));
}

#[test]
fn a_device_connects_to_a_program_and_talks_to_it() {
    let _alone = alone();
    let (listener, address) = listener();
    let port = Port::connect(address).unwrap();
    let program = move || {
        let (stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        talk(Client::connect(stream, &LAMP).unwrap())
    };
    let (seen, level) = serve(port.split(), program);
    assert_in_order(&seen);
    assert_eq!(level, 8);
}

#[test]
fn a_viewer_that_does_not_read_holds_up_nobody() {
    const SIZE: usize = 32_768;
    const FRAMES: u32 = 1_000;
    static LOST: Counter = Counter::new();
    let (listener, address) = listener();
    let port = Port::listen(listener).unwrap().count_lost(&LOST);
    let (mut to, _from) = port.split();
    let mut stuck = TcpStream::connect(address).unwrap();
    let mut good = TcpStream::connect(address).unwrap();
    for viewer in [&mut stuck, &mut good] {
        // Until it is let in, it gets nothing.
        viewer
            .set_read_timeout(Some(Duration::from_millis(5)))
            .unwrap();
        let mut first = [0; 2];
        until(|| {
            wait_for(send(&mut to, b"0\0"));
            viewer.read(&mut first).is_ok()
        });
        assert_eq!(first, *b"0\0");
    }
    // What is left of that.
    sleep(Duration::from_millis(100));
    for viewer in [&mut stuck, &mut good] {
        while viewer.read(&mut [0; 1_024]).is_ok() {}
    }

    for number in 1..=FRAMES {
        // It did not wait for anybody.
        assert!(!is_stuck(pin!(send(&mut to, &frame(number, SIZE)))));
        assert_eq!(read(&mut good, 1, SIZE), [number]);
    }
    let lost = LOST.get();
    assert!(lost > 0, "the system has room for everything");
    // The other one gets whole frames, and every one that is missing was counted.
    let seen = read(&mut stuck, (FRAMES - lost) as usize, SIZE);
    assert!(seen.is_sorted_by(|a, b| a < b));
    assert_eq!((seen.first(), LOST.get()), (Some(&1), lost));
    assert!(stuck.read(&mut [0]).is_err(), "there is more");
}

#[test]
fn messages_of_several_viewers_do_not_get_mixed() {
    const EACH: u32 = 2_000;
    let (listener, address) = listener();
    let (_to, mut from) = Port::listen(listener).unwrap().split();
    let viewers = [1, 2, 3].map(|viewer: u32| {
        thread::spawn(move || {
            let mut stream = TcpStream::connect(address).unwrap();
            let frames = (0..EACH).flat_map(|i| frame(viewer * 10_000 + i, 40));
            // In pieces that have nothing to do with the frames.
            for piece in frames.collect::<Vec<_>>().chunks(77) {
                stream.write_all(piece).unwrap();
            }
            stream
        })
    });
    let mut bytes = vec![];
    wait_for(async {
        // The sizes of what arrives do not matter either.
        let mut part = [0; 33];
        while bytes.len() < 3 * EACH as usize * 40 {
            let Ok(size) = from.read(&mut part).await;
            bytes.extend(&part[..size]);
        }
    });
    let all = numbers(&bytes);
    for (viewer, thread) in (1..).zip(viewers) {
        drop(thread.join().unwrap());
        let own = all.iter().filter(|number| *number / 10_000 == viewer);
        assert!(own.copied().eq((0..EACH).map(|i| viewer * 10_000 + i)));
    }
}

/// The threads above may run one after the other. This one cannot be lucky.
#[test]
fn half_a_message_waits_for_the_rest() {
    let (listener, address) = listener();
    let (_to, mut from) = Port::listen(listener).unwrap().split();
    let [mut one, mut other] = [(); 2].map(|()| TcpStream::connect(address).unwrap());
    let mut next = || {
        let mut bytes = [0; 64];
        let Ok(size) = wait_for(from.read(&mut bytes));
        bytes[..size].to_vec()
    };
    one.write_all(b"whole\0ha").unwrap();
    assert_eq!(next(), b"whole\0");
    other.write_all(b"other\0").unwrap();
    assert_eq!(next(), b"other\0");
    one.write_all(b"lf\0").unwrap();
    assert_eq!(next(), b"half\0");
}

/// However much there is to do, each turn of a rider has to be short. This counts bytes, because time depends on the
/// computer.
#[test]
fn others_get_a_turn_while_somebody_sends_without_a_pause() {
    const PIECE: usize = 4_096;
    let (listener, address) = listener();
    let (mut to, mut from) = Port::connect(address).unwrap().split();
    let (mut stream, _) = listener.accept().unwrap();
    let program = thread::spawn(move || {
        stream.write_all(&vec![1; 1_000 * PIECE]).unwrap();
        stream
    });
    // All queues get full.
    sleep(Duration::from_millis(300));
    let read = Cell::new(0);
    let mut reading = pin!(async {
        loop {
            let Ok(size) = from.read(&mut [0; 64]).await;
            read.set(read.get() + size);
        }
    });
    let start = Instant::now();
    while read.get() < 1_000 * PIECE {
        let before = read.get();
        assert!(poll(reading.as_mut()).is_pending());
        assert!(read.get() - before <= PIECE, "{}", read.get() - before);
        assert!(start.elapsed() < LIMIT);
    }
    drop(program.join().unwrap());

    // The same for a link with much to send.
    let sent = Cell::new(0);
    let mut sending = pin!(async {
        loop {
            send(&mut to, &[0]).await;
            sent.set(sent.get() + 1);
        }
    });
    for turn in 0..100 {
        assert!(poll(sending.as_mut()).is_pending());
        assert!(sent.get() <= turn);
    }
}

/// Nothing is thrown away by the port, because the link knows better what is old.
#[test]
fn a_lost_connection_comes_back() {
    const SIZE: usize = 100;
    static LOST: Counter = Counter::new();
    let (listener, address) = listener();
    let port = Port::connect(address).unwrap().count_lost(&LOST);
    let (mut to, mut from) = port.split();
    let (mut stream, _) = listener.accept().unwrap();
    wait_for(send(&mut to, &frame(1, SIZE)));
    assert_eq!(read(&mut stream, 1, SIZE), [1]);
    stream.write_all(b"cut o").unwrap();
    let mut bytes = [0; 64];
    let Ok(size) = wait_for(from.read(&mut bytes));
    assert_eq!(&bytes[..size], b"cut o");

    // Then nobody is there for a while.
    drop((stream, listener));
    let Ok(size) = wait_for(from.read(&mut bytes));
    assert_eq!(bytes[..size], [0], "the end of what was cut off");
    let mut number = 1;
    let mut accepted = 0;
    loop {
        number += 1;
        let frame = frame(number, SIZE);
        let mut sending = pin!(send(&mut to, &frame));
        if is_stuck(sending.as_mut()) {
            let listener = TcpListener::bind(address).unwrap();
            let (mut stream, _) = listener.accept().unwrap();
            wait_for(sending);
            let seen = read(&mut stream, accepted + 1, SIZE);
            assert_eq!(seen, (2..=number).collect::<Vec<_>>());
            stream.write_all(b"new\0").unwrap();
            break;
        }
        accepted += 1;
        assert!(accepted < 100, "it takes everything");
    }
    let Ok(size) = wait_for(from.read(&mut bytes));
    assert_eq!((&bytes[..size], LOST.get()), (&b"new\0"[..], 0));
}

#[test]
fn threads_end_with_the_port() {
    let (listener, address) = listener();
    let (mut to, from) = Port::listen(listener).unwrap().split();
    let mut viewer = TcpStream::connect(address).unwrap();
    viewer
        .set_read_timeout(Some(Duration::from_millis(5)))
        .unwrap();
    until(|| {
        wait_for(send(&mut to, b"1\0"));
        viewer.read(&mut [0; 1_024]).is_ok()
    });
    // One end is enough to keep it.
    drop(from);
    sleep(Duration::from_millis(100));
    wait_for(send(&mut to, b"2\0"));
    until(|| {
        let mut bytes = [0; 1_024];
        viewer
            .read(&mut bytes)
            .is_ok_and(|size| bytes[..size].contains(&b'2'))
    });
    // What was sent last still arrives.
    wait_for(send(&mut to, b"3\0"));
    drop(to);
    let mut rest = vec![];
    viewer.set_read_timeout(Some(LIMIT)).unwrap();
    viewer.read_to_end(&mut rest).unwrap();
    assert_eq!(rest, b"3\0");
    until(|| TcpStream::connect(address).is_err());
}

/// A viewer that has read nothing for so long that one more frame is lost. 256 others wait, and another one is on its way.
fn stuck_viewer(to: &mut PortTx, address: SocketAddr, lost: &Counter) -> TcpStream {
    let mut viewer = TcpStream::connect(address).unwrap();
    viewer
        .set_read_timeout(Some(Duration::from_millis(5)))
        .unwrap();
    until(|| {
        wait_for(send(to, b"1\0"));
        viewer.read(&mut [0; 1_024]).is_ok()
    });
    // The system may take one more after a while, so it has to be full several times in a row.
    let mut full = 0;
    until(|| {
        let before = lost.get();
        wait_for(send(to, &frame(1, 32_768)));
        let is_full = lost.get() > before;
        full = if is_full { full + 1 } else { 0 };
        if is_full {
            sleep(Duration::from_millis(100));
        }
        full == 5
    });
    viewer
}

#[test]
fn what_waits_for_a_viewer_that_leaves_is_lost() {
    static LOST: Counter = Counter::new();
    let (listener, address) = listener();
    let port = Port::listen(listener).unwrap().count_lost(&LOST);
    let (mut to, _from) = port.split();
    let viewer = stuck_viewer(&mut to, address, &LOST);
    let before = LOST.get();
    drop(viewer);
    until(|| LOST.get() > before);
    sleep(Duration::from_millis(200));
    assert_eq!(LOST.get() - before, 257);
    // Nobody is there now, so nothing gets lost.
    wait_for(send(&mut to, b"1\0"));
    assert_eq!(LOST.get() - before, 257);
}

#[test]
fn what_waits_when_the_port_is_dropped_is_lost() {
    static LOST: Counter = Counter::new();
    let (listener, address) = listener();
    let port = Port::listen(listener).unwrap().count_lost(&LOST);
    let (mut to, from) = port.split();
    let _viewer = stuck_viewer(&mut to, address, &LOST);
    let before = LOST.get();
    drop((to, from));
    until(|| LOST.get() > before);
    sleep(Duration::from_millis(200));
    assert_eq!(LOST.get() - before, 257);
}

/// For a single connection, 4 frames wait, and another one is on its way.
#[test]
fn what_waits_for_a_single_connection_is_lost_with_the_port() {
    static LOST: Counter = Counter::new();
    let (listener, address) = listener();
    let port = Port::connect(address).unwrap().count_lost(&LOST);
    let (mut to, from) = port.split();
    let _program = listener.accept().unwrap();
    until(|| {
        let mut stuck = || is_stuck(pin!(send(&mut to, &frame(1, 32_768))));
        (0..5).all(|_| {
            sleep(Duration::from_millis(50));
            stuck()
        })
    });
    assert_eq!(LOST.get(), 0);
    drop((to, from));
    until(|| LOST.get() > 0);
    sleep(Duration::from_millis(200));
    assert_eq!(LOST.get(), 5);
}

#[test]
fn a_viewer_that_does_not_read_cannot_keep_the_port() {
    let (listener, address) = listener();
    let (mut to, _) = Port::listen(listener).unwrap().split();
    let mut viewer = TcpStream::connect(address).unwrap();
    viewer
        .set_read_timeout(Some(Duration::from_millis(5)))
        .unwrap();
    until(|| {
        wait_for(send(&mut to, b"1\0"));
        viewer.read(&mut [0; 1_024]).is_ok()
    });
    // More than the system takes, so the thread is stuck with one of them.
    for number in 0..1_000 {
        wait_for(send(&mut to, &frame(number, 32_768)));
        sleep(Duration::from_micros(100));
    }
    drop(to);
    sleep(Duration::from_secs(1));
    // The thread is gone, so there is an end behind what the system had taken.
    viewer.set_read_timeout(Some(LIMIT)).unwrap();
    let mut rest = vec![];
    viewer.read_to_end(&mut rest).unwrap();
    assert!(rest.len() < 200 * 32_768, "{}", rest.len());
}

#[test]
fn a_frame_that_was_cut_off_is_counted() {
    static LOST: Counter = Counter::new();
    let (listener, address) = listener();
    let port = Port::connect(address).unwrap().count_lost(&LOST);
    let (mut to, _from) = port.split();
    let (stream, _) = listener.accept().unwrap();
    // Until the system takes no more, and one is half sent.
    let start = Instant::now();
    let mut stuck_since = None;
    while stuck_since.is_none_or(|since: Instant| since.elapsed() < Duration::from_millis(500)) {
        assert!(start.elapsed() < LIMIT, "it takes everything");
        if is_stuck(pin!(send(&mut to, &frame(1, 32_768)))) {
            stuck_since.get_or_insert_with(Instant::now);
            sleep(Duration::from_millis(1));
        } else {
            stuck_since = None;
        }
    }
    assert_eq!(LOST.get(), 0);
    drop(stream);
    until(|| LOST.get() == 1);
}

/// A computer that is off does not answer. The system itself would wait for more than two minutes.
#[cfg(target_os = "linux")]
#[test]
fn a_call_without_an_answer_is_short() {
    use socket2::{Domain, Socket, Type};

    // If nobody accepts and there is no room for more, Linux ignores those who call.
    let full = Socket::new(Domain::IPV4, Type::STREAM, None).unwrap();
    let any: SocketAddr = "127.0.0.1:0".parse().unwrap();
    full.bind(&any.into()).unwrap();
    full.listen(0).unwrap();
    let address = full.local_addr().unwrap().as_socket().unwrap();
    let limit = Duration::from_millis(200);
    let calls = (0..10).map(|_| TcpStream::connect_timeout(&address, limit));
    let waiting: Vec<_> = calls.map_while(Result::ok).collect();
    assert!(waiting.len() < 10, "there is still room");

    let start = Instant::now();
    assert!(Port::connect(address).is_err());
    assert!(start.elapsed() < LIMIT, "{:?}", start.elapsed());
}

#[test]
fn somebody_who_hangs_up_is_not_called_all_the_time() {
    let (listener, address) = listener();
    let _port = Port::connect(address).unwrap();
    listener.set_nonblocking(true).unwrap();
    let (start, mut calls) = (Instant::now(), 0);
    while start.elapsed() < Duration::from_millis(1_500) {
        // Accepts and hangs up.
        calls += usize::from(listener.accept().is_ok());
        sleep(Duration::from_millis(1));
    }
    assert!((2..=3).contains(&calls), "{calls} calls");
}

fn sockets() -> [UdpSocket; 2] {
    let sockets = [(); 2].map(|()| UdpSocket::bind("127.0.0.1:0").unwrap());
    let addresses = sockets.each_ref().map(|s| s.local_addr().unwrap());
    sockets[0].connect(addresses[1]).unwrap();
    sockets[1].connect(addresses[0]).unwrap();
    sockets
}

#[test]
fn a_device_talks_over_udp() {
    let _alone = alone();
    let [device, program] = sockets();
    let port = Port::udp(device).unwrap();
    let program = move || talk(Client::connect(port::udp(program).unwrap(), &LAMP).unwrap());
    let (seen, level) = serve(port.split(), program);
    assert_in_order(&seen);
    assert_eq!(level, 8);
}

#[test]
fn a_datagram_is_not_lost_because_of_an_earlier_one() {
    let [device, program] = sockets();
    let address = program.local_addr().unwrap();
    let mut device = port::udp(device).unwrap();
    // Nobody is there, and the system hears of that.
    drop(program);
    device.write_all(b"early\0").unwrap();
    sleep(Duration::from_millis(100));
    let program = UdpSocket::bind(address).unwrap();
    program.set_read_timeout(Some(LIMIT)).unwrap();
    device.write_all(b"first\0second\0").unwrap();
    for expected in [&b"first\0"[..], b"second\0"] {
        let mut bytes = [0; 64];
        let size = program.recv(&mut bytes).unwrap();
        assert_eq!(&bytes[..size], expected);
    }
}

/// A network that loses every seventh datagram, in both directions.
#[test]
fn a_lost_datagram_is_a_gap() {
    let _alone = alone();
    let ([device, a], [b, program]) = (sockets(), sockets());
    let (up, down) = (
        (a.try_clone().unwrap(), b.try_clone().unwrap()),
        (b, a.try_clone().unwrap()),
    );
    for (from, to) in [up, down] {
        thread::spawn(move || {
            let mut bytes = [0; 2_048];
            for i in 1.. {
                let Ok(size) = from.recv(&mut bytes) else {
                    return;
                };
                // One frame each.
                let end = bytes[..size].iter().position(|byte| *byte == 0);
                assert_eq!(end, Some(size - 1));
                if i % 7 > 0 && to.send(&bytes[..size]).is_err() {
                    return;
                }
            }
        });
    }
    let port = Port::udp(device).unwrap();
    let program = move || {
        let mut lamp = Client::connect(port::udp(program).unwrap(), &LAMP).unwrap();
        let answer = lamp.ask(LAMP.level, &9, Duration::from_secs(9), |_| {});
        assert!(matches!(answer, Ok(Answer::Done(()))), "{answer:?}");
        let (mut frames, mut missing, mut seen) = (0, 0, vec![]);
        while seen.len() < 200 {
            let poll = lamp.poll(|event| {
                assert!(!matches!(event, Event::Damaged | Event::Started { .. }));
                if let Event::Missing(gap) = event {
                    missing += u32::from(*gap);
                }
                if let Some(light) = LAMP.light.read(event) {
                    frames += 1;
                    seen.push(light.value);
                }
            });
            poll.unwrap();
        }
        (seen, missing)
    };
    let ((seen, missing), level) = serve(port.split(), program);
    assert!(seen.is_sorted_by(|a, b| a < b));
    let skipped = seen[199] - seen[0] + 1 - 200;
    // Other frames get lost as well, such as descriptions.
    assert!(skipped > 20 && missing >= skipped, "{skipped}, {missing}");
    assert_eq!(level, 9);
}

/// `Port::udp` warns of this.
#[test]
fn swapped_datagrams_look_like_a_restart_for_up_to_a_second() {
    let _alone = alone();
    let (link, _) = device();
    let light = link.tx(LAMP.light);
    // The zeros at the end are empty frames.
    let mut bytes = vec![0; 200_000];
    {
        let mut running = pin!(link.run(&mut bytes[..]));
        for number in 0..400 {
            light.send(&Sample::new(embassy_time::Instant::now(), number));
            assert!(run_until_stalled(running.as_mut()).is_pending());
            MockDriver::get().advance(embassy_time::Duration::from_millis(5));
        }
    }
    let mut frames: Vec<_> = bytes.split_inclusive(|byte| *byte == 0).collect();
    frames.swap(100, 101);
    let (mut receiver, mut seen) = (Receiver::new(), vec![]);
    for frame in frames {
        receiver.feed(frame, |event| {
            seen.extend(LAMP.light.read(&event).map(|light| light.value));
        });
    }
    let gap = seen.windows(2).map(|pair| pair[1] - pair[0]).max();
    // 200 of them make a second.
    assert!((2..=200).contains(&gap.unwrap()), "{gap:?}");
    assert_eq!(seen.last(), Some(&399));
}

#[cfg(all(feature = "serial", target_os = "linux"))]
mod serial {
    use std::{fs, os::unix::fs::symlink, path::PathBuf};

    use serialport::{SerialPort as _, TTYPort};

    use super::*;

    /// A cable without hardware: what goes in here comes out at `path`.
    struct Cable {
        end: TTYPort,
        path: PathBuf,
    }

    impl Cable {
        fn plug(path: PathBuf) -> Self {
            let (mut end, mut other) = TTYPort::pair().unwrap();
            end.set_timeout(Duration::from_millis(20)).unwrap();
            other.set_exclusive(false).unwrap();
            let _ = fs::remove_file(&path);
            symlink(other.name().unwrap(), &path).unwrap();
            Self { end, path }
        }

        fn new(name: &str) -> Self {
            let name = format!("surf-{}-{name}", std::process::id());
            Self::plug(std::env::temp_dir().join(name))
        }

        fn path(&self) -> String {
            self.path.display().to_string()
        }
    }

    #[test]
    fn a_device_talks_over_a_serial_port() {
        let _alone = alone();
        let cable = Cable::new("device");
        let port = Port::serial(cable.path(), 115_200).unwrap();
        fs::remove_file(&cable.path).unwrap();
        let program = move || talk(Client::connect(cable.end, &LAMP).unwrap());
        let (seen, level) = serve(port.split(), program);
        assert_in_order(&seen);
        assert_eq!(level, 8);
    }

    #[test]
    fn a_client_talks_over_a_serial_port() {
        let mut cable = Cable::new("client");
        let mut port = port::serial(&cable.path(), 115_200).unwrap();
        fs::remove_file(&cable.path).unwrap();
        port.write_all(b"up\0").unwrap();
        let mut bytes = [0; 3];
        cable.end.read_exact(&mut bytes).unwrap();
        assert_eq!(bytes, *b"up\0");
        cable.end.write_all(b"\n\x03\0").unwrap();
        port.read_exact(&mut bytes).unwrap();
        // The system does not change what it carries.
        assert_eq!(bytes, *b"\n\x03\0");
        let start = Instant::now();
        assert!(port.read(&mut bytes).is_err());
        assert!(start.elapsed() < Duration::from_secs(1));
    }

    #[test]
    fn an_unplugged_cable_can_come_back() {
        let mut cable = Cable::new("unplugged");
        let (mut to, _from) = Port::serial(cable.path(), 115_200).unwrap().split();
        wait_for(send(&mut to, &frame(1, 20)));
        assert_eq!(read(&mut cable.end, 1, 20), [1]);

        let Cable { end, path } = cable;
        drop(end);
        sleep(Duration::from_millis(200));
        let mut cable = Cable::plug(path);
        wait_for(send(&mut to, &frame(2, 20)));
        assert_eq!(read(&mut cable.end, 1, 20), [2]);
        fs::remove_file(&cable.path).unwrap();
    }
}
