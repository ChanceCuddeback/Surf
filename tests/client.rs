//! A program that talks to a simulated device, through ports that behave as badly as real ones.
#![cfg(all(feature = "std", feature = "stream"))]

use std::{
    cell::RefCell,
    collections::VecDeque,
    future::poll_fn,
    io::{self, ErrorKind},
    pin::{Pin, pin},
    rc::Rc,
    sync::{Mutex, MutexGuard, PoisonError},
    task::Poll,
    time::Duration as Std,
};

use embassy_futures::join::join;
use embassy_time::{Duration, MockDriver};
use embedded_io_async::{ErrorKind as Fault, ErrorType};
use surf::{
    Sample,
    codec::Codec,
    def::Stream,
    link::{
        Answer, Client, ClientError, Commands, Disconnected, Event, Link, Refusal, Setting, State,
    },
    replay::run_until_stalled,
    stress::Rng,
};

surf::messages! {
    LAMP: Lamp {
        on: State<bool>,
        ticks: Stream<u32>,
        level: Setting<f32>,
        double: Command<u8, u16>,
        text: Command<[u32; 24], u32>,
    }
}

surf::messages! {
    NEWER: Newer {
        level: Setting<f64>,
        color: State<u8>,
    }
}

const SECOND: Std = Std::from_secs(1);

fn leak<T>(value: T) -> &'static T {
    Box::leak(Box::new(value))
}

/// The mock clock is shared, so tests take turns.
fn clock() -> MutexGuard<'static, ()> {
    static TURN: Mutex<()> = Mutex::new(());
    let turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    MockDriver::get().reset();
    turn
}

/// One direction of a cable, as the device sees it.
#[derive(Clone, Default)]
struct Pipe {
    bytes: Rc<RefCell<VecDeque<u8>>>,
    /// How the device finds out that the cable is gone.
    end: Rc<RefCell<Option<Result<(), Fault>>>>,
}

impl ErrorType for Pipe {
    type Error = Fault;
}

impl embedded_io_async::Read for Pipe {
    async fn read(&mut self, to: &mut [u8]) -> Result<usize, Fault> {
        // Everything is polled all the time, so there is no need to wake anyone.
        poll_fn(|_| {
            if let Some(end) = *self.end.borrow() {
                return Poll::Ready(end.map(|()| 0));
            }
            let mut bytes = self.bytes.borrow_mut();
            let size = to.len().min(bytes.len());
            for (to, byte) in to.iter_mut().zip(bytes.drain(..size)) {
                *to = byte;
            }
            if size == 0 {
                Poll::Pending
            } else {
                Poll::Ready(Ok(size))
            }
        })
        .await
    }
}

impl embedded_io_async::Write for Pipe {
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Fault> {
        if let Some(Err(error)) = *self.end.borrow() {
            return Err(error);
        }
        self.bytes.borrow_mut().extend(bytes);
        Ok(bytes.len())
    }

    async fn flush(&mut self) -> Result<(), Fault> {
        Ok(())
    }
}

type Desk = Link<4_096, 512, 8>;

struct Device {
    on: &'static State<bool>,
    level: &'static Setting<f32>,
    link: &'static Desk,
}

/// The computer's end of the cable. The device lives while someone reads from it.
struct Port {
    device: Pin<Box<dyn Future<Output = ()>>>,
    to: Pipe,
    from: Pipe,
    rng: Rng,
    /// Reads and writes until the cable breaks.
    left: u32,
    hangs_up: bool,
    /// How much time passes on the device with every read.
    pace: Duration,
}

impl Port {
    fn new(link: &'static Desk, inputs: impl Future<Output = ()> + 'static) -> Self {
        let (to, from) = (Pipe::default(), Pipe::default());
        let ends = (from.clone(), to.clone());
        let device = async move {
            join(link.connect(ends.0, ends.1), inputs).await;
        };
        Self {
            device: Box::pin(device),
            to,
            from,
            rng: Rng::new(3),
            left: u32::MAX,
            hangs_up: false,
            pace: Duration::from_millis(10),
        }
    }

    fn broken(&mut self) -> io::Result<()> {
        self.left = self.left.saturating_sub(1);
        if self.left == 0 {
            return Err(ErrorKind::ConnectionReset.into());
        }
        Ok(())
    }
}

impl io::Read for Port {
    fn read(&mut self, to: &mut [u8]) -> io::Result<usize> {
        if self.hangs_up {
            return Ok(0);
        }
        self.broken()?;
        MockDriver::get().advance(self.pace);
        // The client goes by real time, and must not fall too far behind the device.
        std::thread::sleep(Std::from_micros(self.pace.as_millis() * 20));
        let _ = run_until_stalled(pin!(&mut self.device));
        // Ports have their own ways to say that there is nothing.
        let nothing = [
            ErrorKind::TimedOut,
            ErrorKind::WouldBlock,
            ErrorKind::Interrupted,
        ];
        let dice = usize::try_from(self.rng.bits() % 300).unwrap();
        let mut bytes = self.from.bytes.borrow_mut();
        let size = bytes.len().min(to.len()).min(dice);
        if size == 0 {
            return Err(nothing[dice % 3].into());
        }
        for (to, byte) in to.iter_mut().zip(bytes.drain(..size)) {
            *to = byte;
        }
        Ok(size)
    }
}

impl io::Write for Port {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.broken()?;
        let size = bytes.len().min(7);
        self.to.bytes.borrow_mut().extend(&bytes[..size]);
        Ok(size)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn lamp() -> (Port, Device) {
    let link: &'static Desk = leak(Link::new(1));
    let on = link.show(LAMP.on, leak(State::new(false)));
    let level = Setting::<_>::new(0.5).checked(|level| *level <= 1.0);
    let level = link.rx(LAMP.level, leak(level));
    let ticks = link.tx(LAMP.ticks);
    let double = link.rx(LAMP.double, leak(Commands::<_, _>::new()));
    let text = link.rx(LAMP.text, leak(Commands::<_, _>::new()));
    let inputs = async move {
        ticks.send(&Sample::new(embassy_time::Instant::from_ticks(1), 77));
        join(
            double.serve(async |n| u16::from(n) * 2),
            text.serve(async |text| text[23]),
        )
        .await;
    };
    (Port::new(link, inputs), Device { on, level, link })
}

#[test]
fn a_program_hears_and_asks() {
    let _clock = clock();
    let (port, lamp) = lamp();
    let mut client = Client::connect(port, &LAMP).unwrap();

    // What came while connecting is not lost.
    let (mut on, mut ticks, mut starts) = (vec![], vec![], 0);
    let mut hear = |event: &Event<'_>| {
        on.extend(LAMP.on.read(event).map(|reading| reading.value));
        ticks.extend(LAMP.ticks.read(event).map(|reading| reading.value));
        starts += u32::from(matches!(event, Event::Started { .. }));
    };
    client.poll(&mut hear).unwrap();
    lamp.on.set(true);
    let answer = client.ask(LAMP.double, &21, SECOND, &mut hear).unwrap();
    assert_eq!(answer, Answer::Done(42));
    assert_eq!((on, ticks, starts), (vec![false, true], vec![77], 1));

    let receipt = client.send(LAMP.level, &0.75, SECOND).unwrap();
    let bad = client.send(LAMP.double, &100, SECOND).unwrap();
    for _ in 0..100 {
        client.poll(|_| {}).unwrap();
    }
    assert_eq!(client.answer_to(receipt), Some(Answer::Done(())));
    assert_eq!(client.answer_to(bad), Some(Answer::Done(200)));
    assert_eq!(client.answer_to(receipt), None);
    assert_eq!(lamp.level.get().value, 0.75);
    let answer = client.ask(LAMP.level, &2.0, SECOND, |_| {}).unwrap();
    assert_eq!(answer, Answer::Refused(Refusal::NotAllowed));
    assert_eq!(client.remote().inputs().count(), 3);
}

#[test]
fn messages_can_be_as_large_as_a_frame() {
    let _clock = clock();
    let (port, _lamp) = lamp();
    let mut client = Client::connect(port, &LAMP).unwrap();
    // 5 bytes per number, so 120 in total, and more than 128 with everything around it.
    let answer = client.ask(LAMP.text, &[u32::MAX; 24], SECOND, |_| {});
    assert_eq!(answer.unwrap(), Answer::Done(u32::MAX));
}

/// Leaves out the zeros at the end.
#[derive(Clone, Copy)]
struct Short;

impl Codec for Short {
    fn id(&self) -> u8 {
        200
    }

    fn encode(&self, data: &[u8], to: &mut [u8]) -> Option<usize> {
        let size = data
            .iter()
            .rposition(|byte| *byte != 0)
            .map_or(0, |i| i + 1);
        to.get_mut(..size)?.copy_from_slice(&data[..size]);
        Some(size)
    }

    fn decode(&self, block: &[u8], to: &mut [u8]) -> Option<()> {
        to.fill(0);
        to.get_mut(..block.len())?.copy_from_slice(block);
        Some(())
    }
}

#[test]
fn channels_can_use_a_codec_of_your_own() {
    let _clock = clock();
    for known in [true, false] {
        let (port, lamp) = lamp();
        let tx = lamp.link.tx::<[u8; 32]>("short").with(Short);
        let mut value = [0; 32];
        value[0] = 9;
        tx.send(&Sample::new(embassy_time::Instant::from_ticks(1), value));
        let mut client = Client::connect(port, &LAMP).unwrap();
        if known {
            client = client.with_codec(Short);
        }
        // It has arrived already, but nobody has looked at it yet.
        let mut heard = vec![];
        client
            .poll(|event| {
                heard.extend(Stream::<[u8; 32]>::new("short").read(event));
            })
            .unwrap();
        assert_eq!(
            heard.first().map(|reading| reading.value),
            known.then_some(value)
        );
    }
}

#[test]
fn another_version_is_explained() {
    let _clock = clock();
    let error = Client::connect(lamp().0, &NEWER).err().unwrap();
    let ClientError::Different(differences) = &error else {
        panic!("{error}");
    };
    assert_eq!(differences.len(), 2);
    let text = "the device has another version of the messages:\n  \
                level: f32 on the device, f64 in this program\n  \
                color: the device does not have it";
    assert_eq!(error.to_string(), text);
}

#[test]
fn what_cannot_be_sent_is_an_error() {
    let _clock = clock();
    let mut client = Client::connect(lamp().0, &LAMP).unwrap();
    let result = client.ask(LAMP.double, &1, 100 * SECOND, |_| {});
    let Err(ClientError::Send(error)) = result else {
        panic!("{result:?}");
    };
    assert_eq!(client.send(LAMP.double, &1, 100 * SECOND), Err(error));
}

#[test]
fn a_closed_connection_is_an_error_everywhere() {
    let _clock = clock();
    let (mut port, _lamp) = lamp();
    port.hangs_up = true;
    let result = Client::connect(port, &LAMP).err();
    assert!(matches!(result, Some(ClientError::Port(e)) if e.kind() == ErrorKind::UnexpectedEof));

    let another = lamp();
    let mut client = Client::connect(another.0, &LAMP).unwrap();
    client.port_mut().hangs_up = true;
    let error = client.poll(|_| {}).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::UnexpectedEof);
    let error = client.ask(LAMP.double, &1, SECOND, |_| {});
    assert!(matches!(error, Err(ClientError::Port(_))));
}

/// The cable breaks at every possible moment while a command is on its way.
#[test]
fn a_new_cable_continues_where_the_old_one_broke() {
    let _clock = clock();
    let (port, _lamp) = lamp();
    let mut client = Client::connect(port, &LAMP).unwrap();
    client.poll(|_| {}).unwrap();
    client.port_mut().pace = Duration::from_millis(2);
    for left in 1..=30 {
        let receipt = client.send(LAMP.double, &left, 10 * SECOND).unwrap();
        client.port_mut().left = left.into();
        let (mut answer, mut breaks) = (None, 0);
        while answer.is_none() || breaks == 0 {
            let result = client.poll(|event| {
                let started = matches!(event, Event::Started { .. });
                assert!(!started, "it is still the same device");
            });
            if let Err(error) = result {
                assert_eq!(error.kind(), ErrorKind::ConnectionReset);
                breaks += 1;
                // The device goes on. Only the cable is new, and what was in it is gone.
                let port = client.port_mut();
                port.to.bytes.borrow_mut().clear();
                port.from.bytes.borrow_mut().clear();
                port.left = u32::MAX;
            }
            answer = answer.or_else(|| client.answer_to(receipt));
        }
        let double = u16::from(left) * 2;
        assert_eq!(answer, Some(Answer::Done(double)), "after {left}");
        assert_eq!(breaks, 1);
    }
}

#[test]
fn the_device_knows_why_a_connection_ended() {
    let _clock = clock();
    let (port, lamp) = lamp();
    let ends = [
        (Some(Ok(())), Disconnected::Closed),
        (
            Some(Err(Fault::BrokenPipe)),
            Disconnected::Sending(Fault::BrokenPipe),
        ),
    ];
    for (end, reason) in ends {
        let (to, from) = (Pipe::default(), Pipe::default());
        let mut connection = pin!(lamp.link.connect(to.clone(), from.clone()));
        assert!(run_until_stalled(connection.as_mut()).is_pending());
        assert!(!to.bytes.borrow().is_empty());
        *from.end.borrow_mut() = end;
        if end == Some(Err(Fault::BrokenPipe)) {
            *to.end.borrow_mut() = end;
            // It notices with the next thing to say.
            lamp.on.set(true);
        }
        assert_eq!(run_until_stalled(connection), Poll::Ready(reason));
    }
    let from = Pipe::default();
    *from.end.borrow_mut() = Some(Err(Fault::NotConnected));
    let reason = run_until_stalled(pin!(lamp.link.connect(Pipe::default(), from)));
    let expected = Disconnected::<_, Fault>::Receiving(Fault::NotConnected);
    assert_eq!(reason, Poll::Ready(expected));
    drop(port);
}
