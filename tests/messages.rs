//! Messages to a device: carried out at most once, whatever the connection and the device do.
#![cfg(all(feature = "std", feature = "stream"))]

use std::{
    cell::RefCell,
    collections::{BTreeMap, VecDeque},
    convert::Infallible,
    future::{pending, poll_fn},
    pin::{Pin, pin},
    rc::Rc,
    sync::{
        Arc, Mutex, MutexGuard, PoisonError,
        atomic::{AtomicBool, Ordering},
    },
    task::{Context, Poll, Wake, Waker},
};

use embassy_futures::join::join4;
use embassy_time::{Duration, Instant, MockDriver, Timer};
use embedded_io_async::{ErrorType, Read, Write};
use postcard_schema::Schema;
use serde::{Deserialize, Serialize};
use surf::{
    Pass, Rider, Sample, Sink, Source,
    def::{Setting as Defined, ToDevice},
    halt::{Halt, SafeState},
    link::{
        Answer, Commands, Event, InputKind, Link, Order, Receipt, Receiver, Refusal, Remote, Reply,
        SendError, Setting, Value,
    },
    replay::run_until_stalled,
    ride_fn,
    stress::Rng,
};

surf::messages! {
    DESK: Everything {
        valve: Command<Valve, Result<u8, Jammed>>,
        add: Command<(u8, u8), u16>,
        numbers: Command<u32>,
        gain: Setting<f32>,
        text: Setting<String>,
        slow: Command<u8, u8>,
        turn: Command<u8>,
        stop: Command<()>,
        turned: Command<u8, u8>,
        count: Command<u32, u32>,
        level: Setting<u32>,
    }
}

type Host = std::time::Instant;
type Std = std::time::Duration;

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

const fn std_ms(n: u64) -> Std {
    Std::from_millis(n)
}

/// The mock clock is shared, so tests take turns.
fn clock() -> MutexGuard<'static, ()> {
    static TURN: Mutex<()> = Mutex::new(());
    let turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    MockDriver::get().reset();
    MockDriver::get().advance(ms(1_234));
    turn
}

/// One direction of a serial port, as the device sees it.
#[derive(Clone, Default)]
struct Pipe(Rc<RefCell<VecDeque<u8>>>);

impl ErrorType for Pipe {
    type Error = Infallible;
}

impl Read for Pipe {
    async fn read(&mut self, to: &mut [u8]) -> Result<usize, Infallible> {
        poll_fn(|_| {
            let mut bytes = self.0.borrow_mut();
            let size = to.len().min(bytes.len());
            for (to, byte) in to.iter_mut().zip(bytes.drain(..size)) {
                *to = byte;
            }
            // Everything is polled all the time, so there is no need to wake anyone.
            if size == 0 {
                Poll::Pending
            } else {
                Poll::Ready(Ok(size))
            }
        })
        .await
    }
}

impl Write for Pipe {
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Infallible> {
        self.0.borrow_mut().extend(bytes);
        Ok(bytes.len())
    }

    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

type Device = Pin<Box<dyn Future<Output = ()>>>;

/// A device whose ports are connected to two pipes.
fn device<I: AsyncFnOnce(&'static Link<4_096>) + 'static>(
    to: &Pipe,
    from: &Pipe,
    inputs: I,
) -> Device {
    let link: &'static Link<4_096> = Box::leak(Box::new(Link::new(1)));
    let (mut to, from) = (to.clone(), from.clone());
    Box::pin(async move {
        let listen = async {
            let _ = link.listen(&mut to, &mut [0; 128]).await;
        };
        let send = async {
            link.run(from).await;
        };
        join4(inputs(link), listen, send, pending::<()>()).await;
    })
}

fn leak<T>(value: T) -> &'static T {
    Box::leak(Box::new(value))
}

/// A computer next to a device, with a perfect connection.
struct Desk {
    device: Device,
    to: Pipe,
    from: Pipe,
    receiver: Receiver,
    remote: Remote,
    now: Host,
    answers: BTreeMap<Receipt, Answer<Reply>>,
    /// Leaves the answers for the test.
    leave: bool,
    /// Another computer on the same wires.
    other: (Receiver, Remote),
}

impl Desk {
    fn new<I: AsyncFnOnce(&'static Link<4_096>) + 'static>(inputs: I) -> Self {
        let (to, from) = (Pipe::default(), Pipe::default());
        let mut desk = Self {
            device: device(&to, &from, inputs),
            to,
            from,
            receiver: Receiver::new(),
            remote: Remote::new(),
            now: Host::now(),
            answers: BTreeMap::new(),
            leave: false,
            other: (Receiver::new(), Remote::new()),
        };
        desk.run(5);
        desk
    }

    fn step(&mut self) {
        let _ = run_until_stalled(Pin::new(&mut self.device));
        let bytes: Vec<u8> = self.from.0.borrow_mut().drain(..).collect();
        let (remote, now) = (&mut self.remote, self.now);
        self.receiver.feed(&bytes, |event| remote.hear(&event, now));
        self.to.0.borrow_mut().extend(self.remote.due(now));
        let (receiver, remote) = &mut self.other;
        receiver.feed(&bytes, |event| remote.hear(&event, now));
        self.to.0.borrow_mut().extend(remote.due(now));
        while !self.leave
            && let Some((receipt, answer)) = self.remote.answer()
        {
            assert!(
                self.answers.insert(receipt, answer).is_none(),
                "two answers"
            );
        }
        MockDriver::get().advance(ms(1));
        self.now += std_ms(1);
    }

    fn run(&mut self, ms: u32) {
        (0..ms).for_each(|_| self.step());
    }

    fn send<D: ToDevice>(&mut self, to: D, value: &D::Value, ms: u64) -> Receipt
    where
        D::Value: Serialize,
    {
        let sent = self.remote.send(to, value, std_ms(ms), self.now);
        sent.unwrap_or_else(|error| panic!("{error}")).untyped()
    }

    /// Sends it and waits for the answer.
    fn ask<D: ToDevice>(&mut self, to: D, value: &D::Value, ms: u64) -> Answer<Reply>
    where
        D::Value: Serialize,
    {
        let receipt = self.send(to, value, ms);
        for _ in 0..20_000 {
            if let Some(answer) = self.answers.remove(&receipt) {
                return answer;
            }
            self.step();
        }
        panic!("no answer")
    }
}

fn result<R: serde::de::DeserializeOwned + Schema>(answer: &Answer<Reply>) -> R {
    match answer {
        Answer::Done(reply) => reply.read().expect("another type"),
        other => panic!("{other}"),
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
enum Valve {
    Open { percent: u8 },
    Close,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
struct Jammed {
    at: u8,
}

type Valves = Commands<Valve, Result<u8, Jammed>>;

#[test]
fn a_command_reaches_a_rider_and_gets_an_answer() {
    /// Remembers what it did.
    struct Actuator(Rc<RefCell<Vec<(Instant, Valve)>>>);
    impl Sink<Sample<Order<Valve, Result<u8, Jammed>>>> for Actuator {
        async fn put(&mut self, order: Sample<Order<Valve, Result<u8, Jammed>>>) {
            let at = order.at;
            let order = order.value;
            Timer::after(ms(30)).await;
            self.0.borrow_mut().push((at, order.value.clone()));
            let answer = match order.value {
                Valve::Open { percent: 101.. } => Err(Jammed { at: 100 }),
                Valve::Open { percent } => Ok(percent),
                Valve::Close => Ok(0),
            };
            order.answer(answer);
        }
    }

    let _clock = clock();
    let log = Rc::new(RefCell::new(vec![]));
    let actuator = Actuator(log.clone());
    let mut desk = Desk::new(async |link| {
        let valve = link.rx(DESK.valve, leak(Valves::new()));
        Rider::new(valve, Pass, actuator).run().await;
    });
    let inputs: Vec<_> = desk
        .remote
        .inputs()
        .map(|i| (i.name.clone(), i.kind))
        .collect();
    assert_eq!(inputs, [("valve".to_owned(), InputKind::Command)]);

    let sent_at = Instant::now();
    let answer = desk.ask(DESK.valve, &Valve::Open { percent: 40 }, 100);
    assert_eq!(result::<Result<u8, Jammed>>(&answer), Ok(40));
    assert!(Instant::now() - sent_at < ms(60), "it took too long");
    let answer = desk.ask(DESK.valve, &Valve::Open { percent: 120 }, 100);
    assert_eq!(
        result::<Result<u8, Jammed>>(&answer),
        Err(Jammed { at: 100 })
    );
    // Another type would be nonsense.
    let Answer::Done(reply) = &answer else {
        panic!()
    };
    assert_eq!(reply.read::<u8>(), None);
    assert!(matches!(reply.value(), Some(Value::Choice { name, .. }) if name == "Err"));

    // The timestamp is the time of arrival.
    let log = log.borrow();
    assert_eq!(log.len(), 2);
    assert!(log[0].0 >= sent_at && log[0].0 < sent_at + ms(10));
}

#[test]
fn a_function_can_serve_commands() {
    let _clock = clock();
    let mut desk = Desk::new(async |link| {
        let add: &'static Commands<(u8, u8), u16> = link.rx(DESK.add, leak(Commands::new()));
        add.serve(async |(a, b)| {
            Timer::after(ms(5)).await;
            u16::from(a) + u16::from(b)
        })
        .await;
    });
    for n in 0..100_u8 {
        assert_eq!(
            result::<u16>(&desk.ask(DESK.add, &(n, 200_u8), 100)),
            u16::from(n) + 200
        );
    }
}

#[test]
fn commands_are_carried_out_in_order() {
    let _clock = clock();
    let log = Rc::new(RefCell::new(vec![]));
    let seen = log.clone();
    let mut desk = Desk::new(async move |link| {
        let numbers: &'static Commands<u32> = link.rx(DESK.numbers, leak(Commands::new()));
        numbers
            .serve(async |n| {
                Timer::after(ms(3)).await;
                seen.borrow_mut().push(n);
            })
            .await;
    });
    let sent: Vec<_> = (0..50_u32)
        .map(|n| desk.send(DESK.numbers, &n, 2_000))
        .collect();
    desk.run(1_000);
    assert_eq!(*log.borrow(), (0..50).collect::<Vec<_>>());
    assert!(
        sent.iter()
            .all(|r| matches!(desk.answers[r], Answer::Done(_)))
    );
}

#[test]
fn a_setting_is_checked_and_the_newest_counts() {
    static GAIN: Setting<f32> = Setting::new(0.1).checked(|gain| (0.0..=2.0).contains(gain));

    let _clock = clock();
    let log = Rc::new(RefCell::new(vec![]));
    let seen = log.clone();
    let mut desk = Desk::new(async move |link| {
        let mut gain = link.rx(DESK.gain, &GAIN);
        loop {
            let gain = gain.next().await.value;
            seen.borrow_mut().push(gain);
        }
    });
    assert_eq!(GAIN.get(), Sample::new(Instant::MIN, 0.1));
    assert_eq!(
        desk.remote.inputs().next().unwrap().kind,
        InputKind::Setting
    );
    assert!(matches!(
        desk.ask(DESK.gain, &0.5_f32, 100),
        Answer::Done(_)
    ));
    for bad in [2.1, -0.1, f32::NAN, f32::INFINITY] {
        let answer = desk.ask(DESK.gain, &bad, 100);
        assert_eq!(answer, Answer::Refused(Refusal::NotAllowed));
    }
    assert_eq!(GAIN.get().value, 0.5);
    // Every message counts, even with the same value.
    assert!(matches!(
        desk.ask(DESK.gain, &0.5_f32, 100),
        Answer::Done(_)
    ));
    // Of several at once, only the last one is sent.
    let old = desk.send(DESK.gain, &1.0_f32, 100);
    let new = desk.send(DESK.gain, &1.5_f32, 100);
    desk.run(20);
    assert_eq!(desk.answers[&old], Answer::Refused(Refusal::Replaced));
    assert!(matches!(desk.answers[&new], Answer::Done(_)));
    // The rider does not get the default.
    assert_eq!(*log.borrow(), [0.5, 0.5, 1.5]);
}

#[test]
fn mistakes_are_noticed_before_anything_is_sent() {
    let _clock = clock();
    let mut desk = Desk::new(async |link| {
        link.rx(DESK.gain, leak(Setting::<f32>::new(1.0)));
        link.rx(DESK.text, leak(Setting::<_>::new(String::new())));
    });
    let now = desk.now;
    let mut send = |name, limit| {
        let name = Defined::<f32>::new(name);
        desk.remote.send(name, &1.0, limit, now)
    };
    assert_eq!(send("gian", std_ms(100)), Err(SendError::NoSuchInput));
    assert_eq!(send("gain", std_ms(0)), Err(SendError::BadLimit));
    assert_eq!(send("gain", std_ms(10_001)), Err(SendError::BadLimit));
    let error = desk
        .remote
        .send(Defined::<f64>::new("gain"), &1.0, std_ms(100), now)
        .unwrap_err();
    assert_eq!(
        error.to_string(),
        "gain: f32 on the device, f64 in this program"
    );
    // This one does not fit into the 128 bytes with which the device receives.
    let answer = desk.ask(DESK.text, &"x".repeat(128), 100);
    assert_eq!(answer, Answer::Refused(Refusal::TooLarge));
    // Bytes that are not checked here are checked there.
    let raw = |bytes: &[u8]| bytes.to_vec();
    for bytes in [raw(&[1, 2, 3]), raw(&[1, 2, 3, 4, 5]), vec![]] {
        let sent = desk.remote.send_bytes("gain", bytes, std_ms(100), desk.now);
        desk.run(20);
        assert_eq!(
            desk.answers[&sent.unwrap()],
            Answer::Refused(Refusal::Invalid)
        );
    }
}

#[test]
fn a_command_nobody_takes_is_never_carried_out() {
    let _clock = clock();
    let taken = Rc::new(RefCell::new(0));
    let count = taken.clone();
    let mut desk = Desk::new(async move |link| {
        let mut valve = link.rx(DESK.valve, leak(Valves::new()));
        // The rider is busy with something else for a second.
        Timer::after(ms(1_000)).await;
        loop {
            valve.next().await;
            *count.borrow_mut() += 1;
        }
    });
    let answer = desk.ask(DESK.valve, &Valve::Close, 300);
    assert_eq!(answer, Answer::Refused(Refusal::TooLate));
    desk.run(2_000);
    assert_eq!(*taken.borrow(), 0);
    // Taken and dropped without an answer.
    assert_eq!(desk.ask(DESK.valve, &Valve::Close, 300), Answer::Dropped);
    assert_eq!(*taken.borrow(), 1);
}

#[test]
fn a_full_inbox_is_asked_again() {
    let _clock = clock();
    let mut desk = Desk::new(async |link| {
        let slow: &'static Commands<u8, u8, 1> = link.rx(DESK.slow, leak(Commands::new()));
        slow.serve(async |n| {
            Timer::after(ms(400)).await;
            n
        })
        .await;
    });
    // Another computer is faster.
    let now = desk.now;
    desk.other
        .1
        .send(DESK.slow, &1_u8, std_ms(1_000), now)
        .unwrap();
    desk.run(20);
    // The only place is taken until then, and remembered until the time limit.
    let mine = desk.send(DESK.slow, &2_u8, 3_000);
    let next = desk.ask(DESK.slow, &3_u8, 3_100);
    assert_eq!(result::<u8>(&desk.other.1.answer().unwrap().1), 1);
    assert_eq!(result::<u8>(&desk.answers[&mine]), 2);
    assert_eq!(result::<u8>(&next), 3);

    // Until all of this is forgotten.
    desk.run(3_200);
    let now = desk.now;
    desk.other
        .1
        .send(DESK.slow, &4_u8, std_ms(1_000), now)
        .unwrap();
    desk.run(20);
    let answer = desk.ask(DESK.slow, &5_u8, 200);
    assert_eq!(answer, Answer::Refused(Refusal::TooLate));
}

#[test]
fn a_message_can_stop_the_device_but_not_start_it_again() {
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Fault {
        Remote,
    }

    struct Motor(Rc<RefCell<Vec<&'static str>>>);
    impl Sink<Sample<Order<u8>>> for Motor {
        async fn put(&mut self, order: Sample<Order<u8>>) {
            self.0.borrow_mut().push("running");
            Timer::after(ms(500)).await;
            order.value.answer(());
        }
    }
    impl SafeState for Motor {
        async fn make_safe(&mut self) {
            self.0.borrow_mut().push("off");
        }
    }

    let _clock = clock();
    let halt: &'static Halt<Fault, 1> = leak(Halt::new());
    let log = Rc::new(RefCell::new(vec![]));
    let motor = Motor(log.clone());
    let mut desk = Desk::new(async move |link| {
        let turn = link.rx(DESK.turn, leak(Commands::<u8>::new()));
        let stop = link.rx(DESK.stop, leak(Commands::<()>::new()));
        let decide = ride_fn(|order: Sample<Order<()>>| {
            order.value.answer(());
            Some(Fault::Remote)
        });
        join4(
            Rider::new(turn, Pass, motor).guarded_by(halt).run(),
            Rider::new(stop, decide, halt).run(),
            pending::<()>(),
            pending::<()>(),
        )
        .await;
    });
    let turn = desk.send(DESK.turn, &1_u8, 1_000);
    desk.run(50);
    assert_eq!(*log.borrow(), ["running"]);
    assert!(matches!(desk.ask(DESK.stop, &(), 1_000), Answer::Done(_)));
    desk.run(10);
    assert_eq!(*log.borrow(), ["running", "off"]);
    // The interrupted command says so, although nobody cared to answer it.
    assert_eq!(desk.answers[&turn], Answer::Dropped);
    // From now on, nothing turns it on again.
    let answer = desk.ask(DESK.turn, &1_u8, 300);
    assert_eq!(answer, Answer::Refused(Refusal::TooLate));
    assert_eq!(*log.borrow(), ["running", "off"]);
}

/// A motor that needs a computer to be there, as the docs recommend.
#[test]
fn a_guarded_rider_waits_for_the_first_value_and_then_for_the_next() {
    struct Motor(Rc<RefCell<Vec<Option<f32>>>>);
    impl Sink<Sample<f32>> for Motor {
        async fn put(&mut self, speed: Sample<f32>) {
            self.0.borrow_mut().push(Some(speed.value));
        }
    }
    impl SafeState for Motor {
        async fn make_safe(&mut self) {
            self.0.borrow_mut().push(None);
        }
    }

    let _clock = clock();
    let halt: &'static Halt<(), 1> = leak(Halt::new());
    let log = Rc::new(RefCell::new(vec![]));
    let motor = Motor(log.clone());
    let mut desk = Desk::new(async move |link| {
        let speed = link.rx(DESK.gain, leak(Setting::<f32>::new(0.0)));
        let rider = Rider::new(speed, Pass, motor).guarded_by(halt);
        rider.trip_if_idle(ms(500), ()).run().await;
    });
    // Nobody has asked for anything yet, so there is nothing to miss.
    desk.run(5_000);
    assert!(halt.cause().is_none() && log.borrow().is_empty());
    // Now it depends on the computer.
    for _ in 0..5 {
        let answer = desk.ask(DESK.gain, &1.5_f32, 100);
        assert!(matches!(answer, Answer::Done(_)));
        desk.run(200);
    }
    assert_eq!(*log.borrow(), [Some(1.5); 5]);
    desk.run(600);
    assert!(halt.cause().is_some());
    assert_eq!(log.borrow().last(), Some(&None));
}

#[test]
fn answers_wake_the_link() {
    struct Woken(AtomicBool);
    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::SeqCst);
        }
    }

    let _clock = clock();
    // On a chip, every one of these is a task with its own waker.
    let link: &'static Link<4_096> = leak(Link::new(1));
    let valve: &'static Commands<u8, u8> = link.rx(DESK.turned, leak(Commands::new()));
    let (to, from) = (Pipe::default(), Pipe::default());
    let mut buffer = [0; 128];
    let mut ear = to.clone();
    let mut listen = pin!(link.listen(&mut ear, &mut buffer));
    let mut run = pin!(link.run(from.clone()));
    let mut orders = valve;
    let mut next = Box::pin(async move { orders.next().await });
    let (mut receiver, mut remote, now) = (Receiver::new(), Remote::new(), Host::now());

    let flags = [(); 2].map(|()| Arc::new(Woken(AtomicBool::new(true))));
    let wakers = flags.clone().map(Waker::from);
    let mut run_woken = || {
        // Polls the link only if someone has woken it.
        let woken = flags[0].0.swap(false, Ordering::SeqCst);
        if woken {
            let _ = run.as_mut().poll(&mut Context::from_waker(&wakers[0]));
        }
        woken
    };
    while run_woken() {}
    let mut exchange = |remote: &mut Remote| {
        let bytes: Vec<u8> = from.0.borrow_mut().drain(..).collect();
        receiver.feed(&bytes, |event| remote.hear(&event, now));
        to.0.borrow_mut().extend(remote.due(now));
        let _ = run_until_stalled(listen.as_mut());
    };
    exchange(&mut remote);
    let receipt = remote.send(DESK.turned, &7_u8, std_ms(100), now).unwrap();
    assert!(
        next.as_mut()
            .poll(&mut Context::from_waker(&wakers[1]))
            .is_pending()
    );
    flags[1].0.store(false, Ordering::SeqCst);
    // Join, and then the command itself.
    for _ in 0..2 {
        exchange(&mut remote);
        assert!(
            run_woken(),
            "the link sleeps although there is something to say"
        );
        while run_woken() {}
    }
    assert!(flags[1].0.load(Ordering::SeqCst), "the rider sleeps");
    let Poll::Ready(order) = next.as_mut().poll(&mut Context::from_waker(&wakers[1])) else {
        panic!("no order")
    };
    order.value.answer(8);
    assert!(run_woken(), "the link sleeps although there is an answer");
    exchange(&mut remote);
    let (answered, answer) = remote.answer().unwrap();
    assert_eq!((answered, result::<u8>(&answer)), (receipt.untyped(), 8));
}

#[test]
fn garbage_does_nothing() {
    let _clock = clock();
    let rng = &mut Rng::new(9);
    let mut desk = Desk::new(async |link| {
        let valve = link.rx(DESK.valve, leak(Valves::new()));
        valve.serve(async |_| Ok(1)).await;
    });
    for _ in 0..3_000 {
        let size = rng.bits() % 300;
        let noise = (0..size).map(|_| (rng.bits() >> 5) as u8);
        desk.to.0.borrow_mut().extend(noise);
        desk.step();
    }
    let answer = desk.ask(DESK.valve, &Valve::Close, 1_000);
    assert_eq!(result::<Result<u8, Jammed>>(&answer), Ok(1));
}

/// Damages a stream. Bytes stay in order, except for echoes.
struct Weather {
    rng: Rng,
    /// What is on its way, and when it arrives.
    way: VecDeque<(u64, Vec<u8>)>,
    /// Frames that will come once more, much later.
    echoes: Vec<(u64, Vec<u8>)>,
    /// Nothing gets through before this.
    jam: u64,
    storm: bool,
    /// Whether there are echoes.
    echo: bool,
}

impl Weather {
    const fn new(seed: u64, echo: bool) -> Self {
        Self {
            rng: Rng::new(seed),
            way: VecDeque::new(),
            echoes: vec![],
            jam: 0,
            storm: true,
            echo,
        }
    }

    const fn chance(&mut self, one_in: u64) -> bool {
        self.storm && (self.rng.bits() >> 7).is_multiple_of(one_in)
    }

    const fn below(&mut self, n: u64) -> u64 {
        (self.rng.bits() >> 7) % n
    }

    /// Takes in what was sent at `now`, and returns what arrives.
    fn pass(&mut self, now: u64, mut bytes: Vec<u8>) -> Vec<u8> {
        if !bytes.is_empty() {
            if self.echo && self.chance(8) {
                let at = now + 1 + self.below(12_000);
                self.echoes.push((at, bytes.clone()));
            }
            if self.chance(12) {
                let i = self.below(bytes.len() as u64) as usize;
                bytes[i] ^= 1 << self.below(8);
            }
            if self.chance(12) {
                let i = self.below(bytes.len() as u64) as usize;
                bytes.truncate(i);
            }
            if !self.chance(10) {
                let delay = 1 + if self.storm { self.below(40) } else { 0 };
                self.way.push_back((now + delay, bytes));
            }
        }
        if self.chance(8_000) {
            self.jam = now + self.below(1_500);
        }
        let mut arrived = vec![];
        if now >= self.jam {
            while let Some((_, bytes)) = self.way.pop_front_if(|(at, _)| *at <= now) {
                arrived.extend(bytes);
            }
            let echoes = self.echoes.extract_if(.., |(at, _)| *at <= now);
            arrived.extend(echoes.flat_map(|(_, bytes)| bytes));
        }
        arrived
    }
}

/// What the device has carried out, by the number that the command carries.
type Done = Rc<RefCell<BTreeMap<u32, u32>>>;

fn stormy_device(
    to: &Pipe,
    from: &Pipe,
    done: &Done,
    last: &Rc<RefCell<u32>>,
    seed: u64,
) -> Device {
    let (done, last) = (done.clone(), last.clone());
    device(to, from, async move |link| {
        let count: &'static Commands<u32, u32, 3> = link.rx(DESK.count, leak(Commands::new()));
        let level = link.rx(
            DESK.level,
            leak(Setting::<u32>::new(1).checked(|n| !n.is_multiple_of(7))),
        );
        let rng = RefCell::new(Rng::new(seed));
        let work = count.serve(async |id| {
            *done.borrow_mut().entry(id).or_default() += 1;
            // Every other device sometimes takes longer than the time limit.
            let time = (rng.borrow_mut().bits() >> 7) % 300;
            let slow = seed.is_multiple_of(2) && time >= 270;
            Timer::after(ms(if slow { 5 * time } else { time / 10 })).await;
            id + 1
        });
        let watch = async {
            let mut level = level;
            loop {
                let value = level.next().await.value;
                assert!(!value.is_multiple_of(7), "not allowed");
                *last.borrow_mut() = value;
            }
        };
        join4(work, watch, pending::<()>(), pending::<()>()).await;
    })
}

/// Some computers and one device in bad weather. Returns how often each kind of answer came.
fn storm(seed: u64, restarts: bool) -> [u32; 4] {
    let rng = &mut Rng::new(seed);
    let (to, from) = (Pipe::default(), Pipe::default());
    let (done, last) = (Done::default(), Rc::new(RefCell::new(0)));
    let mut device = stormy_device(&to, &from, &done, &last, seed);
    // Six are more than the device can remember.
    let crowd = if seed.is_multiple_of(4) { 6 } else { 2 };
    let mut computers: Vec<_> = (1..=crowd)
        .map(|n| {
            // An echo from the device looks like a restart, so it stops almost everything.
            let weather =
                |m| Weather::new(seed * 100 + n * 2 + m, m == 0 || seed.is_multiple_of(5));
            (Receiver::new(), Remote::new(), weather(0), weather(1))
        })
        .collect();
    let mut sent = vec![BTreeMap::new(); computers.len()];
    let mut levels = BTreeMap::<Receipt, u32>::new();
    let mut newest = None;
    let (mut id, mut kinds, base) = (0, [0; 4], Host::now());
    let mut time = Std::ZERO;
    for now in 0..40_000_u64 {
        let calm = now > 30_000;
        if restarts && !calm && (rng.bits() >> 7).is_multiple_of(4_000) {
            // What is on its way, or in a driver's buffer, survives this.
            drop(device);
            from.0.borrow_mut().clear();
            MockDriver::get().reset();
            device = stormy_device(&to, &from, &done, &last, now);
        }
        let _ = run_until_stalled(Pin::new(&mut device));
        let bytes: Vec<u8> = from.0.borrow_mut().drain(..).collect();
        for (i, (receiver, remote, up, down)) in computers.iter_mut().enumerate() {
            up.storm = !calm;
            down.storm = !calm;
            let arrived = down.pass(now, bytes.clone());
            receiver.feed(&arrived, |event| remote.hear(&event, base + time));
            if now < 32_000 && (rng.bits() >> 7).is_multiple_of(200 * crowd) {
                id += 1;
                let limit = std_ms(20 + (rng.bits() >> 7) % 800);
                if let Ok(receipt) = remote.send(DESK.count, &id, limit, base + time) {
                    sent[i].insert(receipt.untyped(), id);
                }
            }
            if i == 0 && now < 32_000 && (rng.bits() >> 7).is_multiple_of(200) {
                id += 1;
                if let Ok(receipt) = remote.send(DESK.level, &id, std_ms(500), base + time) {
                    levels.insert(receipt.untyped(), id);
                    newest = Some(receipt.untyped());
                }
            }
            to.0.borrow_mut()
                .extend(up.pass(now, remote.due(base + time)));
            while let Some((receipt, answer)) = remote.answer() {
                if i == 0
                    && let Some(level) = levels.remove(&receipt)
                {
                    match answer {
                        Answer::Done(_) => assert!(!level.is_multiple_of(7)),
                        Answer::Refused(Refusal::NotAllowed) => assert!(level.is_multiple_of(7)),
                        _ => {}
                    }
                    if newest == Some(receipt) && matches!(answer, Answer::Done(_)) {
                        let _ = run_until_stalled(Pin::new(&mut device));
                        assert!(
                            *last.borrow() == level || restarts,
                            "seed {seed}: old level"
                        );
                    }
                    continue;
                }
                let id = sent[i].remove(&receipt).expect("answered twice");
                let times = done.borrow().get(&id).copied().unwrap_or(0);
                let (kind, right) = match &answer {
                    Answer::Done(reply) => (0, times == 1 && reply.read() == Some(id + 1)),
                    Answer::Refused(_) => {
                        // It must not happen later either.
                        done.borrow_mut().entry(id).or_insert(100);
                        (1, times == 0)
                    }
                    Answer::Dropped => (2, times == 1),
                    Answer::Unknown => (3, times <= 1),
                };
                assert!(
                    right,
                    "seed {seed}, command {id}: {answer}, but {times} times"
                );
                kinds[kind] += 1;
            }
        }
        // Not in step with the computer's clock, and never the same after a restart.
        let step = 500 + (rng.bits() >> 7) % 1_000;
        MockDriver::get().advance(Duration::from_micros(step));
        time += Std::from_micros(step);
    }
    // Everything has an answer in the end.
    assert!(
        sent.iter().all(BTreeMap::is_empty) && levels.is_empty(),
        "seed {seed}"
    );
    // 1 for those that were carried out, and 100 for those that were not.
    let done = done.borrow();
    assert!(
        done.values().all(|n| matches!(n, 1 | 100)),
        "seed {seed}: {done:?}"
    );
    kinds
}

#[test]
fn at_most_once_in_any_weather() {
    let _clock = clock();
    let mut total = [0; 4];
    let seeds = std::env::var("SEEDS").map_or(150, |n| n.parse().unwrap());
    for seed in 1..=seeds {
        MockDriver::get().reset();
        let kinds = storm(seed, !seed.is_multiple_of(3));
        total.iter_mut().zip(kinds).for_each(|(a, b)| *a += b);
    }
    let [done, refused, dropped, unknown] = total;
    println!("{done} done, {refused} refused, {dropped} dropped, {unknown} unknown");
    // All of it has to happen, or this proves little.
    assert!(done > 5_000 && refused > 500 && unknown > 50, "{total:?}");
    assert_eq!(dropped, 0);
}

#[test]
fn every_answer_goes_to_its_receipt() {
    let _clock = clock();
    let mut desk = Desk::new(async |link| {
        let turned = link.rx(DESK.turned, leak(Commands::<_, _>::new()));
        link.rx(DESK.level, leak(Setting::<u32>::new(0)));
        turned.serve(async |n| n * 2).await;
    });
    desk.leave = true;
    let (limit, now) = (std_ms(1_000), desk.now);
    let sent: Vec<_> = (1..=5)
        .map(|n| desk.remote.send(DESK.turned, &n, limit, now).unwrap())
        .collect();
    let level = desk.remote.send(DESK.level, &7, limit, now).unwrap();
    assert_eq!(desk.remote.answer_to(sent[0]), None);
    desk.run(100);
    // In any order, and each only once.
    for i in [3, 0, 4, 1, 2] {
        let expected = Some(Answer::Done((i as u8 + 1) * 2));
        assert_eq!(desk.remote.answer_to(sent[i]), expected);
        assert_eq!(desk.remote.answer_to(sent[i]), None);
    }
    assert_eq!(desk.remote.answer_to(level), Some(Answer::Done(())));

    // A program that never asks does not run out of memory.
    let now = desk.now;
    let send = |n| desk.remote.send(DESK.level, &n, limit, now).unwrap();
    let sent: Vec<_> = (0..1_501).map(send).collect();
    desk.run(1);
    assert_eq!(desk.remote.answer_to(sent[499]), None);
    let replaced = Some(Answer::Refused(Refusal::Replaced));
    assert_eq!(desk.remote.answer_to(sent[500]), replaced);
}

#[test]
fn a_viewer_that_never_sends_stays_silent() {
    let _clock = clock();
    let mut desk = Desk::new(async |link| {
        link.rx(DESK.gain, leak(Setting::<f32>::new(1.0)));
    });
    for _ in 0..3_000 {
        desk.step();
        assert!(desk.to.0.borrow().is_empty());
    }
    let _ = Event::Damaged;
}
