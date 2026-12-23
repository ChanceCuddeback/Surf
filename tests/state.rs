//! Values that hold: whoever listens knows the right one, whenever they come and whatever gets
//! lost.
#![cfg(all(feature = "std", feature = "stream"))]

use std::{
    cell::RefCell,
    collections::BTreeMap,
    convert::Infallible,
    pin::pin,
    rc::Rc,
    sync::{Mutex, MutexGuard, PoisonError},
    time::Instant as Host,
};

use embassy_time::{Duration, Instant, MockDriver};
use embedded_io_async::{ErrorType, Write};
use surf::{
    Pass, Rider, Sample, TICK_HZ,
    halt::Halt,
    link::{Event, Link, Receiver, Remote, Setting, State, Value},
    ops::map,
    replay::{run_for, run_until_stalled},
    stress::Rng,
};

surf::messages! {
    LAMP: Lamp {
        on: State<bool>,
        mood: State<Option<u16>> = "lamp/mood",
        level: Setting<f32>,
        /// Has the name of the setting on purpose.
        level_now: Stream<f32> = "level",
    }
}

type Desk = Link<2_048, 256, 8>;

fn leak<T>(value: T) -> &'static T {
    Box::leak(Box::new(value))
}

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// The mock clock is shared, so tests take turns.
fn clock() -> MutexGuard<'static, ()> {
    static TURN: Mutex<()> = Mutex::new(());
    let turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    MockDriver::get().reset();
    turn
}

/// Collects everything, without ever waiting.
#[derive(Clone, Default)]
struct Tape(Rc<RefCell<Vec<u8>>>);

impl ErrorType for Tape {
    type Error = Infallible;
}

impl Write for Tape {
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Infallible> {
        self.0.borrow_mut().extend(bytes);
        Ok(bytes.len())
    }

    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

/// Runs the link for `time`, as after connecting, and returns what it sends.
fn transmit(link: &Desk, time: Duration) -> Vec<u8> {
    let tape = Tape::default();
    let advance = |step| MockDriver::get().advance(step);
    assert!(run_for(pin!(link.run(tape.clone())), time, ms(10), advance).is_pending());
    tape.0.take()
}

/// What a program knows about the lamp.
#[derive(Debug, Default)]
struct Listener {
    receiver: Receiver,
    /// Everything that was news, with its time, by name. Settings have a `!`.
    news: BTreeMap<String, Vec<(f64, Value)>>,
    unchanged: BTreeMap<String, u32>,
}

impl Listener {
    fn hear(&mut self, bytes: &[u8]) {
        let (news, unchanged) = (&mut self.news, &mut self.unchanged);
        self.receiver.feed(bytes, |event| {
            let value = event.value();
            let (name, at) = match &event {
                Event::Sample { channel, at, .. } => (channel.name.clone(), at),
                Event::Setting { input, at, .. } => (format!("{}!", input.name), at),
                Event::Unchanged {
                    name, setting, now, ..
                } => {
                    let name = format!("{name}{}", if *setting { "!" } else { "" });
                    let (at, last) = news[&name].last().unwrap();
                    assert!(now >= at);
                    assert_eq!(Some(last), value.as_ref());
                    *unchanged.entry(name).or_default() += 1;
                    return;
                }
                Event::Started { .. } => {
                    news.clear();
                    return;
                }
                _ => return,
            };
            news.entry(name).or_default().push((*at, value.unwrap()));
        });
    }

    fn values(&self, name: &str) -> Vec<Value> {
        self.news[name].iter().map(|(_, v)| v.clone()).collect()
    }
}

#[test]
fn whoever_comes_late_learns_what_holds_and_since_when() {
    let _clock = clock();
    let link: &'static Desk = leak(Link::new(1));
    let (on, mood) = (leak(State::new(false)), leak(State::new(None)));
    link.show(LAMP.on, on);
    link.show(LAMP.mood, mood);
    let level = link.rx(LAMP.level, leak(Setting::<_>::new(0.5)));
    assert_eq!((on.get().value, level.get().value), (false, 0.5));

    let mut early = Listener::default();
    early.hear(&transmit(link, ms(500)));
    on.set(true);
    early.hear(&transmit(link, ms(20_000)));
    mood.set(Some(7));
    early.hear(&transmit(link, ms(10)));

    let (yes, no) = (Value::Bool(true), Value::Bool(false));
    assert_eq!(early.news["on"], [(0.0, no), (0.5, yes.clone())]);
    assert_eq!(early.news["level!"], [(0.0, Value::Number(0.5))]);
    let seven = Value::Number(7.0);
    assert_eq!(early.values("lamp/mood"), [Value::Empty, seven.clone()]);

    let mut late = Listener::default();
    late.hear(&transmit(link, ms(3_500)));
    assert_eq!(late.news["on"], [(0.5, yes)]);
    assert_eq!(late.news["lamp/mood"], [(20.5, seven)]);
    assert_eq!(late.news["level!"], [(0.0, Value::Number(0.5))]);
    // Once per second, and the first time it was news.
    assert_eq!(late.unchanged["on"], 3);
    assert_eq!(late.unchanged["level!"], 3);
}

#[test]
fn typed_reading_yields_news_only() {
    let _clock = clock();
    let link: &'static Desk = leak(Link::new(1));
    let on = link.show(LAMP.on, leak(State::new(true)));
    link.rx(LAMP.level, leak(Setting::<_>::new(0.5)));
    link.tx(LAMP.level_now)
        .send(&Sample::new(Instant::MIN, 9.0));
    let mut receiver = Receiver::new();
    let (mut ons, mut levels, mut streamed) = (vec![], vec![], vec![]);
    let mut hear = |bytes: &[u8]| {
        receiver.feed(bytes, |event| {
            ons.extend(LAMP.on.read(&event).map(|r| (r.at, r.value)));
            levels.extend(LAMP.level.read(&event).map(|r| (r.at, r.value)));
            streamed.extend(LAMP.level_now.read(&event).map(|r| r.value));
        });
    };
    hear(&transmit(link, ms(5_000)));
    on.set(false);
    hear(&transmit(link, ms(5_000)));
    assert_eq!(ons, [(0.0, true), (5.0, false)]);
    assert_eq!(levels, [(0.0, 0.5)]);
    assert_eq!(streamed, [9.0]);
}

#[test]
fn a_changed_setting_is_reported_to_everyone_at_once() {
    let _clock = clock();
    let link: &'static Desk = leak(Link::new(1));
    let level = Setting::<_>::new(0.5_f32).checked(|l| (0.0..=1.0).contains(l));
    let level = link.rx(LAMP.level, leak(level));
    // Two programs hear the same, and one of them sends.
    let (mut sender, mut other) = (Listener::default(), Listener::default());
    let mut remote = Remote::new();
    let (start, mut now) = (Host::now(), 0);
    let mut exchange = |remote: &mut Remote, rounds| {
        for _ in 0..rounds {
            let time = start + std::time::Duration::from_millis(now);
            now += 10;
            let mut to = remote.due(time);
            let _ = run_until_stalled(pin!(link.listen(&to[..], &mut [0; 128])));
            to.clear();
            let bytes = transmit(link, ms(10));
            let mut receiver = std::mem::take(&mut sender.receiver);
            receiver.feed(&bytes, |event| remote.hear(&event, time));
            sender.receiver = receiver;
            other.hear(&bytes);
        }
        other.news["level!"].last().unwrap().1.clone()
    };
    assert_eq!(exchange(&mut remote, 5), Value::Number(0.5));
    let limit = std::time::Duration::from_secs(1);
    for (sent, holds) in [(0.75, 0.75), (2.0, 0.75), (0.25, 0.25)] {
        let time = start + std::time::Duration::from_millis(50);
        remote.send(LAMP.level, &sent, limit, time).unwrap();
        assert_eq!(exchange(&mut remote, 20), Value::Number(holds));
        assert_eq!(f64::from(level.get().value), holds);
    }
}

/// A device changes its states at random while the connection fails and loses data.
#[test]
fn every_listener_ends_up_with_the_truth() {
    let _clock = clock();
    let (mut repaired, mut complete) = (0, 0);
    for seed in 0..300 {
        MockDriver::get().reset();
        let mut rng = Rng::new(seed);
        let mut chance = move |percent| rng.bits() % 100 < percent;
        let link: &'static Desk = leak(Link::new(1));
        let on = link.show(LAMP.on, leak(State::new(false)));
        let mood = link.show(LAMP.mood, leak(State::new(None)));
        let noise = link.tx(LAMP.level_now);
        // What was true, and since when.
        let mut truth = vec![(0.0, Value::Bool(false))];
        let (mut whole, mut lossy) = (Listener::default(), Listener::default());
        whole.hear(&transmit(link, ms(10)));
        let mut count = 0;
        for _ in 0..40 {
            for _ in 0..10 {
                MockDriver::get().advance(ms(1));
                let now = Instant::now();
                if chance(20) {
                    on.set(!on.get().value);
                    let at = now.as_ticks() as f64 / TICK_HZ as f64;
                    truth.push((at, Value::Bool(on.get().value)));
                }
                if chance(20) {
                    count += 1;
                    mood.set(Some(count));
                }
                noise.send(&Sample::new(now, 1.0));
            }
            let bytes = transmit(link, ms(30));
            whole.hear(&bytes);
            // Every frame can get lost.
            for frame in bytes.split_inclusive(|b| *b == 0) {
                if !chance(30) {
                    lossy.hear(frame);
                }
            }
        }
        // The buffer was large enough, so whoever hears everything knows every change.
        assert_eq!(link.lost(), 0);
        assert_eq!(whole.news["on"], truth, "seed {seed}");
        complete += truth.len();

        // Those who missed something, and those who come now, know it after a second.
        let before = lossy.news.get("on").and_then(|on| on.last().cloned());
        let mut late = Listener::default();
        let bytes = transmit(link, ms(1_010));
        lossy.hear(&bytes);
        late.hear(&bytes);
        for listener in [&whole, &lossy, &late] {
            assert_eq!(listener.news["on"].last(), truth.last(), "seed {seed}");
            let mood = f64::from(mood.get().value.unwrap());
            assert_eq!(
                listener.values("lamp/mood").last(),
                Some(&Value::Number(mood))
            );
            // Never the same news twice, and never something older again.
            for news in ["on", "lamp/mood"].map(|name| &listener.news[name]) {
                assert!(news.is_sorted_by(|a, b| a.0 < b.0), "seed {seed}: {news:?}");
            }
            assert!(listener.news["on"].iter().all(|news| truth.contains(news)));
        }
        assert_eq!(late.news["on"].len(), 1);
        repaired += u32::from(before.as_ref() != truth.last());
    }
    // All of this has to happen, or the test proves little.
    assert!(repaired > 30 && complete > 10_000, "{repaired}, {complete}");
}

#[test]
fn repeats_wait_behind_older_values() {
    let _clock = clock();
    let link: &'static Desk = leak(Link::new(1));
    let on = link.show(LAMP.on, leak(State::new(false)));
    // Nobody is connected yet, so these wait.
    let times = [1, 2, 3].map(|_| {
        MockDriver::get().advance(ms(100));
        on.set(!on.get().value);
        on.get().at
    });
    let mut listener = Listener::default();
    listener.hear(&transmit(link, ms(10)));
    let heard: Vec<_> = listener.news["on"].iter().map(|(at, _)| *at).collect();
    assert_eq!(heard, times.map(|at| at.as_millis() as f64 / 1e3));
}

#[test]
fn a_fault_can_be_a_state() {
    static HALT: Halt<u8, 0> = Halt::new();
    static FAULT: State<Option<u8>> = State::new(None);

    let _clock = clock();
    let rider = Rider::new(&HALT, map(Some), &FAULT);
    let mut run = pin!(rider.run());
    assert!(run_until_stalled(run.as_mut()).is_pending());
    assert_eq!(FAULT.get(), Sample::new(Instant::MIN, None));
    MockDriver::get().advance(ms(70));
    HALT.trip(4);
    HALT.trip(5);
    MockDriver::get().advance(ms(70));
    assert!(run_until_stalled(run.as_mut()).is_pending());
    assert_eq!(FAULT.get(), Sample::new(Instant::from_millis(70), Some(4)));
    // Only once, so that the rider does not run forever.
    assert_eq!(HALT.cause(), Some(4));
}

#[test]
fn a_rider_can_set_a_state_next_to_another_output() {
    static ON: State<bool> = State::new(false);
    static COPY: State<bool> = State::new(false);

    let _clock = clock();
    let input = [Sample::new(Instant::from_ticks(3), true)];
    let rider = Rider::new(surf::replay::Replay::new(input), Pass, (&ON, &COPY));
    let _ = run_until_stalled(pin!(rider.run()));
    assert_eq!((ON.get(), COPY.get()), (input[0], input[0]));
}

#[test]
fn a_change_of_a_setting_does_not_wait_for_the_next_repeat() {
    let _clock = clock();
    let link: &'static Desk = leak(Link::new(1));
    link.rx(LAMP.level, leak(Setting::<_>::new(0.5)));
    let tape = Tape::default();
    let mut run = pin!(link.run(tape.clone()));
    let (mut remote, mut other) = (Remote::new(), Listener::default());
    let now = Host::now();
    let mut exchange = |remote: &mut Remote, receiver: &mut Receiver| {
        let to = remote.due(now);
        let _ = run_until_stalled(pin!(link.listen(&to[..], &mut [0; 128])));
        assert!(run_until_stalled(run.as_mut()).is_pending());
        let bytes = tape.0.take();
        receiver.feed(&bytes, |event| remote.hear(&event, now));
        other.hear(&bytes);
        other.values("level!")
    };
    let mut receiver = Receiver::new();
    // The clock stands still, so nothing is repeated.
    exchange(&mut remote, &mut receiver);
    let limit = std::time::Duration::from_secs(1);
    remote.send(LAMP.level, &0.75, limit, now).unwrap();
    exchange(&mut remote, &mut receiver);
    let levels = exchange(&mut remote, &mut receiver);
    assert_eq!(levels, [0.5, 0.75].map(Value::Number));
}

#[test]
fn after_a_restart_everything_is_news_again() {
    let _clock = clock();
    let mut listener = Listener::default();
    for run in 1..=2 {
        MockDriver::get().reset();
        let link: &'static Desk = leak(Link::new(run));
        link.show(LAMP.on, leak(State::new(true)));
        link.rx(LAMP.level, leak(Setting::<_>::new(0.5)));
        listener.unchanged.clear();
        listener.hear(&transmit(link, ms(2_500)));
        assert_eq!(listener.news["on"].len(), 1);
        assert_eq!(listener.news["level!"].len(), 1);
        assert_eq!(listener.unchanged["on"], 2);
    }
}

/// A frame as the device builds it.
fn frame(sequence: u8, records: &[&[u8]]) -> Vec<u8> {
    let mut plain = vec![1, sequence, 0];
    plain.extend(records.concat());
    let mut sum = !0_u32;
    for byte in &plain {
        sum ^= u32::from(*byte);
        for _ in 0..8 {
            sum = (sum >> 1) ^ (0xEDB8_8320 * (sum & 1));
        }
    }
    plain.extend((!sum).to_le_bytes());
    let mut frame = cobs::encode_vec(&plain);
    frame.push(0);
    frame
}

/// An interrupt can change a state while the link is about to repeat the old value.
#[test]
fn a_repeat_that_was_overtaken_is_ignored() {
    let _clock = clock();
    let link: &'static Desk = leak(Link::new(1));
    link.show(LAMP.on, leak(State::new(false)));
    let mut listener = Listener::default();
    listener.hear(&transmit(link, ms(10)));
    // On since tick 5, but the repeat still says off since tick 0.
    let change: &[u8] = &[0, 0, 3, 0, 5, 0, 1];
    let old: &[u8] = &[255, 0, 5, 0, 8, 0, 0, 0, 0];
    let next: &[u8] = &[255, 0, 5, 0, 8, 0, 5, 0, 1];
    listener.hear(&frame(100, &[change, old, next]));
    assert_eq!(listener.values("on"), [false, true].map(Value::Bool));
    assert_eq!(listener.unchanged["on"], 1);
}

/// The format must not change by accident, because old recordings and programs use it.
#[test]
fn the_bytes_of_repeated_values_stay_the_same() {
    let _clock = clock();
    let link: &'static Desk = leak(Link::new(1));
    link.show("s", leak(State::new(Some(5_u8))));
    link.rx("i", leak(Setting::<_>::new(true)));
    let bytes = transmit(link, ms(10));
    let mut records = vec![];
    for frame in bytes.split(|b| *b == 0).filter(|f| !f.is_empty()) {
        let frame = cobs::decode_vec(frame).unwrap();
        assert_eq!(frame[0], 1, "the version of the format");
        records.push(frame[3..frame.len() - 4].to_vec());
    }
    // Channel 255, no codec, size, kind of message, number, time, its error, and the value.
    let setting = vec![255, 0, 5, 0, 9, 0, 0, 0, 1];
    let state = vec![255, 0, 6, 0, 8, 0, 0, 0, 1, 5];
    assert!(records.contains(&setting) && records.last() == Some(&state));
}

#[test]
#[should_panic = "the default of a setting does not pass its own check"]
fn a_default_has_to_pass_the_check() {
    let link: &'static Desk = leak(Link::new(1));
    link.rx(
        LAMP.level,
        leak(Setting::<_>::new(3.0).checked(|l| *l < 1.0)),
    );
}

#[test]
#[should_panic = "the value does not fit into a frame"]
fn a_state_has_to_fit_into_a_frame() {
    let link: &'static Desk = leak(Link::new(1));
    link.show("text", leak(State::new("x".repeat(300))));
}
