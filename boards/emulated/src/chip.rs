//! The tests, one after the other. The first one that fails ends the program with an error.

use core::{cell::Cell, hint::black_box, panic::PanicInfo, pin::pin};

use cortex_m_semihosting::{
    debug::{self, EXIT_FAILURE, EXIT_SUCCESS},
    hprintln,
};
use critical_section::Mutex;
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use motion::attitude::{Attitude, AttitudeFilter, Brief, Noise};
use numbers::Rng;
use surf::{
    Counter, Pass, Ride, Rider, Sample, Sink, Source,
    control::Timed,
    halt::{Halt, SafeState},
    launch,
    ops::RollingMean,
    time::{Heard, Sampler, Sensor, Timeout},
    wave::{Broadcast, Overflow, Queue},
};

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// What the interrupt does, besides keeping the time.
#[derive(Clone, Copy)]
enum Strike {
    Nothing,
    /// Counts, and puts the next number into a wave.
    Send(u32),
    /// Trips a halt, once.
    Trip,
}

static STRIKE: Mutex<Cell<Strike>> = Mutex::new(Cell::new(Strike::Nothing));

fn strike(next: Strike) -> Strike {
    critical_section::with(|cs| STRIKE.borrow(cs).replace(next))
}

/// Comes 10 000 times per second, at any instruction.
pub fn interrupt() {
    match strike(Strike::Nothing) {
        Strike::Nothing => {}
        Strike::Send(n) => {
            BOTH.count();
            // The wave drops the oldest number if it is full, so it never waits.
            assert!(poll_once(pin!(NUMBERS.tx().put(n))).is_ready());
            strike(Strike::Send(n + 1));
        }
        Strike::Trip => {
            HALT.trip(Fault::Interrupt);
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let Some(chip) = cortex_m::Peripherals::take() else {
        panic!("somebody else has the timer");
    };
    crate::clock::start(chip.SYST);

    time_never_goes_back();
    riders_keep_time(spawner).await;
    interrupts_lose_nothing();
    an_interrupt_stops_an_actuator(spawner).await;
    silence_stops_an_actuator(spawner).await;
    numbers_are_the_same();
    measure();

    hprintln!("all is well after {} ms", Instant::now().as_millis());
    debug::exit(EXIT_SUCCESS);
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    hprintln!("{}", info);
    debug::exit(EXIT_FAILURE);
    loop {
        cortex_m::asm::wfi();
    }
}

fn time_never_goes_back() {
    // Long enough for the timer to start over a few hundred times.
    let start = Instant::now();
    let mut last = start;
    let mut reads = 0_u32;
    while last < start + ms(50) {
        let now = Instant::now();
        assert!(now >= last, "from {last:?} to {now:?}");
        assert!(now - last < Duration::from_micros(150), "a jump");
        last = now;
        reads += 1;
    }
    hprintln!("ok: time never goes back in {} looks at the clock", reads);
}

/// Counts how often it was read.
struct Counting(u32);

impl Sensor for Counting {
    type Value = u32;

    async fn read(&mut self) -> u32 {
        self.0 += 1;
        // Stops for good after a while.
        if self.0 > 50 {
            core::future::pending::<()>().await;
        }
        self.0
    }
}

async fn riders_keep_time(spawner: Spawner) {
    static RAW: Broadcast<Sample<u32>, 4, 1> = Broadcast::new(Overflow::Block);

    let mut heard = Timeout::new(RAW.rx(), ms(25));
    launch!(
        spawner,
        acquire = Rider::new(Sampler::every(ms(10), Counting(0)), Pass, RAW.tx())
    );
    let mut first: Option<Sample<u32>> = None;
    for i in 1..=50 {
        let Heard::Item(sample) = heard.next().await else {
            panic!("reading {i} is missing");
        };
        assert_eq!(sample.value, i);
        let first = *first.get_or_insert(sample);
        let due = first.at + ms(10) * (i - 1);
        let late = sample.at.saturating_duration_since(due);
        let early = due.saturating_duration_since(sample.at);
        assert!(late.max(early) < ms(1), "reading {i} is off");
    }
    let last = Instant::now();
    assert_eq!(heard.next().await, Heard::Silent);
    let silence = Instant::now() - last;
    assert!(silence >= ms(25) && silence < ms(26), "{silence:?}");
    hprintln!("ok: riders keep time, and notice a dead sensor");
}

/// Counted here and in the interrupt.
static BOTH: Counter = Counter::new();
static NUMBERS: Queue<u32, 8> = Queue::new(Overflow::DropOldest);

/// The interrupt fills a wave while this empties it. All depends on the critical sections.
fn interrupts_lose_nothing() {
    const ROUNDS: u32 = 200_000;
    let mut rx = NUMBERS.rx();
    let (mut received, mut newest) = (0_u32, None);
    let mut take = || {
        let mut any = false;
        while let core::task::Poll::Ready(n) = poll_once(pin!(rx.next())) {
            assert!(newest < Some(n), "{n} came after {newest:?}");
            newest = Some(n);
            received += 1;
            any = true;
        }
        any
    };
    strike(Strike::Send(0));
    for i in 0..ROUNDS {
        BOTH.count();
        take();
        // Now and then it has better things to do, so that the wave gets full.
        if i % 20_000 == 0 {
            cortex_m::asm::delay(50_000);
        }
    }
    let Strike::Send(sent) = strike(Strike::Nothing) else {
        panic!("the interrupt has stopped");
    };
    take();
    let lost = NUMBERS.lost();
    assert_eq!(received + lost, sent);
    assert_eq!(BOTH.get(), ROUNDS + sent);
    assert!(
        sent > 1_000 && lost > 0,
        "that proves nothing: {sent}, {lost}"
    );
    hprintln!(
        "ok: {} interrupts, {} items arrived, {} were lost and counted",
        sent,
        received,
        lost
    );
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Fault {
    Interrupt,
    Silence,
}

static HALT: Halt<Fault, 1> = Halt::new();

/// Remembers when it was made safe.
struct Motor(&'static Mutex<Cell<Option<Instant>>>);

impl Sink<u32> for Motor {
    async fn put(&mut self, _: u32) {
        // A slow bus.
        Timer::after(ms(1)).await;
    }
}

impl SafeState for Motor {
    async fn make_safe(&mut self) {
        critical_section::with(|cs| self.0.borrow(cs).set(Some(Instant::now())));
    }
}

fn stopped(motor: &Mutex<Cell<Option<Instant>>>) -> Option<Instant> {
    critical_section::with(|cs| motor.borrow(cs).get())
}

async fn an_interrupt_stops_an_actuator(spawner: Spawner) {
    static SPEED: Broadcast<u32, 4, 1> = Broadcast::new(Overflow::Block);
    static STOPPED: Mutex<Cell<Option<Instant>>> = Mutex::new(Cell::new(None));

    launch!(
        spawner,
        turn = Rider::new(SPEED.rx(), Pass, Motor(&STOPPED)).guarded_by(&HALT)
    );
    Timer::after(ms(5)).await;
    SPEED.tx().put(1).await;
    assert_eq!(stopped(&STOPPED), None);

    let armed = Instant::now();
    strike(Strike::Trip);
    assert_eq!(
        with_timeout(ms(5), HALT.tripped()).await,
        Ok(Fault::Interrupt)
    );
    assert_eq!(HALT.all_safe_within(ms(5)).await, Ok(()));
    let Some(stopped) = stopped(&STOPPED) else {
        panic!("it says that it is safe, but nobody has stopped the motor");
    };
    // The interrupt itself may take 100 µs to come.
    let after = stopped - armed;
    assert!(after < Duration::from_micros(200), "{after:?}");
    hprintln!(
        "ok: an interrupt stops an actuator within {} us",
        after.as_micros()
    );
}

async fn silence_stops_an_actuator(spawner: Spawner) {
    static SPEED: Broadcast<u32, 4, 1> = Broadcast::new(Overflow::Block);
    static STOPPED: Mutex<Cell<Option<Instant>>> = Mutex::new(Cell::new(None));
    static SILENCE: Halt<Fault, 1> = Halt::new();

    launch!(
        spawner,
        spin = Rider::new(SPEED.rx(), Pass, Motor(&STOPPED))
            .guarded_by(&SILENCE)
            .trip_if_idle(ms(20), Fault::Silence)
    );
    Timer::after(ms(1)).await;
    for speed in 0..5 {
        SPEED.tx().put(speed).await;
        Timer::after(ms(10)).await;
        assert_eq!(SILENCE.cause(), None);
    }
    let last = Instant::now() - ms(10);
    assert_eq!(
        with_timeout(ms(50), SILENCE.tripped()).await,
        Ok(Fault::Silence)
    );
    assert_eq!(SILENCE.all_safe_within(ms(5)).await, Ok(()));
    let after = stopped(&STOPPED).map(|at| at - last);
    assert!(after.is_some_and(|after| after < ms(23)), "{after:?}");
    hprintln!("ok: silence stops an actuator");
}

fn numbers_are_the_same() {
    assert_eq!(numbers::attitude(), numbers::ATTITUDE, "attitude");
    assert_eq!(numbers::kalman(), numbers::KALMAN, "kalman");
    assert_eq!(numbers::checks(), numbers::CHECKS, "checks");
    hprintln!("ok: filters and checks give the same numbers as on a computer");
}

/// Counts instructions. It is always the same number, because the emulator takes 32 ns for each.
fn instructions(what: &str, times: u16, mut work: impl FnMut(u16)) {
    let start = Instant::now();
    for i in 0..times {
        work(i);
    }
    let nanos = (Instant::now() - start).as_micros() * 1_000;
    hprintln!(
        "{:>7} instructions: {}",
        nanos / 32 / u64::from(times),
        what
    );
}

fn measure() {
    static HOP: Broadcast<Sample<f32>, 4, 1> = Broadcast::new(Overflow::Block);

    let mut rng = Rng(1);
    let readings: [_; 200] = core::array::from_fn(|i| numbers::imu(i as u16, &mut rng));
    let mut attitude = Timed::new(AttitudeFilter::<f32>::new(Noise::default()));
    instructions("a reading of 6 axes in AttitudeFilter", 200, |i| {
        black_box(attitude.ride(readings[usize::from(i)]));
    });
    let values: [Sample<f32>; 200] = core::array::from_fn(|i| numbers::at(i as u16, rng.number()));
    let mut kalman = numbers::position_filter();
    instructions("a reading in Kalman with 2 states", 200, |i| {
        black_box(kalman.ride(values[usize::from(i)]));
    });
    let mut mean = RollingMean::<f32, 16>::new();
    instructions("a reading in RollingMean with 16", 200, |i| {
        black_box(mean.ride(values[usize::from(i)]));
    });
    let mut monitor = numbers::monitor();
    instructions("a reading in checks with a window of 64", 200, |i| {
        monitor.check(&values[usize::from(i)], |warning| {
            black_box(warning);
        });
    });
    let (mut tx, mut rx) = (HOP.tx(), HOP.rx());
    instructions("a reading through a wave", 200, |i| {
        assert!(poll_once(pin!(tx.put(values[usize::from(i)]))).is_ready());
        assert!(poll_once(pin!(rx.next())).is_ready());
    });
    instructions("a look at the clock", 200, |_| {
        black_box(Instant::now());
    });
    for (what, bytes) in [
        ("AttitudeFilter", size_of_val(&attitude)),
        ("Sample<Attitude>", size_of::<Sample<Attitude<f32>>>()),
        ("Sample<Brief>", size_of::<Sample<Brief<f32>>>()),
        ("Kalman with 2 states", size_of_val(&kalman)),
        ("checks with a window of 64", size_of_val(&monitor)),
        ("a wave of 4 readings", size_of_val(&HOP)),
    ] {
        hprintln!("{:>7} bytes: {}", bytes, what);
    }
}
