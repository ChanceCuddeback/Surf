//! Timing events on a mock clock. One test, because the clock is global.
#![cfg(feature = "std")]

use std::{pin::pin, task::Poll};

use embassy_futures::join::join;
use embassy_sync::blocking_mutex::raw::NoopRawMutex as M;
use embassy_time::{Duration, Instant, MockDriver, Timer};
use surf::{
    Either, InOrder, Pass, Rider, Sample, Sink, Source,
    replay::{Collect, run_until_stalled},
    time::{Sampler, Sensor, Watchdog, Watched},
    wave::{Overflow, Queue},
};

struct Counter(u32);

/// Takes 4 ms to convert a value.
struct Slow;

impl Sensor for Slow {
    type Value = ();

    async fn read(&mut self) {
        Timer::after_millis(4).await;
    }
}

impl Sensor for Counter {
    type Value = u32;

    async fn read(&mut self) -> u32 {
        self.0 += 1;
        self.0
    }
}

#[test]
fn sampler_keeps_time_and_watchdog_reports_silence() {
    let clock = MockDriver::get();
    let ms = Duration::from_millis;
    let (mut samples, mut seen) = (vec![], vec![]);
    let wave = Queue::<M, u32, 4>::new();
    {
        let sample = Rider::new(
            Sampler::every(ms(10), Counter(0)),
            Pass,
            Collect(&mut samples),
        );
        let watch = Rider::new(Watchdog::new(wave.rx(), ms(25)), Pass, Collect(&mut seen));
        let mut lineup = pin!(join(sample.run(), watch.run()));
        assert!(run_until_stalled(lineup.as_mut()).is_pending());
        for step in 1..=6 {
            clock.advance(ms(10));
            if step == 2 {
                let mut tx = wave.tx(Overflow::Block);
                assert!(run_until_stalled(pin!(tx.put(42))).is_ready());
            }
            assert!(run_until_stalled(lineup.as_mut()).is_pending());
        }
    }
    let expected: Vec<_> = (1..=6)
        .map(|n| Sample::new(Instant::from_millis(u64::from(n) * 10), n))
        .collect();
    assert_eq!(samples, expected);
    // The item at 20 ms moves the deadline to 45 ms, noticed at the 50 ms step.
    assert_eq!(seen, [Watched::Item(42), Watched::Silent]);

    // Same clock, now at 60 ms. `b` is silent, so `a` may go once it is 20 ms old.
    let (a, b) = (
        Queue::<M, Sample<u32>, 4>::new(),
        Queue::<M, Sample<u32>, 4>::new(),
    );
    let mut merged = InOrder::new(a.rx(), b.rx()).with_patience(ms(20));
    let mut poll = || match run_until_stalled(pin!(merged.next())) {
        Poll::Ready(Sample {
            at,
            value: Either::First(n),
            ..
        }) => Some(("a", at.as_millis(), n)),
        Poll::Ready(Sample {
            at,
            value: Either::Second(n),
            ..
        }) => Some(("b", at.as_millis(), n)),
        Poll::Pending => None,
    };
    let send = |wave: &Queue<M, Sample<u32>, 4>, at, value| {
        let sample = Sample::new(Instant::from_millis(at), value);
        assert!(run_until_stalled(pin!(wave.tx(Overflow::Block).put(sample))).is_ready());
    };
    send(&a, 60, 1);
    assert_eq!(poll(), None);
    clock.advance(ms(19));
    assert_eq!(poll(), None);
    clock.advance(ms(1));
    assert_eq!(poll(), Some(("a", 60, 1)));
    // Too late for its place in line, so it is dropped. The next one is fine.
    send(&b, 55, 2);
    send(&b, 70, 3);
    send(&a, 75, 4);
    assert_eq!(poll(), Some(("b", 70, 3)));

    // A slow reading happened somewhere in its 4 ms, so it is stamped in the middle.
    let start = Instant::now();
    let mut slow = Sampler::every(ms(10), Slow);
    let mut next = pin!(slow.next());
    for wait in [0, 10, 4] {
        clock.advance(ms(wait));
        match run_until_stalled(next.as_mut()) {
            Poll::Pending => assert!(wait != 4),
            Poll::Ready(sample) => {
                assert_eq!(sample, Sample::new(start + ms(12), ()).give_or_take(ms(2)));
            }
        }
    }
}
