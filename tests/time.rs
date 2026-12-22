//! Timing events on a mock clock. One test, because the clock is global.
#![cfg(feature = "std")]

use std::pin::pin;

use embassy_futures::join::join;
use embassy_sync::blocking_mutex::raw::NoopRawMutex as M;
use embassy_time::{Duration, Instant, MockDriver};
use surf::{
    Pass, Rider, Sample, Sink,
    replay::{Collect, run_until_stalled},
    time::{Sampler, Sensor, Watchdog, Watched},
    wave::{Overflow, Queue},
};

struct Counter(u32);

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
}
