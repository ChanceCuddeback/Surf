//! Clock sync, checked against simulated clocks whose true time is always known.

use embassy_time::{Duration, Instant};
use surf::{
    Either, Ride,
    clock::{ClockSpec, ClockSync, Fix, FixOutcome, Stamped, Synced},
};

const fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

struct Rng(u64);

impl Rng {
    /// A uniform number from `lo` to `hi`.
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        lo + (hi - lo) * (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }
}

/// Two real clocks. Local time is in microseconds, and neither is rounded.
struct World {
    rng: Rng,
    local: f64,
    counter: f64,
    hz: f64,
    bits: u32,
    /// Rate error, its limit, and the fastest it may change per microsecond.
    skew: f64,
    tolerance: f64,
    wander: f64,
}

impl World {
    fn new(seed: u64, hz: u32, bits: u32, tolerance_ppm: u32, wander_ppb: u32) -> Self {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let tolerance = f64::from(tolerance_ppm) * 1e-6;
        Self {
            local: rng.range(1e6, 1e9),
            counter: rng.range(0.0, 1e9),
            // One in three is as far off as it may be.
            skew: match rng.range(0.0, 6.0) as u32 {
                0 => -tolerance,
                1 => tolerance,
                _ => rng.range(-tolerance, tolerance),
            },
            wander: f64::from(wander_ppb) * 1e-15,
            hz: f64::from(hz),
            bits,
            tolerance,
            rng,
        }
    }

    /// Lets about `micros` pass while the rate wanders as fast as it is allowed to.
    fn pass(&mut self, micros: f64) {
        let change = self.rng.range(-1.0, 1.0).signum() * self.wander * micros;
        let next = (self.skew + change).clamp(-self.tolerance, self.tolerance);
        self.local += micros;
        // As in a datasheet: the frequency is off by this much, not the length of a tick.
        self.counter += micros * self.hz / 1e6 * (1.0 + f64::midpoint(self.skew, next));
        self.skew = next;
    }

    fn pass_up_to(&mut self, micros: f64) {
        let micros = self.rng.range(0.0, micros);
        self.pass(micros);
    }

    const fn ticks(&self) -> u64 {
        let ticks = self.counter as u64;
        if self.bits < 64 {
            ticks % (1 << self.bits)
        } else {
            ticks
        }
    }
}

const fn stamp(local: f64) -> Instant {
    Instant::from_micros(local as u64)
}

enum Message {
    Fix(Fix),
    /// A counter value, and the true local time when it was taken.
    Reading(u64, f64),
}

#[test]
fn the_bound_always_holds() {
    let mut checked = 0;
    for seed in 1..=400 {
        let mut pick = Rng(seed * 7919);
        let mut one_of = |options: &[u32]| options[pick.range(0.0, options.len() as f64) as usize];
        let hz = one_of(&[25_000, 32_768, 1_000_000, 8_000_000]);
        let bits = one_of(&[20, 24, 32, 64]);
        let tolerance = one_of(&[10, 100, 3_000, 50_000]);
        let wander = one_of(&[0, 5, 200, 10_000]);

        // Delays and pauses that a counter of this size can cope with.
        let rollover = 2_f64.powi(bits as i32) / f64::from(hz) * 1e6;
        let longest = (rollover / 10.0).min(20_000.0).floor();
        let shortest = (longest / 8.0).floor();
        let pause = (rollover / f64::from(tolerance) * 1e5).min(2e6);

        let mut world = World::new(seed, hz, bits, tolerance, wander);
        let mut spec = ClockSpec::new(hz, bits, tolerance);
        if seed % 4 != 0 {
            spec = spec.with_wander(wander);
        }
        let mut sync = ClockSync::new(spec);

        // Everything is delayed at random, so messages overtake each other.
        let mut inbox: Vec<(f64, Message)> = vec![];
        for _ in 0..1_500 {
            world.pass_up_to(pause);
            let (ticks, truth) = (world.ticks(), world.local);
            let arrival = truth + world.rng.range(shortest, longest);
            match world.rng.range(0.0, 10.0) as u32 {
                0 => {
                    let late = world.rng.range(0.0, 5.0);
                    let fix = Fix::one_way(ticks, stamp(truth + late), us(0)..=us(5));
                    inbox.push((arrival, Message::Fix(fix)));
                }
                1 => {
                    let sent = stamp(world.local);
                    world.pass_up_to(longest);
                    let arrived = world.ticks();
                    world.pass_up_to(longest);
                    let replied = world.ticks();
                    world.pass_up_to(longest);
                    let fix = Fix::exchange(sent, arrived, replied, stamp(world.local));
                    inbox.push((world.local, Message::Fix(fix)));
                }
                _ => {
                    let range = us(shortest as u64)..=us(longest as u64);
                    let fix = Fix::one_way(ticks, stamp(arrival), range);
                    inbox.push((arrival, Message::Fix(fix)));
                    inbox.push((arrival, Message::Reading(ticks, truth)));
                }
            }
        }
        inbox.sort_by(|a, b| a.0.total_cmp(&b.0));

        for (i, (arrival, message)) in inbox.iter().enumerate() {
            match message {
                Message::Fix(fix) => {
                    let expected = if i == 0 {
                        FixOutcome::Started
                    } else {
                        FixOutcome::Agreed
                    };
                    assert_eq!(sync.observe(fix), expected, "seed {seed}, message {i}");
                }
                Message::Reading(ticks, truth) => {
                    let near = stamp(arrival - f64::midpoint(shortest, longest));
                    let time = sync.local(*ticks, near).unwrap();
                    let error = (time.at.as_micros() as f64 - truth).abs();
                    assert!(
                        error <= time.error.as_micros() as f64,
                        "seed {seed}, message {i}: off by {error}, promised {:?}",
                        time.error
                    );
                    checked += 1;
                }
            }
        }
    }
    assert!(checked > 400_000, "only checked {checked}");
}

/// Feeds one sync pulse per second for `seconds`.
fn pulses(world: &mut World, sync: &mut ClockSync, seconds: u32) {
    for _ in 0..seconds {
        world.pass(1e6);
        let late = world.rng.range(0.0, 2.0);
        let fix = Fix::one_way(world.ticks(), stamp(world.local + late), us(0)..=us(2));
        assert_ne!(sync.observe(&fix), FixOutcome::Restarted);
    }
}

#[test]
fn a_slow_clock_that_warms_up_stays_within_the_bound() {
    // 5 % slow at first, and its frequency rises as fast as promised all the time. The length of its
    // ticks then changes 11 % faster than the frequency.
    let mut world = World::new(5, 1_000_000, 32, 50_000, 0);
    world.skew = -0.05;
    let rate = 100_000;
    let warm_up = |world: &mut World, micros: u32| {
        for _ in 0..micros / 1_000 {
            world.pass(1_000.0);
            world.skew += f64::from(rate) * 1e-12;
        }
    };
    let mut sync = ClockSync::new(ClockSpec::new(1_000_000, 32, 50_000).with_wander(rate));
    for _ in 0..20 {
        warm_up(&mut world, 1_000_000);
        let fix = Fix::one_way(world.ticks(), stamp(world.local), us(0)..=us(1));
        assert_ne!(sync.observe(&fix), FixOutcome::Restarted);
    }
    warm_up(&mut world, 30_000_000);
    let time = sync.local(world.ticks(), stamp(world.local)).unwrap();
    let error = (time.at.as_micros() as f64 - world.local).abs();
    let promised = time.error.as_micros() as f64;
    assert!(error <= promised, "off by {error}, promised {promised}");
}

#[test]
fn learning_the_rate_keeps_time_between_fixes() {
    // Two 50 ppm crystals at a steady temperature, then ten seconds without pulses.
    let holdover = |spec: ClockSpec| {
        let mut world = World::new(5, 1_000_000, 32, 100, 1);
        let mut sync = ClockSync::new(spec);
        pulses(&mut world, &mut sync, 120);
        let skew = sync.skew_ppm().unwrap();
        // A clock that is too fast has ticks that are too short.
        let longer = 1.0 / (1.0 + world.skew) - 1.0;
        assert!(skew.contains(&(longer * 1e6)), "{skew:?}");
        world.pass(10e6);
        let time = sync.local(world.ticks(), stamp(world.local)).unwrap();
        assert!((time.at.as_micros() as f64 - world.local).abs() <= time.error.as_micros() as f64);
        time.error
    };
    let spec = ClockSpec::new(1_000_000, 32, 100);
    let assumed = holdover(spec);
    let learned = holdover(spec.with_wander(1));
    assert!(assumed >= us(1_000), "100 ppm of 10 s, got {assumed:?}");
    assert!(learned <= us(5), "got {learned:?}");
}

#[test]
fn perfect_clocks_are_limited_only_by_their_resolution() {
    // No drift and no delay, so whole-microsecond stamps are the only source of error.
    let mut world = World::new(2, 8_000_000, 32, 0, 0);
    let mut sync = ClockSync::new(ClockSpec::new(8_000_000, 32, 0).with_wander(0));
    for _ in 0..1_000 {
        world.pass_up_to(1_000.0);
        let fix = Fix::one_way(world.ticks(), stamp(world.local), us(0)..=us(0));
        assert_ne!(sync.observe(&fix), FixOutcome::Restarted);
        let time = sync.local(world.ticks(), stamp(world.local)).unwrap();
        assert!((time.at.as_micros() as f64 - world.local).abs() <= time.error.as_micros() as f64);
    }
    let time = sync.local(world.ticks(), stamp(world.local)).unwrap();
    assert_eq!(time.error, us(1));
}

#[test]
fn stamped_data_alone_beats_the_arrival_time() {
    // Values wait 1 to 21 ms in a FIFO, so arrival times jitter by 20 ms.
    let mut world = World::new(9, 40_000, 24, 200, 1);
    let mut sync = ClockSync::new(ClockSpec::new(40_000, 24, 200).with_wander(1));
    let mut last = None;
    for _ in 0..5_000 {
        world.pass(25_000.0);
        let received = stamp(world.local + world.rng.range(1_000.0, 21_000.0));
        sync.observe(&Fix::one_way(world.ticks(), received, ms(1)..=ms(21)));
        last = sync.local(world.ticks(), received);
    }
    let time = last.unwrap();
    assert!(time.error < us(300), "got {:?}", time.error);
    assert!((time.at.as_micros() as f64 - world.local).abs() <= time.error.as_micros() as f64);
}

#[test]
fn the_readme_sensor_settles_within_its_limit() {
    // A 1 kHz sensor with a clock 0.6% off, whose FIFO is read every 7 ms.
    let mut world = World::new(7, 40_000, 24, 10_000, 0);
    world.skew = 6e-3;
    let mut synced = Synced::new(ClockSpec::new(40_000, 24, 10_000), ms(0)..=ms(8), ms(2));
    let (mut fifo, mut out) = (vec![], 0);
    for i in 1..=7_000 {
        world.pass(1_000.0);
        fifo.push((world.ticks(), world.local));
        if i % 7 == 0 {
            let received = stamp(world.local + 400.0);
            for (ticks, value) in fifo.drain(..) {
                if let Some(s) = synced.ride(Stamped {
                    ticks,
                    received,
                    value,
                }) {
                    let promised = s.timing.as_duration();
                    assert!(promised <= ms(2) && promised > us(0));
                    let error = (s.at.as_micros() as f64 - s.value).abs();
                    assert!(error <= promised.as_micros() as f64);
                    out += 1;
                }
            }
        }
    }
    assert!(out > 6_900, "{out}");
}

#[test]
fn a_restarted_sensor_is_noticed_at_once() {
    let mut world = World::new(3, 1_000_000, 32, 100, 1);
    let spec = ClockSpec::new(1_000_000, 32, 100).with_wander(1);
    let mut synced = Synced::new(spec, ms(0)..=ms(4), us(200));
    let mut good = [0, 0];
    for step in 0..4_000 {
        world.pass(5_000.0);
        if step == 2_000 {
            world.counter = 0.0;
        }
        let received = stamp(world.local + world.rng.range(0.0, 4_000.0));
        let stamped = Stamped {
            ticks: world.ticks(),
            received,
            value: world.local,
        };
        let Some(sample) = synced.ride(stamped) else {
            // The first reading after a restart must not come out with an old timestamp.
            continue;
        };
        assert_ne!(step, 2_000);
        assert!((sample.at.as_micros() as f64 - sample.value).abs() <= 200.0);
        good[step / 2_000] += 1;
    }
    assert!(good[0] > 1_500 && good[1] > 1_500, "{good:?}");
}

#[test]
fn a_clock_outside_its_spec_is_caught() {
    // Off by 4000 ppm while the datasheet claims 50.
    let mut world = World::new(8, 1_000_000, 32, 5_000, 0);
    world.skew = 4e-3;
    let mut sync = ClockSync::new(ClockSpec::new(1_000_000, 32, 50));
    let outcomes: Vec<_> = (0..5)
        .map(|_| {
            world.pass(1e6);
            sync.observe(&Fix::one_way(
                world.ticks(),
                stamp(world.local),
                us(0)..=us(2),
            ))
        })
        .collect();
    assert_eq!(outcomes[1..], [FixOutcome::Restarted; 4]);
}

#[test]
fn an_exchange_is_good_to_half_the_round_trip() {
    let mut sync = ClockSync::new(ClockSpec::new(1_000_000, 32, 0));
    assert_eq!(sync.local(0, Instant::from_millis(0)), None);
    // Sent at 10 000, handled remotely from 500 to 800, answered at 10 500.
    let at = Instant::from_micros;
    let fix = Fix::exchange(at(10_000), 500, 800, at(10_500));
    assert_eq!(sync.observe(&fix), FixOutcome::Started);
    // 300 of the 500 us were spent remotely. The other 200 are split evenly.
    let time = sync.local(800, at(10_500)).unwrap();
    assert!(time.at.as_micros().abs_diff(10_400) <= 1);
    assert!(time.error >= us(100) && time.error <= us(103), "{time:?}");
}

#[test]
fn rollover_survives_long_silence() {
    // 16 bits at 32 768 Hz roll over every 2 s. Stay silent for a minute.
    let mut world = World::new(4, 32_768, 16, 100, 0);
    let mut sync = ClockSync::new(ClockSpec::new(32_768, 16, 100));
    pulses(&mut world, &mut sync, 3);
    world.pass(60e6);
    let time = sync.local(world.ticks(), stamp(world.local)).unwrap();
    assert!((time.at.as_micros() as f64 - world.local).abs() <= time.error.as_micros() as f64);
    // After a day at 100 ppm the count could be off by whole turns. Better to say nothing.
    world.pass(86_400e6);
    assert_eq!(sync.local(world.ticks(), stamp(world.local)), None);
}

#[test]
fn precise_fixes_can_be_merged_in() {
    let mut world = World::new(6, 1_000_000, 32, 100, 0);
    let spec = ClockSpec::new(1_000_000, 32, 100).with_wander(0);
    let mut synced = Synced::new(spec, ms(0)..=ms(10), us(5));
    let mut reading = |world: &mut World| {
        world.pass(1_000.0);
        let (ticks, truth) = (world.ticks(), world.local);
        let received = stamp(truth + 5_000.0);
        let out = synced.ride(Either::Second(Stamped {
            ticks,
            received,
            value: truth,
        }));
        world.pass(1_000.0);
        let pulse = Fix::one_way(world.ticks(), stamp(world.local), us(0)..=us(1));
        let none: Option<surf::Sample<f64>> = synced.ride(Either::First(pulse));
        assert!(none.is_none());
        out
    };
    assert_eq!(reading(&mut world), None, "10 ms of doubt is too much");
    let sample = reading(&mut world).expect("the pulse settled it");
    assert!((sample.at.as_micros() as f64 - sample.value).abs() <= 5.0);
}

#[cfg(feature = "std")]
#[test]
fn a_foreign_clock_lines_up_with_a_local_sensor() {
    use surf::{
        Merge, Pass, Rider, Sample,
        align::{Align, Point},
        replay::{Collect, Replay, run_until_stalled},
        wave::{Overflow, Queue},
    };
    type Wave<T> = Queue<T, 4_096>;

    // Both watch the same ramp of 1 unit per second.
    let mut world = World::new(12, 1_000_000, 32, 300, 0);
    world.local = 1e6;
    let (mut local, mut remote, mut pulses) = (vec![], vec![], vec![]);
    for i in 0..1_000 {
        world.pass(7_000.0);
        let value = world.local / 1e6;
        local.push(Sample::new(stamp(world.local), value));
        let received = stamp(world.local + world.rng.range(0.0, 5_000.0));
        remote.push(Stamped {
            ticks: world.ticks(),
            received,
            value,
        });
        if i % 100 == 0 {
            pulses.push(Fix::one_way(
                world.ticks(),
                stamp(world.local),
                us(0)..=us(1),
            ));
        }
    }
    let translated = Wave::<Sample<f64>>::new(Overflow::Block);
    let mut rows = vec![];
    {
        let spec = ClockSpec::new(1_000_000, 32, 300).with_wander(0);
        let sync = Rider::new(
            Merge::new(Replay::new(pulses), Replay::new(remote)),
            Synced::new(spec, ms(0)..=ms(5), us(50)),
            translated.tx(),
        );
        let align = Align::every(
            ms(10),
            (
                Point::new(Replay::new(local), ms(8)),
                Point::new(translated.rx(), ms(8)),
            ),
        );
        let fuse = Rider::new(align, Pass, Collect(&mut rows));
        let lineup = embassy_futures::join::join(sync.run(), fuse.run());
        assert!(run_until_stalled(std::pin::pin!(lineup)).is_pending());
    }
    assert!(rows.len() > 600, "{}", rows.len());
    for row in rows {
        assert!((row.value.0 - row.value.1).abs() < 60e-6, "{row:?}");
    }
}
