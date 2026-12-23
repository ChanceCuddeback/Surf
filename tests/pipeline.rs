//! Whole pipelines, driven by recorded data on the host.
#![cfg(feature = "std")]

use std::pin::pin;

use embassy_futures::join::{join, join3};
use embassy_sync::blocking_mutex::raw::NoopRawMutex as M;
use embassy_time::Instant;
use surf::{
    Either, Merge, Pass, RideExt, Rider, Sample, Sink, Source,
    ops::{Crossing, RollingMean, Threshold},
    replay::{Collect, Replay, run_until_stalled},
    ride_fn,
    wave::{Broadcast, Latest, NoSlots, Overflow, Queue},
};

fn recording(values: &[f32]) -> Vec<Sample<f32>> {
    (0..)
        .zip(values)
        .map(|(i, &v)| Sample::new(Instant::from_millis(i * 10), v))
        .collect()
}

fn block_on<F: Future>(f: F) -> F::Output {
    match run_until_stalled(pin!(f)) {
        std::task::Poll::Ready(out) => out,
        std::task::Poll::Pending => panic!("stalled"),
    }
}

#[test]
fn acquisition_operator_and_decision_are_separate_riders() {
    let raw = Broadcast::<M, Sample<f32>, 4, 2>::new();
    let avg = Broadcast::<M, Sample<f32>, 4, 1>::new();
    let (mut events, mut log) = (vec![], vec![]);
    let data = recording(&[1., 1., 1., 9., 9., 9., 1., 1., 1.]);

    {
        let acquire = Rider::new(
            Replay::new(data.clone()),
            Pass,
            raw.tx(Overflow::Block).unwrap(),
        );
        let store = Rider::new(raw.rx().unwrap(), Pass, Collect(&mut log));
        let filter = Rider::new(
            raw.rx().unwrap(),
            RollingMean::<f32, 3>::new(),
            avg.tx(Overflow::Block).unwrap(),
        );
        let decide = Rider::new(
            avg.rx().unwrap(),
            Threshold::new(3.0, 5.0),
            Collect(&mut events),
        );
        let lineup = join(
            join3(acquire.run(), filter.run(), decide.run()),
            store.run(),
        );
        assert!(run_until_stalled(pin!(lineup)).is_pending());
    }

    // Means are 1, 3.7, 6.3, 9, 6.3, 3.7, 1 starting at t = 20 ms.
    let ms = Instant::from_millis;
    assert_eq!(
        events,
        [
            Sample::new(ms(20), Crossing::Falling),
            Sample::new(ms(40), Crossing::Rising),
            Sample::new(ms(80), Crossing::Falling),
        ]
    );
    assert_eq!(log, data, "the logger sees every raw sample too");
    assert_eq!((raw.lost(), avg.lost()), (0, 0));
}

#[test]
fn logic_fuses_into_one_rider() {
    let mut out = vec![];
    {
        let logic = RollingMean::<f32, 2>::new().then(ride_fn(|s: Sample<f32>| Some(s.value)));
        let rider = Rider::new(
            Replay::new(recording(&[1., 3., 5.])),
            logic,
            Collect(&mut out),
        );
        assert!(run_until_stalled(pin!(rider.run())).is_pending());
    }
    assert_eq!(out, [2., 4.]);
}

#[test]
fn a_pair_of_sinks_both_receive() {
    let (mut a, mut b) = (vec![], vec![]);
    block_on((Collect(&mut a), Collect(&mut b)).put(7));
    assert_eq!((a, b), (vec![7], vec![7]));
}

#[test]
fn broadcast_drop_oldest_keeps_fresh_data_and_counts_losses() {
    let wave = Broadcast::<M, u32, 2, 1>::new();
    let mut tx = wave.tx(Overflow::DropOldest).unwrap();
    let mut rx = wave.rx().unwrap();
    block_on(async {
        for n in 1..=5 {
            tx.put(n).await;
        }
        assert_eq!((rx.next().await, rx.next().await), (4, 5));
    });
    assert_eq!(wave.lost(), 3);
}

#[test]
fn broadcast_drop_newest_keeps_old_data_and_counts_losses() {
    let wave = Broadcast::<M, u32, 2, 1>::new();
    let mut tx = wave.tx(Overflow::DropNewest).unwrap();
    let mut rx = wave.rx().unwrap();
    block_on(async {
        for n in 1..=5 {
            tx.put(n).await;
        }
        assert_eq!((rx.next().await, rx.next().await), (1, 2));
    });
    assert_eq!(wave.lost(), 3);
}

#[test]
fn block_waits_for_room() {
    let broadcast = Broadcast::<M, u32, 1, 1>::new();
    let _rx = broadcast.rx().unwrap();
    let mut tx = broadcast.tx(Overflow::Block).unwrap();
    block_on(tx.put(1));
    assert!(run_until_stalled(pin!(tx.put(2))).is_pending());

    let queue = Queue::<M, u32, 1>::new();
    let mut tx = queue.tx(Overflow::Block);
    block_on(tx.put(1));
    assert!(run_until_stalled(pin!(tx.put(2))).is_pending());
}

/// Polls futures like an executor with one task each, until all of them sleep. Returns how
/// many polls that took and how many finished, or `None` if they never sleep.
fn polls_until_asleep(
    mut tasks: Vec<std::pin::Pin<Box<dyn Future<Output = ()> + '_>>>,
) -> Option<(u32, usize)> {
    use std::{
        sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        },
        task::{Context, Poll, Waker},
    };
    struct Flag(AtomicBool);
    impl std::task::Wake for Flag {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::SeqCst);
        }
    }
    let flags: Vec<_> = tasks
        .iter()
        .map(|_| Arc::new(Flag(AtomicBool::new(true))))
        .collect();
    let mut done = vec![false; tasks.len()];
    for polls in 0..1_000 {
        let ready = |i: &usize| !done[*i] && flags[*i].0.swap(false, Ordering::SeqCst);
        let Some(i) = (0..tasks.len()).find(ready) else {
            return Some((polls, done.iter().filter(|done| **done).count()));
        };
        let waker = Waker::from(flags[i].clone());
        done[i] = matches!(
            tasks[i].as_mut().poll(&mut Context::from_waker(&waker)),
            Poll::Ready(())
        );
    }
    None
}

#[test]
fn idle_riders_on_one_queue_let_the_processor_sleep() {
    let wave = Queue::<M, u32, 1>::new();
    let receive = || async { _ = wave.rx().next().await };
    let idle: Vec<_> = (0..4).map(|_| Box::pin(receive()) as _).collect();
    assert_eq!(polls_until_asleep(idle), Some((4, 0)));

    // They wake up when something arrives. The receivers fall asleep before it is sent.
    let mut late: Vec<_> = (0..2).map(|_| Box::pin(receive()) as _).collect();
    late.extend((0..2).map(|_| Box::pin(async { wave.tx(Overflow::Block).put(1).await }) as _));
    assert_eq!(polls_until_asleep(late).unwrap().1, 4);

    // The same for senders that wait for room.
    block_on(wave.tx(Overflow::Block).put(0));
    let send = || async { wave.tx(Overflow::Block).put(1).await };
    let blocked: Vec<_> = (0..4).map(|_| Box::pin(send()) as _).collect();
    assert_eq!(polls_until_asleep(blocked), Some((4, 0)));

    // And they do wake up. One item is waiting, so three senders and four receivers all finish.
    let mut mixed: Vec<std::pin::Pin<Box<dyn Future<Output = ()>>>> = vec![];
    mixed.extend((0..3).map(|_| Box::pin(send()) as _));
    mixed.extend((0..4).map(|_| Box::pin(receive()) as _));
    let (_, finished) = polls_until_asleep(mixed).unwrap();
    assert_eq!(finished, 7);
    let empty = run_until_stalled(pin!(wave.rx().next())).is_pending();
    assert!(empty, "four items went in, and four came out");
}

#[test]
fn queue_delivers_each_item_once_and_applies_its_policy() {
    let wave = Queue::<M, u32, 2>::new();
    let (mut a, mut b) = (wave.rx(), wave.rx());
    block_on(async {
        for n in 1..=3 {
            wave.tx(Overflow::DropOldest).put(n).await;
        }
        assert_eq!((a.next().await, b.next().await), (2, 3));
        for n in 1..=3 {
            wave.tx(Overflow::DropNewest).put(n).await;
        }
        assert_eq!((a.next().await, b.next().await), (1, 2));
    });
    assert_eq!(wave.lost(), 2);
}

#[test]
fn latest_skips_stale_values() {
    let wave = Latest::<M, u32, 2>::new();
    let mut rx = wave.rx().unwrap();
    block_on(async {
        wave.tx().put(1).await;
        wave.tx().put(2).await;
        assert_eq!(rx.next().await, 2);
    });
    assert!(run_until_stalled(pin!(rx.next())).is_pending());
}

#[test]
fn slots_are_limited() {
    let wave = Broadcast::<M, u32, 2, 1>::new();
    let _tx = wave.tx(Overflow::Block).unwrap();
    let _rx = wave.rx().unwrap();
    assert_eq!(wave.tx(Overflow::Block).err(), Some(NoSlots));
    assert_eq!(wave.rx().err(), Some(NoSlots));
}

#[test]
fn merge_takes_turns_and_loses_nothing() {
    let (a, b) = (Queue::<M, u32, 4>::new(), Queue::<M, char, 4>::new());
    let mut both = Merge::new(a.rx(), b.rx());
    block_on(async {
        for n in 1..=3 {
            a.tx(Overflow::Block).put(n).await;
        }
        b.tx(Overflow::Block).put('x').await;
        let mut got = vec![];
        for _ in 0..4 {
            got.push(match both.next().await {
                Either::First(n) => n.to_string(),
                Either::Second(c) => c.to_string(),
            });
        }
        assert_eq!(got, ["1", "x", "2", "3"]);
    });
}
