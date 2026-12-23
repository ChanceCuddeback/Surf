//! The whole lineup in real time, as on a chip. There is one rig, so this is one test.

use std::{sync::mpsc, thread, time::Duration};

use cartpole::{Fault, HALT, RIG, STEERING, State, start};
use embassy_executor::{Executor, Spawner};
use embassy_time::{Instant, Timer, with_timeout};
use surf::Source as _;

#[embassy_executor::task]
async fn story(spawner: Spawner, done: mpsc::Sender<()>) {
    RIG.place(State::new(0.0, 0.0, 0.1, 0.0));
    start(spawner);

    Timer::after_secs(3).await;
    let state = RIG.truth();
    assert!(state[2].abs() < 0.03 && state[0].abs() < 0.03, "{state}");
    assert_eq!(HALT.cause(), None);

    // A command is never older than two periods.
    let mut steering = STEERING.rx();
    let decision = steering.next().await;
    assert!(Instant::now() - decision.at < cartpole::PERIOD * 2);

    // Somebody bumps into it.
    RIG.push(4.0);
    Timer::after_millis(100).await;
    RIG.push(0.0);
    Timer::after_secs(3).await;
    let state = RIG.truth();
    assert!(state[2].abs() < 0.03 && state[0].abs() < 0.03, "{state}");

    // The encoders die. The motor must not go on with the last command.
    RIG.place(State::new(0.05, 0.0, 0.1, 0.0));
    Timer::after_millis(30).await;
    assert!(RIG.force().abs() > 0.1, "{}", RIG.force());
    RIG.unplug();
    let limit = embassy_time::Duration::from_millis(100);
    let cause = with_timeout(limit, HALT.tripped()).await;
    assert_eq!(cause, Ok(Fault::Silence));
    assert_eq!(HALT.all_safe_within(limit).await, Ok(()));
    assert!(RIG.force().abs() < f32::EPSILON);
    done.send(()).unwrap();
}

#[test]
fn it_balances_and_stops_when_the_encoders_die() {
    let (done, finished) = mpsc::channel();
    // It never returns. A failed assertion ends its thread, and drops `done`.
    thread::spawn(|| {
        let executor = Box::leak(Box::new(Executor::new()));
        executor.run(|spawner| spawner.spawn(story(spawner, done).unwrap()));
    });
    finished
        .recv_timeout(Duration::from_secs(20))
        .expect("the story ends well");
}
