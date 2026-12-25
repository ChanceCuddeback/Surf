//! The whole lineup of `demo/cartpole`, launched as on a chip. There is one rig, so this is one test.

use std::{env, process::Command};

use cartpole::{Fault, HALT, RIG, STEERING, State, start};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use surf::{Source as _, sim::Sim};

/// Set for the program that repeats the story.
const AGAIN: &str = "SURF_AGAIN";

/// Returns every bit of what happened.
async fn story(spawner: Spawner) -> Vec<u32> {
    let mut seen = vec![];
    let mut look = || {
        let state = RIG.truth();
        seen.extend(state.iter().map(|x| x.to_bits()));
        state
    };
    RIG.place(State::new(0.0, 0.0, 0.1, 0.0));
    start(spawner);

    for _ in 0..300 {
        Timer::after_millis(10).await;
        look();
    }
    let state = look();
    assert!(state[2].abs() < 0.03 && state[0].abs() < 0.03, "{state}");
    assert_eq!(HALT.cause(), None);

    // The newest command belongs to the newest reading. Computing takes no time here.
    let mut steering = STEERING.rx();
    let _ = steering.next().await;
    let decision = steering.next().await;
    assert_eq!(decision.at, Instant::now());

    // Somebody bumps into it.
    RIG.push(4.0);
    Timer::after_millis(100).await;
    assert!(look()[2].abs() > 0.03, "it did not notice");
    RIG.push(0.0);
    Timer::after_secs(3).await;
    let state = look();
    assert!(state[2].abs() < 0.03 && state[0].abs() < 0.03, "{state}");

    // The encoders die. The motor must not go on with the last command.
    RIG.place(State::new(0.05, 0.0, 0.1, 0.0));
    Timer::after_millis(30).await;
    look();
    assert!(RIG.force().abs() > 0.1, "{}", RIG.force());
    RIG.unplug();
    let limit = Duration::from_millis(100);
    let unplugged = Instant::now();
    let cause = with_timeout(limit, HALT.tripped()).await;
    assert_eq!(cause, Ok(Fault::Silence));
    // Three periods after the last command.
    assert!(Instant::now() - unplugged <= cartpole::PERIOD * 3);
    assert_eq!(HALT.all_safe_within(limit).await, Ok(()));
    assert!(RIG.force().abs() < f32::EPSILON);
    look();
    seen
}

#[test]
fn it_balances_and_stops_when_the_encoders_die() {
    // The rig looks at the clock by itself.
    let seen = Sim::new((), Duration::from_millis(1)).run(story);
    let seen = format!("bits: {seen:x?}");
    println!("{seen}");

    // Riders can be launched once per program, so another one repeats it.
    if env::var_os(AGAIN).is_none() {
        let mut again = Command::new(env::current_exe().unwrap());
        let output = again.arg("--nocapture").env(AGAIN, "1").output().unwrap();
        let output = String::from_utf8(output.stdout).unwrap();
        assert!(output.contains(&seen), "it went differently: {output}");
    }
}
