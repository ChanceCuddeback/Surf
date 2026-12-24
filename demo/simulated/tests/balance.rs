//! A simulated minute of balancing. One test, because there is one clock.

use std::time::{Duration, Instant};

use cartpole::LOST;
use simulated::balance;

#[test]
fn a_minute_is_short_and_always_the_same() {
    let ms = embassy_time::Duration::from_millis;
    let start = Instant::now();
    let states = balance(ms(5), ms(60_000));
    let took = start.elapsed();
    assert_eq!(states.len(), 6_000);
    // It takes 0.1 s or so, but this computer may be busy.
    assert!(took < Duration::from_secs(20), "{took:?}");

    for (i, state) in states.iter().enumerate() {
        let [place, _, angle, _] = state.value.into();
        // Two seconds after the start and after each push, it stands still in the middle.
        let since = state.at.as_millis() % 10_000;
        let limit = if since > 3_000 { 0.03 } else { 0.4 };
        assert!(place.abs() < limit && angle.abs() < limit, "{i}: {state:?}");
    }
    let pushed = states.iter().skip(1_000).map(|s| s.value[2].abs());
    assert!(pushed.fold(0.0, f32::max) > 0.03, "nobody pushed");

    // To the last bit.
    let bits = |states: Vec<surf::Sample<cartpole::State<f32>>>| {
        let states = states
            .into_iter()
            .map(|s| (s.at, s.value.map(f32::to_bits)));
        states.collect::<Vec<_>>()
    };
    assert_eq!(bits(states), bits(balance(ms(5), ms(60_000))));

    // The delay is not just for show.
    let late = balance(ms(60), ms(60_000));
    assert!(late.iter().any(|state| state.value[2].abs() > LOST));
}
