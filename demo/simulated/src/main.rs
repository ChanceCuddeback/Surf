//! A simulated minute, with different delays: `cargo run -p simulated` in the `demo` folder.

use std::time::Instant;

use cartpole::LOST;
use embassy_time::Duration;
use simulated::balance;

fn main() {
    let minute = Duration::from_secs(60);
    println!(
        "Somebody pushes the cart every ten seconds. A command every 10 ms keeps the pendulum up."
    );
    println!("  delay   largest angle   took");
    for delay in [0, 5, 9, 20, 40] {
        let start = Instant::now();
        let states = balance(Duration::from_millis(delay), minute);
        let took = start.elapsed().as_millis();
        let angles = states.iter().skip(200).map(|state| state.value[2].abs());
        let angle = angles.fold(0.0, f32::max);
        if angle < LOST {
            println!("{delay:4} ms   {:11.1}°   {took} ms", angle.to_degrees());
        } else {
            println!("{delay:4} ms         it fell   {took} ms");
        }
    }
}
