//! Balances a simulated pendulum on a cart, in real time.
//!
//! `cargo run --bin cartpole`. Somebody pushes the cart now and then, and after 15 seconds, the encoders
//! lose their connection. The controller is in `cartpole/`, and is the same on a chip.

use cartpole::{HALT, LOST, RIG, STEERING, State, start};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker, Timer};
use surf::{Pass, Rider, Sample, Sink, Source as _, launch};

/// Draws the rail, seen from the side: the cart as `#`, and the end of the pendulum as `o`.
fn draw(state: &State<f32>) -> String {
    const MIDDLE: f32 = 30.0;
    /// Characters per meter.
    const SCALE: f32 = 60.0;
    let mut rail = vec!['.'; 61];
    let mut put = |x: f32, what| {
        let place = (MIDDLE + x * SCALE).round().clamp(0.0, 60.0) as usize;
        rail[place] = what;
    };
    put(0.0, '|');
    put(state[0], '#');
    put(
        state[0] + cartpole::CART.length as f32 * state[2].sin(),
        'o',
    );
    rail.into_iter().collect()
}

/// Says why everything stopped.
struct Report;

impl Sink<Sample<cartpole::Fault>> for Report {
    async fn put(&mut self, fault: Sample<cartpole::Fault>) {
        println!(
            "motor off after {} ms: {:?}",
            fault.at.as_millis(),
            fault.value
        );
    }
}

#[embassy_executor::task]
async fn visitor() {
    for force in [4.0, -4.0, 6.0] {
        Timer::after_secs(4).await;
        println!("somebody pushes with {force} N");
        RIG.push(force);
        Timer::after_millis(100).await;
        RIG.push(0.0);
    }
    Timer::after_secs(3).await;
    println!("the encoders lose their connection");
    RIG.unplug();
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    RIG.place(State::new(0.1, 0.0, 0.15, 0.0));
    start(spawner);
    launch!(spawner, report = Rider::new(&HALT, Pass, Report));
    spawner.spawn(visitor().expect("it comes once"));

    let mut steering = STEERING.rx();
    let mut ticks = Ticker::every(Duration::from_millis(200));
    let mut decision = steering.next().await;
    println!("  time   angle   force");
    loop {
        if HALT.cause().is_none() {
            decision = steering.next().await;
        }
        let truth = RIG.truth();
        println!(
            "{:5.1} s  {:5.1}°  {:5.2} N  {}",
            Instant::now().as_millis() as f32 / 1e3,
            truth[2].to_degrees(),
            RIG.force(),
            draw(&truth)
        );
        if truth[2].abs() > LOST * 2.0 {
            let believed = decision.value.state[2].to_degrees();
            println!("It fell. The last thing the controller knew was {believed:.1}°.");
            std::process::exit(0);
        }
        ticks.next().await;
    }
}
