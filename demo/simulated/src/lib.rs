//! The pendulum of `demo/cartpole` in simulated time: `cargo run -p simulated` in the `demo` folder.
//!
//! The controller is the same as on a chip, and runs in riders with timers. Only the clock belongs to the
//! simulation, so a minute takes a fraction of a second and ends the same way every time. To use a physics engine
//! instead, implement [`World`] for it, and read and move it in [`Encoders`] and [`Motor`].

use cartpole::{CART, Decision, FORCE, PERIOD, Reading, State, control, count};
use embassy_futures::{join::join, select::select};
use embassy_time::{Duration, Instant, Timer};
use skeg::sim::rk4;
use surf::{
    Pass, Rider, Sample, Sink,
    sim::{Sim, World},
    time::{Sampler, Sensor},
    wave::{Latest, Overflow, Queue},
};

/// From one state of the world to the next.
pub const STEP: Duration = Duration::from_millis(1);

/// A cart on a rail with a pendulum on it.
#[derive(Clone, Copy, Debug)]
pub struct Rig {
    /// Where everything is.
    pub state: State<f32>,
    /// What the motor does, in N.
    pub motor: f32,
    /// What somebody else does to the cart, in N.
    pub push: f32,
}

impl World for Rig {
    fn step(&mut self, time: Duration) {
        let force = self.motor + self.push;
        let seconds = time.as_micros() as f32 * 1e-6;
        self.state = rk4(|state| CART.rates(state, force), &self.state, seconds);
    }
}

/// The encoders of the rig.
#[derive(Clone, Debug)]
pub struct Encoders(pub Sim<Rig>);

impl Sensor for Encoders {
    type Value = Reading;

    async fn read(&mut self) -> Reading {
        self.0.with(|rig| count([rig.state[0], rig.state[2]]))
    }
}

/// The motor of the rig.
#[derive(Clone, Debug)]
pub struct Motor {
    /// What it moves.
    pub rig: Sim<Rig>,
    /// How long a chip needs from the reading to the command. The simulation does not know that by itself.
    pub delay: Duration,
}

impl Sink<Sample<Decision>> for Motor {
    async fn put(&mut self, decision: Sample<Decision>) {
        Timer::after(self.delay).await;
        let force = decision.value.force.clamp(-FORCE, FORCE);
        self.rig.with(|rig| rig.motor = force);
    }
}

/// Balances for `time`, while somebody pushes the cart every ten seconds. The commands come `delay` after the
/// readings. Returns the state after each period.
#[must_use]
pub fn balance(delay: Duration, time: Duration) -> Vec<Sample<State<f32>>> {
    let start = Rig {
        state: State::new(0.1, 0.0, 0.15, 0.0),
        motor: 0.0,
        push: 0.0,
    };
    let sim = Sim::new(start, STEP);
    let rig = sim.clone();
    sim.run(async move |_| {
        // Waves and riders of its own, so that this can run more than once. Usually they are launched, see
        // `tests/lineup.rs`.
        let readings = Queue::<_, 2>::new(Overflow::DropOldest);
        let steering = Latest::<_, 1>::new();
        let encoders = Encoders(rig.clone());
        let motor = Motor {
            rig: rig.clone(),
            delay,
        };
        let riders = join(
            Rider::new(Sampler::every(PERIOD, encoders), Pass, readings.tx()).run(),
            join(
                Rider::new(readings.rx(), control(), steering.tx()).run(),
                Rider::new(steering.rx(), Pass, motor).run(),
            ),
        );

        let mut seen = vec![];
        let story = async {
            while Instant::now() < Instant::MIN + time {
                Timer::after(PERIOD).await;
                let now = Instant::now();
                let pushed = now.as_millis() % 10_000 < 100 && now.as_secs() > 0;
                rig.with(|rig| {
                    rig.push = if pushed { 4.0 } else { 0.0 };
                    seen.push(Sample::new(now, rig.state));
                });
            }
        };
        select(riders, story).await;
        seen
    })
}
