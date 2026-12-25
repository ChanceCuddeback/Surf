//! Balances a pendulum on a cart.
//!
//! ```text
//!              READINGS                 STEERING
//!  encoders ─────────────▶ estimate and ─────────▶ drive ──▶ motor
//!  100 Hz                  control      └────────▶ watch ──▶ HALT
//! ```
//!
//! Everything here runs on a computer and on a chip without a change: [`start`] launches the same
//! riders on both. Only the [rig](Rig) is simulated. For a real one, write a
//! [`Sensor`](surf::time::Sensor) for your encoders and a [`Sink`] with a [`SafeState`] for your motor
//! driver, and use them in its place.
//!
//! - `cargo run --bin cartpole` in the `demo` folder shows it.
//! - `cargo run -p simulated` does the same in simulated time, and its tests run all riders of this package.
//! - `boards/emulated` runs it on an emulated Cortex-M4F.
//!
//! It starts close to upright. [`Pilot`] can also swing the pendulum up from below, but it is not a rider yet.
//!
//! # How to adapt it
//!
//! 1. Measure your rig, and change [`CART`].
//! 2. Run the tests of this package. One tells you the new [`GAIN`]. Others try it with a pendulum that is
//!    heavier or longer than you think, and with a delay.
//! 3. Keep your hands off, and the power switch close.

#![no_std]

mod rig;
mod swing;

pub use rig::{Encoders, Motor, Rig, count};
pub use swing::{
    PLAN_PASSES, PLAN_STEP, PLAN_STEPS, Pilot, PilotState, Planner, RAIL, SwingUp, WATCH_PASSES,
    WINDOW, Watched, Watcher, planner, watcher,
};

use embassy_executor::Spawner;
use embassy_time::Duration;
use skeg::{
    feedback::{Lqg, StateFeedback, Steering},
    kalman::{Actuated, Estimate, Kalman, LinearMotion, LinearSensor},
    optimize::Number,
    real::Real,
};
use surf::{
    Pass, Ride, RideExt, Rider, Sample,
    control::Timed,
    halt::Halt,
    launch,
    nalgebra::{Matrix2, Matrix2x4, Matrix4, RowVector4, Vector1, Vector2, Vector4},
    ops::map,
    ride_fn,
    time::Sampler,
    wave::{Latest, Overflow, Queue},
};

/// What the rig is made of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cart {
    /// The mass of the cart in kg.
    pub cart: f64,
    /// The mass of the pendulum in kg, as if all of it were at its end.
    pub pendulum: f64,
    /// From the joint to that mass, in m.
    pub length: f64,
    /// How strongly the rail brakes the cart, in N for each m/s.
    pub friction: f64,
}

/// The rig that the controller is designed for.
pub const CART: Cart = Cart {
    cart: 0.5,
    pendulum: 0.1,
    length: 0.3,
    friction: 0.1,
};

/// From one reading to the next.
pub const PERIOD: Duration = Duration::from_millis(10);

/// The most that the motor can push, in N.
pub const FORCE: f32 = 5.0;

/// Beyond this angle in rad, nothing can be saved, so the motor is switched off. About 29°.
pub const LOST: f32 = 0.5;

/// How much force each element of the state takes: position, speed, angle and turning rate.
///
/// A test designs it in `f64` and compares it with this. That way, no chip has to spend time on it.
pub const GAIN: [f32; 4] = [-24.897, -17.885, -63.319, -10.303];

/// The smallest steps of the encoders: 0.1 mm, and a turn in 4096 parts.
pub const STEPS: [f32; 2] = [1e-4, core::f32::consts::TAU / 4096.0];

/// The state: position in m, speed in m/s, angle from upright in rad, and turning rate in rad/s. Both
/// positive values are on the same side.
pub type State<T> = Vector4<T>;

/// What the encoders say: the position and the angle.
pub type Reading = Vector2<f32>;

impl Cart {
    /// How fast the state changes under a force in N. It is exact also for a pendulum that hangs down.
    ///
    /// `T` is `f32`, `f64`, or a number with slopes for a plan.
    #[must_use]
    pub fn rates<S: Real, T: Number<S>>(&self, state: &State<T>, force: T) -> State<T> {
        let [cart, pendulum, length, friction, gravity] =
            [self.cart, self.pendulum, self.length, self.friction, 9.81]
                .map(surf::nalgebra::convert::<f64, S>);
        let [_, speed, angle, turning] = (*state).into();
        let (sin, cos) = angle.sin_cos();
        let pull = (turning * turning * length - cos * gravity) * sin * pendulum;
        let speeding = (force - speed * friction + pull) / (sin * sin * pendulum + cart);
        State::new(
            speed,
            speeding,
            turning,
            (sin * gravity - speeding * cos) / length,
        )
    }

    /// The matrices of `dx/dt = rates * x + input * force`, close to upright.
    #[must_use]
    pub fn close_to_upright(&self) -> (Matrix4<f64>, Vector4<f64>) {
        let Self {
            cart,
            pendulum,
            length,
            friction,
        } = *self;
        let gravity = 9.81;
        let rates = Matrix4::new(
            0.0,
            1.0,
            0.0,
            0.0, //
            0.0,
            -friction / cart,
            -pendulum * gravity / cart,
            0.0, //
            0.0,
            0.0,
            0.0,
            1.0, //
            0.0,
            friction / (cart * length),
            (cart + pendulum) * gravity / (cart * length),
            0.0,
        );
        let input = Vector4::new(0.0, 1.0 / cart, 0.0, -1.0 / (cart * length));
        (rates, input)
    }
}

/// The controller: a filter for the state, and a gain for the force.
pub type Balance = Lqg<f32, 4, 1, LinearSensor<f32, 4, 2>>;

/// Sets up the controller. It expects the pendulum within a few degrees of upright.
#[must_use]
pub fn balance() -> Balance {
    let (rates, input) = CART.close_to_upright();
    // Bumps on the rail and wind: random pushes on both speeds. Larger figures make the filter trust the
    // encoders more, and its model less.
    let bumps = Matrix4::from_diagonal(&Vector4::new(0.0, 0.01, 0.0, 0.1));
    // Rounding to steps scatters like noise with this variance.
    let noise = Matrix2::from_diagonal(&Vector2::from(STEPS).map(|step| step * step / 12.0));
    let encoders = Matrix2x4::new(
        1.0, 0.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0,
    );
    let start = Matrix4::from_diagonal(&Vector4::new(0.01, 0.01, 0.04, 0.04));
    let filter = Kalman::new(
        Actuated::new(LinearMotion::new(rates.cast(), bumps), input.cast()),
        LinearSensor::new(encoders, noise),
        Estimate::new(Vector4::zeros(), start),
    );
    Lqg::new(
        filter,
        StateFeedback::new(RowVector4::from(GAIN)).with_limit(FORCE),
    )
}

/// What the other riders hear of the controller after each reading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decision {
    /// For the motor, in N.
    pub force: f32,
    /// What the controller believes the state to be.
    pub state: State<f32>,
}

impl From<Steering<f32, 4, 1>> for Decision {
    fn from(steering: Steering<f32, 4, 1>) -> Self {
        Self {
            force: steering.command[0],
            state: steering.fused.estimate.mean,
        }
    }
}

/// From a reading to a decision, as logic for a rider.
#[must_use]
pub fn control() -> impl Ride<Sample<Reading>, Out = Sample<Decision>> {
    Timed::new(balance()).then(map(Decision::from))
}

/// Why the motor was switched off.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The pendulum leans too far to be saved.
    Fell,
    /// No command came for three periods, for whatever reason.
    Silence,
}

/// The simulated rig.
pub static RIG: Rig = Rig::new(CART);
/// Switches the motor off for good.
pub static HALT: Halt<Fault, 1> = Halt::new();
/// What the encoders say. One reader.
static READINGS: Queue<Sample<Reading>, 2> = Queue::new(Overflow::DropOldest);
/// What the controller decides. Only the newest counts. For the motor, the watch, and one more.
pub static STEERING: Latest<Sample<Decision>, 3> = Latest::new();

/// Launches all riders. Let go of the pendulum first, because they start at once.
///
/// # Panics
///
/// If it is called twice.
pub fn start(spawner: Spawner) {
    launch!(
        spawner,
        acquire = Rider::new(Sampler::every(PERIOD, RIG.encoders()), Pass, READINGS.tx(),)
    );
    launch!(
        spawner,
        steer = Rider::new(READINGS.rx(), control(), STEERING.tx())
    );
    launch!(
        spawner,
        drive = Rider::new(
            STEERING.rx(),
            map(|decision: Decision| Vector1::new(decision.force)),
            RIG.motor(),
        )
        .guarded_by(&HALT)
        .trip_if_idle(PERIOD * 3, Fault::Silence)
    );
    launch!(
        spawner,
        watch = Rider::new(
            STEERING.rx(),
            ride_fn(|decision: Sample<Decision>| {
                (decision.value.state[2].abs() > LOST).then_some(Fault::Fell)
            }),
            &HALT,
        )
    );
}
