//! Swings the pendulum up from hanging down, on a rail that ends.
//!
//! No gain can do that: the cart first has to go the wrong way. So it plans. Every 25 ms, it looks 0.75 s
//! ahead, does the first step of the best plan, and plans again.
//!
//! A plan needs the whole state, and the encoders only see half of it. So [`Watcher`] first finds the state
//! that explains the last readings best. [`Pilot`] does both.
//!
//! It is only the logic yet, and no rider: a plan takes a small chip long, and nothing else would run
//! meanwhile. `boards/emulated` counts how long.

use surf::{
    nalgebra::{Matrix4, Vector1, Vector2, convert},
    skeg::{
        Controller, Elapsed,
        kalman::Estimate,
        optimize::{
            Mhe, Mpc, Number, Observed, Seen, Task,
            sets::{Range, Set},
        },
        real::Real,
        sim::rk4,
    },
};

use crate::{CART, FORCE, STEPS, State};

/// The rail goes this far to both sides, in m.
///
/// Make it shorter than the real one. If the pendulum is 10 to 20 % off from [`CART`], the cart can go up to
/// 25 cm too far while it swings up.
pub const RAIL: f64 = 0.4;

/// How long a step of the plan is, in s.
///
/// With 0.05, it never catches a pendulum that is 10 % longer or shorter than [`CART`] says, however well it
/// plans. It looks too rarely then.
pub const PLAN_STEP: f32 = 0.025;

/// How many steps it plans. With 0.4 s in all, it does not see that there is a way up.
pub const PLAN_STEPS: usize = 30;

/// How much it may compute for a plan, in passes through all steps.
pub const PLAN_PASSES: u32 = 50;

/// How many readings it goes over again each time.
pub const WINDOW: usize = 5;

/// How much it may compute for a reading, in passes through the window.
pub const WATCH_PASSES: u32 = 25;

/// How large the forces are that nobody knows about, in N.
const PUSH: f64 = 0.3;

/// How much the turning rate is off after a step, in rad/s, because the pendulum is not like the model.
const SWAY: f64 = 0.1;

/// What the plan is about.
#[derive(Clone, Copy, Debug)]
pub struct SwingUp;

impl<S: Real> Task<S, 4, 1, 2> for SwingUp {
    fn next<T: Number<S>>(&self, state: &State<T>, force: &Vector1<T>) -> State<T> {
        let step = convert(f64::from(PLAN_STEP));
        rk4(|state| CART.rates::<S, T>(state, force[0]), state, step)
    }

    fn cost<T: Number<S>>(&self, _: usize, state: &State<T>, force: &Vector1<T>) -> T {
        let weigh = T::constant;
        // This is 0 upright and 2 hanging down, smooth, and the same after a full turn.
        (T::one() - state[2].cos()) * weigh(2.0)
            + state[0].squared()
            + state[1].squared() * weigh(0.02)
            + state[3].squared() * weigh(0.005)
            + force[0].squared() * weigh(0.01)
    }

    fn final_cost<T: Number<S>>(&self, state: &State<T>) -> T {
        let weigh = T::constant;
        (T::one() - state[2].cos()) * weigh(40.0)
            + state[0].squared() * weigh(10.0)
            + state[1].squared() * weigh(2.0)
            + state[3].squared() * weigh(0.5)
    }

    fn allowed(&self) -> impl Set<S, 1> {
        Range::within(convert(f64::from(FORCE)))
    }

    /// How far it is beyond each end of the rail.
    fn excess<T: Number<S>>(&self, _: usize, state: &State<T>, _: &Vector1<T>) -> Vector2<T> {
        let rail = T::constant(RAIL);
        Vector2::new(state[0] - rail, -state[0] - rail)
    }
}

/// Plans the force from the whole state.
pub type Planner = Mpc<f32, SwingUp, 4, 1, PLAN_STEPS, 2>;

/// Sets up the planner.
#[must_use]
pub fn planner() -> Planner {
    // How much it matters to be off, about the same as in the cost.
    let (state, force) = (State::new(2.0, 0.04, 2.0, 0.01), Vector1::new(0.02));
    Mpc::new(SwingUp, PLAN_STEP)
        .with_passes(PLAN_PASSES)
        .with_feedback(state, force)
}

/// The cart as its encoders see it. Neither of them measures a speed.
#[derive(Clone, Copy, Debug)]
pub struct Watched;

impl<S: Real> Observed<S, 4, 1, 2> for Watched {
    fn next<T: Number<S>>(
        &self,
        state: &State<T>,
        force: &Vector1<S>,
        push: &State<T>,
        seconds: S,
    ) -> State<T> {
        // The motor, friction, and somebody who bumps into it.
        let force = push[0] * T::constant(PUSH) + force[0];
        let mut next = rk4(|state| CART.rates::<S, T>(state, force), state, seconds);
        // A pendulum that is not quite like the model.
        next[3] += push[1] * T::constant(SWAY);
        next
    }

    fn reading<T: Number<S>>(&self, state: &State<T>) -> Vector2<T> {
        Vector2::new(state[0], state[2])
    }

    fn noise(&self) -> Vector2<S> {
        // Rounding to steps scatters like noise that is so large.
        Vector2::from(STEPS).map(|step| convert(f64::from(step) / 12.0_f64.sqrt()))
    }
}

/// Finds out the whole state from the encoders.
pub type Watcher = Mhe<f32, Watched, 4, 1, 2, WINDOW>;

/// Sets up the watcher. It only knows that the cart is somewhere near the middle, and that the pendulum
/// hangs down more or less.
#[must_use]
pub fn watcher() -> Watcher {
    let spread = State::new(0.05, 0.1, 1.0, 1.0);
    let start = Estimate::new(
        State::new(0.0, 0.0, core::f32::consts::PI, 0.0),
        Matrix4::from_diagonal(&spread.component_mul(&spread)),
    );
    Mhe::new(Watched, start).with_passes(WATCH_PASSES)
}

/// Swings up with nothing but the two encoders.
///
/// Give it a reading every [`PLAN_STEP`]. It returns the force for the step **after** the coming one. That
/// way, a chip has a whole step to compute it. Until then, the one from the last time acts.
#[derive(Clone, Copy, Debug)]
pub struct Pilot {
    watcher: Watcher,
    planner: Planner,
    forces: Forces,
}

/// What the motor does, in N.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Forces {
    /// Since the last reading.
    before: f32,
    /// From now until the next reading.
    now: f32,
}

/// What a [`Pilot`] remembers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PilotState {
    watcher: <Watcher as Controller>::State,
    planner: <Planner as Controller>::State,
    forces: Forces,
}

impl Pilot {
    /// It expects a motor that is off.
    #[must_use]
    pub fn new() -> Self {
        Self {
            watcher: watcher(),
            planner: planner(),
            forces: Forces::default(),
        }
    }
}

impl Default for Pilot {
    fn default() -> Self {
        Self::new()
    }
}

impl Controller for Pilot {
    type Scalar = f32;
    /// Position in m and angle in rad.
    type Input = Vector2<f32>;
    type Output = f32;
    type State = PilotState;

    fn step(&mut self, reading: &Vector2<f32>, time: Elapsed<f32>) -> Option<f32> {
        let before = self.state();
        let seen = Seen {
            input: Vector1::new(self.forces.before),
            reading: Some(*reading),
        };
        let state = self.watcher.step(&seen, time)?.state;
        // By the time that the new force acts, this one has moved everything on.
        let now = Vector1::new(self.forces.now);
        let state = Task::<f32, 4, 1, 2>::next(&SwingUp, &state, &now);
        let Some(decision) = self.planner.step(&state, time) else {
            self.restore(before);
            return None;
        };
        self.forces = Forces {
            before: self.forces.now,
            now: decision.input[0],
        };
        Some(decision.input[0])
    }

    fn state(&self) -> PilotState {
        PilotState {
            watcher: self.watcher.state(),
            planner: self.planner.state(),
            forces: self.forces,
        }
    }

    fn restore(&mut self, state: PilotState) {
        self.watcher.restore(state.watcher);
        self.planner.restore(state.planner);
        self.forces = state.forces;
    }
}
