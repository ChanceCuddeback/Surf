//! Swings the pendulum up from hanging down, on a rail that ends.
//!
//! No gain can do that: the cart first has to go the wrong way. So it plans. Every 25 ms, it looks 0.75 s
//! ahead, does the first step of the best plan, and plans again.
//!
//! It is only the logic yet, and no rider: it has to know the whole state, and a plan takes a small chip
//! long. `boards/emulated` counts how long.

use surf::{
    nalgebra::{Vector1, Vector2, convert},
    skeg::{
        optimize::{
            Mpc, Number, Task,
            sets::{Range, Set},
        },
        real::Real,
        sim::rk4,
    },
};

use crate::{CART, FORCE, State};

/// The rail goes this far to both sides, in m.
///
/// Make it shorter than the real one. If the rig is not quite like [`CART`], the plan is wrong by some
/// centimeters.
pub const RAIL: f64 = 0.4;

/// How long a step of the plan is, in s.
///
/// With 0.05, it never catches a pendulum that is 10 % longer or shorter than [`CART`] says, however well it
/// plans. It looks too rarely then.
pub const PLAN_STEP: f32 = 0.025;

/// How many steps it plans. With 0.4 s in all, it does not see that there is a way up.
pub const PLAN_STEPS: usize = 30;

/// How many iterations it may take for a plan.
pub const PLAN_ITERATIONS: u32 = 10;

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
    fn excess<T: Number<S>>(&self, state: &State<T>, _: &Vector1<T>) -> Vector2<T> {
        let rail = T::constant(RAIL);
        Vector2::new(state[0] - rail, -state[0] - rail)
    }
}

/// Plans the force from the whole state.
pub type Planner = Mpc<f32, SwingUp, 4, 1, PLAN_STEPS, 2>;

/// Sets up the planner.
#[must_use]
pub fn planner() -> Planner {
    Mpc::new(SwingUp, PLAN_STEP).with_iterations(PLAN_ITERATIONS)
}
