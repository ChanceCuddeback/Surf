//! Swings up in a world that computes more finely than the plan.

use cartpole::{CART, Cart, FORCE, PLAN_STEP, RAIL, State, planner};
use surf::skeg::{Controller, Elapsed, sim::rk4};

/// Swings up for 5 s from an angle, and checks that it ends upright in the middle.
fn swing_up(rig: Cart, angle: f32) {
    let mut planner = planner();
    let mut state = State::new(0.0, 0.0, angle, 0.0);
    let mut furthest = 0.0_f32;
    let mut time = Elapsed::START;
    for _ in 0..200 {
        let force = planner.step(&state, time).expect("a valid state").input[0];
        time = Elapsed::seconds(PLAN_STEP);
        assert!(force.abs() <= FORCE);
        for _ in 0..10 {
            state = rk4(|x| rig.rates(x, force), &state, PLAN_STEP / 10.0);
            furthest = furthest.max(state[0].abs());
        }
    }
    let (sin, cos) = state[2].sin_cos();
    println!(
        "{rig:?} from {angle}: {sin:.4} rad off at {:.4} m, at most {furthest:.3} m",
        state[0]
    );
    assert!(cos > 0.0 && sin.abs() < 0.05, "{state}");
    assert!(state[0].abs() < 0.05, "{state}");
    // The plan can only keep to the rail as well as it knows the rig.
    let room = if rig == CART { 0.02 } else { 0.1 };
    assert!(f64::from(furthest) < RAIL + room, "it left the rail");
}

/// From hanging down, more or less. The model is never quite right, so the rig is different as well.
#[test]
fn it_swings_up_and_stays_on_the_rail() {
    for (pendulum, length) in [
        (0.1, 0.3),
        (0.12, 0.3),
        (0.08, 0.3),
        (0.1, 0.33),
        (0.1, 0.27),
    ] {
        for angle in [2.4, 2.8, 3.0, 3.3, 3.7] {
            let rig = Cart {
                pendulum,
                length,
                ..CART
            };
            swing_up(rig, angle);
        }
    }
}
