//! Swings up in a world that computes more finely than the plan.

use cartpole::{CART, Cart, FORCE, PLAN_STEP, Pilot, RAIL, STEPS, State, planner};
use surf::{
    nalgebra::Vector2,
    skeg::{Controller, Elapsed, sim::rk4},
};

/// Swings up for 5 s from an angle, and checks that it ends upright in the middle. `decide` gets the state
/// and the time since the last one, and says what the motor does until the next one.
fn swing_up(rig: Cart, angle: f32, mut decide: impl FnMut(&State<f32>, Elapsed<f32>) -> f32) {
    let mut state = State::new(0.0, 0.0, angle, 0.0);
    let mut furthest = 0.0_f32;
    let mut time = Elapsed::START;
    for _ in 0..200 {
        let force = decide(&state, time);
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
fn cases() -> impl Iterator<Item = (Cart, f32)> {
    let rigs = [
        (0.1, 0.3),
        (0.12, 0.3),
        (0.08, 0.3),
        (0.1, 0.33),
        (0.1, 0.27),
    ];
    rigs.into_iter().flat_map(|(pendulum, length)| {
        let rig = Cart {
            pendulum,
            length,
            ..CART
        };
        [2.4, 2.8, 3.0, 3.3, 3.7].map(|angle| (rig, angle))
    })
}

#[test]
fn it_swings_up_and_stays_on_the_rail() {
    for (rig, angle) in cases() {
        let mut planner = planner();
        swing_up(rig, angle, |state, time| {
            planner.step(state, time).expect("a valid state").input[0]
        });
    }
}

/// What the encoders say: whole steps.
fn read(state: &State<f32>) -> Vector2<f32> {
    Vector2::new(state[0], state[2])
        .zip_map(&STEPS.into(), |value, step| (value / step).round() * step)
}

/// With nothing but two encoders, and each force comes a whole step after its reading.
#[test]
fn it_swings_up_with_what_the_encoders_see() {
    for (rig, angle) in cases() {
        let mut pilot = Pilot::new();
        let mut next = 0.0;
        swing_up(rig, angle, |state, time| {
            let coming = pilot.step(&read(state), time).expect("a valid reading");
            core::mem::replace(&mut next, coming)
        });
    }
}

#[test]
fn nonsense_from_the_encoders_changes_nothing() {
    let mut pilot = Pilot::new();
    let reading = Vector2::new(0.0, 3.0);
    pilot
        .step(&reading, Elapsed::START)
        .expect("a valid reading");
    let before = pilot.state();
    let time = Elapsed::seconds(PLAN_STEP);
    assert_eq!(pilot.step(&Vector2::new(f32::NAN, 3.0), time), None);
    assert_eq!(pilot.state(), before);
    assert!(pilot.step(&reading, time).is_some());
}
