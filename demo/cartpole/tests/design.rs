//! Where the gain comes from, and how wrong the model may be.

use cartpole::{CART, Cart, Decision, GAIN, LOST, PERIOD, Reading, STEPS, State, control, count};
use embassy_time::Instant;
use skeg::{design, sim};
use surf::{
    Ride as _, Sample,
    nalgebra::{Matrix1, Matrix4, RowVector4, Vector1, Vector4},
};

/// How much each error costs. An error of this size is as bad as the largest one of any other: 10 cm,
/// 0.5 m/s, 0.1 rad, 1 rad/s and 3 N.
fn costs() -> (Matrix4<f64>, Matrix1<f64>) {
    let large = Vector4::new(0.1, 0.5, 0.1, 1.0_f64);
    let error = Matrix4::from_diagonal(&large.map(|x| 1.0 / (x * x)));
    (error, Matrix1::new(1.0 / 9.0))
}

fn best_gain() -> RowVector4<f64> {
    let (rates, input) = CART.close_to_upright();
    let model = design::sample(&rates, &input, PERIOD.as_micros() as f64 * 1e-6);
    let (error, effort) = costs();
    design::lqr(&model, &error, &effort).unwrap()
}

#[test]
fn the_gain_is_the_best_one_for_this_cart() {
    let best = best_gain();
    let gain = RowVector4::from(GAIN).cast::<f64>();
    assert!(
        (gain - best).norm() < 1e-3 * best.norm(),
        "change GAIN to {:.3?}",
        best.as_slice()
    );
}

#[test]
fn the_straight_model_fits_the_real_one_close_to_upright() {
    let (rates, input) = CART.close_to_upright();
    let (found, found_input) = sim::linearize(
        |state, force: &Vector1<f64>| CART.rates(state, force[0]),
        &State::zeros(),
        &Vector1::zeros(),
    );
    assert!((found - rates).norm() < 1e-7);
    assert!((found_input - input).norm() < 1e-7);
}

/// The energy stays the same without friction and force. That catches most mistakes in the equations.
#[test]
fn the_simulated_cart_keeps_its_energy() {
    let cart = Cart {
        friction: 0.0,
        ..CART
    };
    let energy = |x: &State<f64>| {
        let [_, speed, angle, turning] = (*x).into();
        let (sin, cos) = angle.sin_cos();
        let across = speed + cart.length * turning * cos;
        let up = -cart.length * turning * sin;
        0.5 * cart.cart * speed * speed
            + 0.5 * cart.pendulum * (across * across + up * up)
            + cart.pendulum * 9.81 * cart.length * cos
    };
    let mut x = State::new(0.0, 0.3, 1.0, 0.0);
    let before = energy(&x);
    for _ in 0..10_000 {
        x = sim::rk4(|x| cart.rates(x, 0.0), &x, 1e-3);
    }
    assert!((energy(&x) - before).abs() < 1e-7);
}

/// Runs the controller against another cart than the one it was designed for. The command takes effect
/// after `delay` ms. Returns the largest angle after the first two seconds, or `None` if it fell.
fn run(cart: Cart, angle: f64, delay: usize) -> Option<f64> {
    let mut control = control();
    let mut x = State::new(0.0, 0.0, angle, 0.0);
    // The forces of the next milliseconds.
    let mut ahead = vec![0.0; delay + 1];
    let mut worst: f64 = 0.0;
    for ms in 0..10_000 {
        ahead.rotate_left(1);
        ahead[delay] = ahead[delay.saturating_sub(1)];
        if ms % 10 == 0 {
            let reading = count([x[0] as f32, x[2] as f32]);
            let at = Instant::from_millis(ms);
            let decision = control.ride(Sample::new(at, reading)).unwrap();
            ahead[delay] = f64::from(decision.value.force);
        }
        x = sim::rk4(|x| cart.rates(x, ahead[0]), &x, 1e-3);
        if x[2].abs() > f64::from(LOST) {
            return None;
        }
        if ms > 2_000 {
            worst = worst.max(x[2].abs());
        }
    }
    // It has come to rest in the middle.
    (x[0].abs() < 0.02).then_some(worst)
}

#[test]
fn it_balances_the_cart_that_it_was_made_for() {
    let worst = run(CART, 0.2, 0).unwrap();
    assert!(worst < 0.02, "{worst}");
}

#[test]
fn it_copes_with_a_cart_that_was_measured_badly() {
    for (cart, pendulum, length, friction) in [
        (1.3, 1.0, 1.0, 1.0),
        (0.7, 1.0, 1.0, 1.0),
        (1.0, 2.0, 1.0, 1.0),
        (1.0, 0.5, 1.0, 1.0),
        (1.0, 1.0, 1.3, 1.0),
        (1.0, 1.0, 0.7, 1.0),
        (1.0, 1.0, 1.0, 5.0),
        (1.2, 1.5, 0.8, 3.0),
    ] {
        let real = Cart {
            cart: CART.cart * cart,
            pendulum: CART.pendulum * pendulum,
            length: CART.length * length,
            friction: CART.friction * friction,
        };
        assert!(run(real, 0.1, 0).is_some(), "{real:?}");
    }
}

#[test]
fn it_copes_with_a_delay_of_a_whole_period() {
    assert!(run(CART, 0.1, 10).is_some());
}

/// Otherwise, the tests above would prove nothing.
#[test]
fn it_falls_if_that_is_what_has_to_happen() {
    // Too far, and with a delay that nobody could cope with.
    assert_eq!(run(CART, 0.45, 0), None);
    assert_eq!(run(CART, 0.1, 80), None);
}

#[test]
fn readings_that_make_no_sense_do_not_move_the_motor() {
    let mut control = control();
    let at = |i: u64| Instant::from_micros(PERIOD.as_micros() * i);
    for i in 0..100 {
        control.ride(Sample::new(at(i), Reading::new(0.0, 0.01)));
    }
    let nan = control.ride(Sample::new(at(100), Reading::new(0.0, f32::NAN)));
    // The estimate goes on without the reading.
    let Decision { force, .. } = nan.unwrap().value;
    assert!(force.is_finite());
}

#[test]
fn encoders_count_to_the_nearest_step() {
    for x in [-0.123_44_f32, -1e-5, 0.0, 0.000_06, 0.5] {
        let reading = count([x, x]);
        assert!((reading[0] - x).abs() <= STEPS[0] * 0.501);
        assert!((reading[1] - x).abs() <= STEPS[1] * 0.501);
    }
}
