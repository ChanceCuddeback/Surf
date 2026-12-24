//! Swings a pendulum up by planning ahead, on an emulated Cortex-M4F, and counts what a plan costs.
//!
//! The plan is from `demo/cartpole`. The simulated world waits for each plan, because a chip as small as this
//! one may need longer than there is time.
#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(target_os = "none")]
#[path = "../clock.rs"]
mod clock;

/// The clock ticks. There is nothing else to do.
#[cfg(target_os = "none")]
const fn interrupt() {}

#[cfg(target_os = "none")]
mod chip {
    use core::panic::PanicInfo;

    use cartpole::{CART, PLAN_STEP, PLAN_STEPS, RAIL, State, planner};
    use cortex_m_semihosting::{
        debug::{self, EXIT_FAILURE, EXIT_SUCCESS},
        hprintln,
    };
    use embassy_executor::Spawner;
    use embassy_time::Instant;
    use surf::{
        nalgebra::ComplexField,
        skeg::{Controller, Elapsed, sim::rk4},
    };

    /// How many plans it makes. That is 5 s.
    const PLANS: u32 = 200;

    #[embassy_executor::main]
    async fn main(spawner: Spawner) {
        // There is only this one task.
        let _ = spawner;
        let Some(chip) = cortex_m::Peripherals::take() else {
            panic!("somebody else has the timer");
        };
        crate::clock::start(chip.SYST);

        let mut planner = planner();
        let mut state = State::new(0.0, 0.0, 3.0_f32, 0.0);
        let mut time = Elapsed::START;
        let mut furthest = 0.0_f32;
        let (mut all, mut most, mut iterations) = (0, 0, 0);
        for _ in 0..PLANS {
            let begin = Instant::now();
            let Some(decision) = planner.step(&state, time) else {
                panic!("the state makes no sense: {state:?}");
            };
            let micros = (Instant::now() - begin).as_micros();
            all += micros;
            most = most.max(micros);
            iterations += decision.iterations;

            time = Elapsed::seconds(PLAN_STEP);
            for _ in 0..5 {
                state = rk4(
                    |state| CART.rates(state, decision.input[0]),
                    &state,
                    PLAN_STEP / 5.0,
                );
                furthest = furthest.max(state[0].abs());
            }
        }

        let (sin, cos) = ComplexField::sin_cos(state[2]);
        assert!(cos > 0.0 && sin.abs() < 0.05, "it is not up: {state:?}");
        assert!(state[0].abs() < 0.05, "it is not in the middle: {state:?}");
        assert!(f64::from(furthest) < RAIL + 0.02, "it left the rail");
        hprintln!(
            "ok: it swung up and stands. {:.1} mrad, {:.1} mm from the middle, at most {:.0} mm on the way",
            sin * 1e3,
            state[0] * 1e3,
            furthest * 1e3
        );
        // The emulator takes 32 ns for each instruction.
        let count = |micros: u64| micros * 1_000 / 32;
        hprintln!(
            "{:>9} instructions for a plan of {} steps, and {} at most",
            count(all) / u64::from(PLANS),
            PLAN_STEPS,
            count(most)
        );
        hprintln!(
            "{:>9} for each iteration",
            count(all) / u64::from(iterations)
        );
        hprintln!("{:>9} bytes: the planner", size_of_val(&planner));
        debug::exit(EXIT_SUCCESS);
    }

    #[panic_handler]
    fn panic(info: &PanicInfo) -> ! {
        hprintln!("{}", info);
        debug::exit(EXIT_FAILURE);
        loop {
            cortex_m::asm::wfi();
        }
    }
}

#[cfg(not(target_os = "none"))]
fn main() {
    println!("This is for a chip. The tests of `demo/cartpole` do the same on a computer.");
}
