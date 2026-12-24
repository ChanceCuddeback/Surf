//! Swings a pendulum up by planning ahead, on an emulated Cortex-M4F, and counts what a plan costs.
//!
//! The plan is from `demo/cartpole`. All that it gets to know is what two encoders would see. Each force
//! only acts in the step after its reading, as it would on a real rig. But the simulated world waits if a plan
//! takes longer than that.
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

    use cartpole::{CART, PLAN_STEP, Pilot, RAIL, STEPS, State, Watched, watcher};
    use cortex_m_semihosting::{
        debug::{self, EXIT_FAILURE, EXIT_SUCCESS},
        hprintln,
    };
    use embassy_executor::Spawner;
    use embassy_time::Instant;
    use surf::{
        nalgebra::{ComplexField, Matrix2, Matrix4, Vector1, Vector2},
        skeg::{
            Controller, Elapsed,
            kalman::Estimate,
            optimize::{Observed, Seen},
            sim::rk4,
            ukf::Ukf,
        },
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

        let mut pilot = Pilot::new();
        let mut state = State::new(0.0, 0.0, 3.0_f32, 0.0);
        let mut time = Elapsed::START;
        let mut furthest = 0.0_f32;
        // What the motor does now, and what it does in the next step. That is when a plan has to be ready.
        let (mut force, mut before) = (0.0, 0.0);
        let mut all = Cost::default();

        // These two only watch, to see what that costs.
        let mut watcher = watcher();
        let mut explaining = Cost::default();
        let mut ukf = Ukf::new(watcher.estimate());
        let mut filtering = Cost::default();

        for i in 0..PLANS {
            // The encoders only know whole steps.
            let reading = Vector2::new(state[0], state[2]).zip_map(&STEPS.into(), |value, step| {
                ComplexField::round(value / step) * step
            });
            let Some(next) = all.count(|| pilot.step(&reading, time)) else {
                panic!("the reading makes no sense: {reading:?}");
            };
            let seen = Seen {
                input: Vector1::new(before),
                reading: Some(reading),
            };
            let belief = explaining.count(|| watcher.step(&seen, time));
            let is_known = filtering.count(|| follow(&mut ukf, &seen, i > 0));
            assert!(belief.is_some() && is_known, "a filter is lost");

            time = Elapsed::seconds(PLAN_STEP);
            for _ in 0..5 {
                state = rk4(|state| CART.rates(state, force), &state, PLAN_STEP / 5.0);
                furthest = furthest.max(state[0].abs());
            }
            before = force;
            force = next;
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
        all.print("for a reading: finding the state, and a plan");
        explaining.print("of that to find the state (Mhe)");
        filtering.print("if a Ukf did that");
        hprintln!("{:>9} bytes: the pilot", size_of_val(&pilot));
        hprintln!(
            "{:>9} bytes of that to find the state (Mhe)",
            size_of_val(&watcher)
        );
        hprintln!("{:>9} bytes: a Ukf", size_of_val(&ukf));
        debug::exit(EXIT_SUCCESS);
    }

    /// The same as the watcher does, with an unscented Kalman filter. `false` if it is lost.
    fn follow(ukf: &mut Ukf<f32, 4>, seen: &Seen<f32, 1, 2>, is_later: bool) -> bool {
        // What a push of one standard deviation does in a step, squared.
        let noise = Matrix4::from_diagonal(&State::new(1e-9, 2.3e-4, 1e-9, 1.3e-2));
        let motion =
            |state: &State<f32>| Watched.next(state, &seen.input, &State::zeros(), PLAN_STEP);
        if is_later && ukf.predict(motion, &noise).is_err() {
            return false;
        }
        let sigmas: Vector2<f32> = Observed::<f32, 4, 1, 2>::noise(&Watched);
        let noise = Matrix2::from_diagonal(&sigmas.component_mul(&sigmas));
        let sensors = |state: &State<f32>| Vector2::new(state[0], state[2]);
        seen.reading
            .is_none_or(|reading| ukf.update(&reading, sensors, &noise).is_ok())
    }

    /// How long something takes.
    #[derive(Default)]
    struct Cost {
        times: u64,
        all: u64,
        most: u64,
    }

    impl Cost {
        /// Does something once and adds its time, in µs.
        fn count<R>(&mut self, f: impl FnOnce() -> R) -> R {
            let begin = Instant::now();
            let result = f();
            let micros = (Instant::now() - begin).as_micros();
            self.times += 1;
            self.all += micros;
            self.most = self.most.max(micros);
            result
        }

        fn print(&self, what: &str) {
            // The emulator takes 32 ns for each instruction.
            let count = |micros: u64| micros * 1_000 / 32;
            hprintln!(
                "{:>9} instructions {}, and {} at most",
                count(self.all) / self.times,
                what,
                count(self.most)
            );
        }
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
