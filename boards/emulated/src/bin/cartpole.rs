//! Balances a pendulum on a cart, on an emulated Cortex-M4F. The riders are in `demo/cartpole`.
//!
//! For a real board, replace the clock with the one of your chip's Embassy crate, and the simulated rig
//! with your encoders and your motor driver.
#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(target_os = "none")]
#[path = "../clock.rs"]
mod clock;

/// The clock ticks. There is nothing else to do.
#[cfg(target_os = "none")]
const fn interrupt() {}

#[cfg(target_os = "none")]
mod chip {
    use core::{hint::black_box, panic::PanicInfo};

    use cartpole::{Fault, HALT, RIG, Reading, State, control, start};
    use cortex_m_semihosting::{
        debug::{self, EXIT_FAILURE, EXIT_SUCCESS},
        hprintln,
    };
    use embassy_executor::Spawner;
    use embassy_time::{Duration, Instant, Timer, with_timeout};
    use surf::{Ride, Sample};

    #[embassy_executor::main]
    async fn main(spawner: Spawner) {
        let Some(chip) = cortex_m::Peripherals::take() else {
            panic!("somebody else has the timer");
        };
        crate::clock::start(chip.SYST);
        measure();

        RIG.place(State::new(0.1, 0.0, 0.15, 0.0));
        start(spawner);
        report("let go").await;
        for force in [4.0, -6.0] {
            RIG.push(force);
            Timer::after_millis(100).await;
            RIG.push(0.0);
            report("after a push").await;
        }

        // The motor must not go on with the last command.
        RIG.unplug();
        let limit = Duration::from_millis(100);
        assert_eq!(
            with_timeout(limit, HALT.tripped()).await,
            Ok(Fault::Silence)
        );
        assert_eq!(HALT.all_safe_within(limit).await, Ok(()));
        assert!(RIG.force().abs() < f32::EPSILON);
        hprintln!("ok: without encoders, the motor is off");
        debug::exit(EXIT_SUCCESS);
    }

    /// Waits for three seconds, and checks that the pendulum stands still in the middle.
    async fn report(what: &str) {
        Timer::after_secs(3).await;
        let state = RIG.truth();
        assert_eq!(HALT.cause(), None, "{what}: {state:?}");
        assert!(
            state[2].abs() < 0.03 && state[0].abs() < 0.03,
            "{what}: {state:?}"
        );
        hprintln!(
            "ok: {}, it stands upright. {:.1} mrad, {:.1} mm from the middle",
            what,
            state[2] * 1e3,
            state[0] * 1e3
        );
    }

    /// Counts instructions, because the emulator takes 32 ns for each.
    fn measure() {
        let mut control = control();
        let begin = Instant::now();
        for i in 0..100_u16 {
            let reading = Reading::new(f32::from(i) * 1e-3, 0.01);
            let at = Instant::from_millis(10 * u64::from(i));
            black_box(control.ride(Sample::new(at, reading)));
        }
        let nanos = (Instant::now() - begin).as_micros() * 1_000;
        hprintln!(
            "{:>7} instructions for each reading: 4 states, 2 encoders, 1 motor",
            nanos / 32 / 100
        );
        hprintln!("{:>7} bytes: the controller", size_of_val(&control));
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
    println!(
        "This is for a chip. `cargo run --bin cartpole` in `demo` does the same on a computer."
    );
}
