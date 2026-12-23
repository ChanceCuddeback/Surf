//! Time for Embassy, from the timer that every Cortex-M has.
//!
//! Each program has a function `interrupt`, which is called with every tick.

use core::{
    cell::{Cell, RefCell},
    task::Waker,
};

use cortex_m::peripheral::{SCB, SYST, syst::SystClkSource};
use cortex_m_rt::exception;
use critical_section::Mutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

/// The emulated processor runs at 25 MHz.
const CYCLES_PER_MICRO: u64 = 25;

/// From one interrupt to the next, which is 100 µs. Riders wake up that much late at most.
const PERIOD: u32 = 2_500;

struct Clock {
    /// How often the interrupt came.
    periods: Mutex<Cell<u64>>,
    queue: Mutex<RefCell<Queue>>,
}

embassy_time_driver::time_driver_impl!(static CLOCK: Clock = Clock {
    periods: Mutex::new(Cell::new(0)),
    queue: Mutex::new(RefCell::new(Queue::new())),
});

impl Driver for Clock {
    fn now(&self) -> u64 {
        critical_section::with(|cs| {
            let mut periods = self.periods.borrow(cs).get();
            let mut left = SYST::get_current();
            // It may have started over just now, and the interrupt has to wait for us.
            if SCB::is_pendst_pending() {
                left = SYST::get_current();
                periods += 1;
            }
            // It counts down. The interrupt comes when it reaches 0.
            let passed = if left == 0 { 0 } else { PERIOD - left };
            (periods * u64::from(PERIOD) + u64::from(passed)) / CYCLES_PER_MICRO
        })
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        // The next interrupt looks at it.
        critical_section::with(|cs| self.queue.borrow_ref_mut(cs).schedule_wake(at, waker));
    }
}

/// Starts the timer.
pub fn start(mut timer: SYST) {
    timer.set_clock_source(SystClkSource::Core);
    timer.set_reload(PERIOD - 1);
    timer.clear_current();
    timer.enable_counter();
    timer.enable_interrupt();
}

#[exception]
fn SysTick() {
    critical_section::with(|cs| {
        let periods = CLOCK.periods.borrow(cs);
        periods.set(periods.get() + 1);
        let now = CLOCK.now();
        CLOCK.queue.borrow_ref_mut(cs).next_expiration(now);
    });
    crate::interrupt();
}
