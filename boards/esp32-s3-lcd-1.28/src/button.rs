//! The BOOT button, which starts a calibration.

use embassy_time::{Duration, Instant, Timer};
use esp_hal::gpio::Input;
use motion::Start;
use surf::{Sample, Source};

/// Yields once per press. Give it a rider of its own, because it must not be interrupted while it
/// waits for the contacts to settle.
pub struct Button {
    pin: Input<'static>,
}

impl Button {
    /// `pin` must be high unless the button is pressed.
    pub const fn new(pin: Input<'static>) -> Self {
        Self { pin }
    }
}

impl Source for Button {
    type Item = Sample<Start>;

    async fn next(&mut self) -> Sample<Start> {
        loop {
            self.pin.wait_for_falling_edge().await;
            let at = Instant::now();
            // The contacts jump for a few milliseconds, also when it is let go.
            Timer::after(Duration::from_millis(30)).await;
            if self.pin.is_low() {
                return Sample::new(at, Start);
            }
        }
    }
}
