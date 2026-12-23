//! The round screen with its GC9A01 controller.

use display_interface::DisplayError;
use embassy_time::Delay;
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_hal::{Async, gpio::Output, spi::master::SpiDma};
use gc9a01::{
    AsyncSpiInterface, AsyncWriteOnlyDataCommand as _, Gc9a01Async,
    display::DisplayResolution240x240, rotation::DisplayRotation,
};
use horizon::{Frame, Picture, SIZE};
use surf::Sink;

/// Which edge is the top. If you change it, change the mounting of the sensor as well.
const ROTATION: DisplayRotation = DisplayRotation::Rotate0;

/// The controller's command for "a picture follows".
const MEMORY_WRITE: u8 = 0x2C;

type Device = ExclusiveDevice<SpiDma<'static, Async>, Output<'static>, Delay>;

/// How to talk to the screen.
pub type Interface = AsyncSpiInterface<Device, Output<'static>>;

/// Shows one picture after the other.
pub struct Screen {
    interface: Interface,
    backlight: Output<'static>,
    /// Must stay high, or the screen starts over.
    _reset: Output<'static>,
    frame: &'static mut Frame,
    /// How many pictures in a row did not arrive.
    failed: u32,
}

impl Screen {
    /// Switches the screen on. The light follows with the first picture.
    pub async fn new(
        interface: Interface,
        mut reset: Output<'static>,
        backlight: Output<'static>,
        frame: &'static mut Frame,
    ) -> Result<Self, DisplayError> {
        let mut driver = Gc9a01Async::new(interface, DisplayResolution240x240, ROTATION);
        let Ok(()) = driver.reset(&mut reset, &mut Delay).await;
        driver.init(&mut Delay).await?;
        // The whole screen. The controller starts over at the first pixel for every picture.
        let last = SIZE as u16 - 1;
        driver.set_draw_area((0, 0), (last, last)).await?;
        Ok(Self {
            interface: driver.release(),
            backlight,
            _reset: reset,
            frame,
            failed: 0,
        })
    }

    async fn send(&mut self) -> Result<(), DisplayError> {
        self.interface.send_commands(&[MEMORY_WRITE]).await?;
        // This takes 23 ms, in which the other riders run.
        self.interface.send_data(self.frame.bytes()).await
    }
}

impl Sink<Picture> for Screen {
    async fn put(&mut self, picture: Picture) {
        picture.draw(self.frame);
        match self.send().await {
            Ok(()) => {
                self.failed = 0;
                self.backlight.set_high();
            }
            // The next picture is a new chance.
            Err(error) => {
                self.failed += 1;
                // Not every time, or the log would take more time than everything else.
                if self.failed % 200 == 1 {
                    log::warn!("screen: {error:?}, {} pictures in a row", self.failed);
                }
            }
        }
    }
}
