//! The round screen with its GC9A01 controller.

use display_interface::DisplayError;
use embassy_time::Delay;
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_hal::{Async, gpio::Output, spi::master::SpiDma};
use gc9a01::{
    AsyncSpiInterface, AsyncWriteOnlyDataCommand as _, Gc9a01Async,
    display::DisplayResolution240x240, rotation::DisplayRotation,
};
use horizon::{Frame, SIZE, View, draw_no_signal};
use surf::{Sample, Sink, attitude::Attitude, time::Heard};

/// Which edge is the top. If you change it, change the mounting of the sensor as well.
const ROTATION: DisplayRotation = DisplayRotation::Rotate0;

/// The controller's command for "a picture follows".
const MEMORY_WRITE: u8 = 0x2C;

type Device = ExclusiveDevice<SpiDma<'static, Async>, Output<'static>, Delay>;

/// How to talk to the screen.
pub type Interface = AsyncSpiInterface<Device, Output<'static>>;

/// Shows the attitude, or a red cross if there is none.
pub struct Screen {
    interface: Interface,
    backlight: Output<'static>,
    /// Must stay high, or the screen starts over.
    _reset: Output<'static>,
    frame: &'static mut Frame,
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
        })
    }

    async fn send(&mut self) -> Result<(), DisplayError> {
        self.interface.send_commands(&[MEMORY_WRITE]).await?;
        // This takes 23 ms, in which the other riders run.
        self.interface.send_data(self.frame.bytes()).await
    }
}

impl Sink<Heard<Sample<Attitude<f32>>>> for Screen {
    async fn put(&mut self, heard: Heard<Sample<Attitude<f32>>>) {
        match heard {
            Heard::Item(attitude) => View::new(attitude.value.up()).draw(self.frame),
            Heard::Silent => draw_no_signal(self.frame),
        }
        match self.send().await {
            Ok(()) => self.backlight.set_high(),
            // The next picture is a new chance.
            Err(error) => log::warn!("screen: {error:?}"),
        }
    }
}
