//! An artificial horizon on the Waveshare ESP32-S3-LCD-1.28.
//!
//! ```text
//! motion sensor -> RAW -> attitude filter -> ATTITUDE -> screen
//!                   |
//!                   +---> log, once per second
//! ```
//!
//! See the README for how to install the tools, and for what to do if the horizon moves the wrong
//! way. Everything that can be tested without the board is not here: the filter is
//! `surf::attitude`, and the drawing is in `demo/horizon`.

#![no_std]
#![no_main]

mod mounting;
mod screen;
mod sensor;

use embassy_executor::Spawner;
use embassy_time::Duration;
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_backtrace as _;
use esp_hal::{
    clock::CpuClock,
    gpio::{Level, Output, OutputConfig},
    i2c::master::{self as i2c, I2c, SoftwareTimeout},
    spi::master::{self as spi, Spi},
    time::{Duration as HalDuration, Rate},
    timer::timg::TimerGroup,
};
use gc9a01::AsyncSpiInterface;
use horizon::Frame;
use screen::Screen;
use sensor::{MotionSensor, Report, only_good};
use static_cell::ConstStaticCell;
use surf::{
    attitude::{Attitude, AttitudeFilter, Noise},
    imu::Imu,
    ops::Decimate,
    prelude::*,
    time::{Sampler, Timeout},
};

esp_bootloader_esp_idf::esp_app_desc!();

/// How often to read the sensor. The filter wants 50 per second or more.
const PERIOD: Duration = Duration::from_millis(5);

/// What the sensor measured, in its own axes and without any correction. Drawing a picture takes a
/// few milliseconds, so leave room for some readings meanwhile.
static RAW: Broadcast<Sample<Imu<f32>>, 16, 2> = Broadcast::new(Overflow::DropOldest);

/// How the board is held. The screen is slower than the filter and only wants the newest.
static ATTITUDE: Latest<Sample<Attitude<f32>>, 1> = Latest::new();

/// The picture is too large for the stack.
static FRAME: ConstStaticCell<Frame> = ConstStaticCell::new(Frame::new());

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let chip = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    esp_log::init_uart!(chip);
    esp_rtos::start(TimerGroup::new(chip.TIMG0).timer0);

    // The touch version has two pins in other places.
    #[cfg(not(feature = "touch"))]
    let (reset, backlight) = (
        Output::new(chip.GPIO12, Level::High, OutputConfig::default()),
        Output::new(chip.GPIO40, Level::Low, OutputConfig::default()),
    );
    #[cfg(feature = "touch")]
    let (reset, backlight) = (
        Output::new(chip.GPIO14, Level::High, OutputConfig::default()),
        Output::new(chip.GPIO2, Level::Low, OutputConfig::default()),
    );

    // DMA sends the picture in the background, so that the other riders can run.
    let config = spi::Config::default().with_frequency(Rate::from_mhz(40));
    let bus = Spi::new(chip.SPI2, config)
        .expect("the settings for SPI are valid")
        .with_sck(chip.GPIO10)
        .with_mosi(chip.GPIO11)
        .with_dma(chip.DMA_CH0)
        .into_async();
    let select = Output::new(chip.GPIO9, Level::High, OutputConfig::default());
    let device = ExclusiveDevice::new(bus, select, embassy_time::Delay)
        .expect("this kind of pin cannot fail");
    let data_or_command = Output::new(chip.GPIO8, Level::Low, OutputConfig::default());
    let interface = AsyncSpiInterface::new(device, data_or_command);
    let screen = Screen::new(interface, reset, backlight, FRAME.take())
        .await
        .expect("the screen's bus works");

    // First the screen, so that it can say so if the sensor does not answer.
    launch!(
        spawner,
        show[screen: Screen] = Rider::new(
            Timeout::new(ATTITUDE.rx(), Duration::from_millis(500)),
            Pass,
            screen,
        )
    );
    launch!(
        spawner,
        estimate = Rider::new(
            RAW.rx(),
            map(mounting::from_sensor).then(AttitudeFilter::new(Noise::default())),
            ATTITUDE.tx(),
        )
    );
    launch!(
        spawner,
        report = Rider::new(RAW.rx(), Decimate::new(200), Report::new(&RAW))
    );

    // A read that takes much longer than the usual 0.6 ms has failed.
    let config = i2c::Config::default()
        .with_frequency(Rate::from_khz(400))
        .with_software_timeout(SoftwareTimeout::Transaction(HalDuration::from_millis(4)));
    let bus = I2c::new(chip.I2C0, config)
        .expect("the settings for I2C are valid")
        .with_sda(chip.GPIO6)
        .with_scl(chip.GPIO7)
        .into_async();
    let sensor = MotionSensor::find(bus).await;
    launch!(
        spawner,
        acquire[sensor: MotionSensor] = Rider::new(
            Sampler::every(PERIOD, sensor),
            ride_fn(only_good),
            RAW.tx(),
        )
    );
}
