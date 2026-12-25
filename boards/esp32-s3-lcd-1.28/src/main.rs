//! An artificial horizon on the Waveshare ESP32-S3-LCD-1.28.
//!
//! ```text
//! sensor -> RAW -> compensate -> COMPENSATED -> attitude filter -> ATTITUDE -> screen
//!            |         ^                               ^                         ^
//!            |         +---------- CALIBRATION --------+                         |
//!            v                      ^       |                                    |
//! button -> calibrator -> PROGRESS -+       +-> flash                            |
//!                            +---------------------------------------------------+
//! ```
//!
//! See the README for how to install the tools, and for what to do if the horizon moves the wrong
//! way. Everything that can be tested without the board is not here: the filter is
//! `demo/motion`, and the drawing is in `demo/horizon`.

#![no_std]
#![no_main]

mod button;
mod mounting;
mod screen;
mod sensor;
mod store;

use button::Button;
use embassy_executor::Spawner;
use embassy_time::Duration;
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_backtrace as _;
use esp_bootloader_esp_idf::partitions::FlashStorage;
use esp_hal::{
    clock::CpuClock,
    flash,
    gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
    i2c::master::{self as i2c, I2c, SoftwareTimeout},
    spi::master::{self as spi, Spi},
    time::{Duration as HalDuration, Rate},
    timer::timg::TimerGroup,
};
use gc9a01::AsyncSpiInterface;
use horizon::{Director, Frame};
use motion::{
    Calibrate, Compensate, Leveler, Start,
    attitude::{Attitude, AttitudeFilter, Noise},
    imu::{Calibration, Calibrator, Imu, Progress},
};
use mounting::MOUNTING;
use screen::Screen;
use sensor::{MotionSensor, Report, only_good};
use static_cell::ConstStaticCell;
use store::Store;
use surf::{
    Merge,
    control::Timed,
    nalgebra::Vector3,
    ops::Decimate,
    prelude::*,
    time::{Sampler, Timeout},
};

esp_bootloader_esp_idf::esp_app_desc!();

/// How often to read the sensor. The filter wants 50 per second or more.
const PERIOD: Duration = Duration::from_millis(5);

/// What the sensor measured, in its own axes and without any correction. Drawing a picture takes a
/// few milliseconds, so leave room for some readings meanwhile.
static RAW: Broadcast<Sample<Imu<f32>>, 16, 3> = Broadcast::new(Overflow::DropOldest);

/// The same without the sensor's errors, and in the board's axes: right, far edge, and up out of the
/// screen. Listen to this one if you want to use the measurements.
static COMPENSATED: Broadcast<Sample<Imu<f32>>, 16, 1> = Broadcast::new(Overflow::DropOldest);

/// How the board is held. The screen is slower than the filter and only wants the newest.
static ATTITUDE: Latest<Sample<Attitude<f32>>, 1> = Latest::new();

/// Somebody pressed the button.
static START: Broadcast<Sample<Start>, 2, 1> = Broadcast::new(Overflow::DropOldest);

/// How the calibration is going.
static PROGRESS: Broadcast<Sample<Progress<f32>>, 4, 2> = Broadcast::new(Overflow::DropOldest);

/// A new calibration that worked.
static CALIBRATION: Latest<Sample<Calibration<f32>>, 3> = Latest::new();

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

    // DMA sends the picture in the background, so that the other riders can run. It can only read
    // from RAM, but commands may be constants, which the compiler puts into flash. So the processor
    // sends everything short by itself.
    let config = spi::Config::default()
        .with_frequency(Rate::from_mhz(40))
        .with_min_async_transfer_size(64);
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
            Timeout::new(
                Merge::new(ATTITUDE.rx(), PROGRESS.rx()),
                Duration::from_millis(500),
            ),
            Director::new(MOUNTING),
            screen,
        )
    );
    launch!(
        spawner,
        report = Rider::new(RAW.rx(), Decimate::new(200), Report::new(&RAW))
    );

    let config = flash::Config::default();
    let flash = FlashStorage::new(chip.FLASH, config).expect("the chip has flash");
    let mut store = Store::new(flash);
    let saved = store.load();
    log::info!("calibration found: {}", saved.is_some());
    // How far off the gyroscope may be, in rad/s. Its offset changes with the temperature, so allow
    // for 1 °/s even with a calibration. Without one, allow for 6 °/s.
    let offset_sigma = if saved.is_some() { 0.02 } else { 0.1 };
    let saved = saved.unwrap_or_else(Calibration::none);
    launch!(
        spawner,
        estimate[offset_sigma: f32] = Rider::new(
            // A new calibration makes it start over.
            Merge::new(COMPENSATED.rx(), CALIBRATION.rx()),
            Leveler::new(Timed::new(
                AttitudeFilter::new(Noise::default()).with_bias(Vector3::zeros(), offset_sigma),
            )),
            ATTITUDE.tx(),
        )
    );
    launch!(
        spawner,
        compensate[saved: Calibration<f32>] = Rider::new(
            Merge::new(RAW.rx(), CALIBRATION.rx()),
            Compensate::new(saved).then(map(|reading| MOUNTING.turn(reading))),
            COMPENSATED.tx(),
        )
    );

    let pull_up = InputConfig::default().with_pull(Pull::Up);
    let button = Button::new(Input::new(chip.GPIO0, pull_up));
    launch!(
        spawner,
        press[button: Button] = Rider::new(button, Pass, START.tx())
    );
    launch!(
        spawner,
        calibrate = Rider::new(
            Merge::new(RAW.rx(), START.rx()),
            Calibrate::new(Calibrator::new()),
            PROGRESS.tx(),
        )
    );
    launch!(
        spawner,
        finish = Rider::new(PROGRESS.rx(), ride_fn(result), CALIBRATION.tx())
    );
    launch!(
        spawner,
        keep[store: Store] = Rider::new(CALIBRATION.rx(), Pass, store)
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

/// Lets only calibrations through that worked.
fn result(progress: Sample<Progress<f32>>) -> Option<Sample<Calibration<f32>>> {
    let Progress::Done(found) = progress.value else {
        return None;
    };
    Some(progress.map(|_| found.calibration))
}
