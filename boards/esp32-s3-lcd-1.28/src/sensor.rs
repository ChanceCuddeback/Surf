//! The QMI8658 motion sensor.

use embassy_time::{Delay, Duration, Timer};
use esp_hal::{Async, i2c::master::I2c};
use qmi8658::{
    DeviceAddress, Qmi8658Async,
    config::{AccelConfig, Config, GyroConfig},
    interface::I2cInterface,
    registers::{AccelOdr, AccelRange, GyroRange, LpfMode, Odr},
};
use surf::{
    Sample, Sink,
    imu::{GRAVITY, Imu},
    time::Sensor,
    wave::Broadcast,
};

/// Up to 8 g and 1024 °/s, which is faster than a hand. The sensor measures 448 times per second
/// and we read it 200 times, so its filter removes what is too fast for that.
const CONFIG: Config = Config::new()
    .with_accel(
        AccelConfig::new(AccelRange::G8, AccelOdr::SixDof(Odr::Hz448)).with_lpf(LpfMode::Pct13_37),
    )
    .with_gyro(GyroConfig::new(GyroRange::Dps1024, Odr::Hz448).with_lpf(LpfMode::Pct13_37));

type Bus = I2c<'static, Async>;

/// The sensor did not answer.
#[derive(Clone, Copy, Debug)]
pub struct NoAnswer;

/// The motion sensor on the board.
pub struct MotionSensor {
    driver: Qmi8658Async<I2cInterface<Bus>, Delay>,
    failed: u32,
}

impl MotionSensor {
    /// Waits until the sensor answers and is set up.
    pub async fn find(mut bus: Bus) -> Self {
        // One pin of the sensor selects the address, and the documentation does not say which.
        let address = loop {
            // It needs 15 ms after power comes on.
            Timer::after(Duration::from_millis(50)).await;
            let mut found = None;
            for address in [DeviceAddress::Primary, DeviceAddress::Secondary] {
                let mut id = [0];
                let asked = bus.write_read_async(address.as_u8(), &[0], &mut id).await;
                if asked.is_ok() && id == [0x05] {
                    found = Some(address);
                }
            }
            if let Some(address) = found {
                break address;
            }
            log::warn!("no motion sensor, trying again");
            Timer::after(Duration::from_secs(1)).await;
        };
        log::info!("motion sensor at address {:#04x}", address.as_u8());

        let mut driver = Qmi8658Async::new_i2c(bus, address, Delay);
        while let Err(error) = driver.init(CONFIG).await {
            log::warn!("motion sensor: {error:?}, trying again");
            Timer::after(Duration::from_secs(1)).await;
        }
        // The gyroscope needs this long to start. Until then it reads nonsense.
        Timer::after(Duration::from_millis(200)).await;
        Self { driver, failed: 0 }
    }
}

impl Sensor for MotionSensor {
    type Value = Result<Imu<f32>, NoAnswer>;

    async fn read(&mut self) -> Self::Value {
        match self.driver.read_sample().await {
            Ok(sample) => {
                self.failed = 0;
                Ok(Imu::from_dps_and_g(sample.gyro_dps, sample.accel_g))
            }
            Err(error) => {
                self.failed += 1;
                // Once per second, or the log would take more time than everything else.
                if self.failed % 200 == 1 {
                    log::warn!("motion sensor: {error:?}, {} in a row", self.failed);
                }
                Err(NoAnswer)
            }
        }
    }
}

/// Lets only real readings through. If there are none for a while, the screen says so.
pub fn only_good(reading: Sample<Result<Imu<f32>, NoAnswer>>) -> Option<Sample<Imu<f32>>> {
    let good = reading.value.ok()?;
    Some(reading.map(|_| good))
}

/// Writes readings to the log, to find out how the sensor is mounted.
pub struct Report<const CAP: usize, const SUBS: usize> {
    wave: &'static Broadcast<Sample<Imu<f32>>, CAP, SUBS>,
}

impl<const CAP: usize, const SUBS: usize> Report<CAP, SUBS> {
    /// `wave` is where the readings come from. It knows how many were lost.
    pub const fn new(wave: &'static Broadcast<Sample<Imu<f32>>, CAP, SUBS>) -> Self {
        Self { wave }
    }
}

impl<const CAP: usize, const SUBS: usize> Sink<Sample<Imu<f32>>> for Report<CAP, SUBS> {
    /// Keep it below 128 characters. More does not fit into the port's memory, and everything else
    /// would have to wait.
    async fn put(&mut self, reading: Sample<Imu<f32>>) {
        let up = reading.value.accel / GRAVITY as f32;
        let turn = reading.value.gyro.map(f32::to_degrees);
        log::info!(
            "up {:+.2} {:+.2} {:+.2} g, turn {:+.0} {:+.0} {:+.0} deg/s, lost {}",
            up.x,
            up.y,
            up.z,
            turn.x,
            turn.y,
            turn.z,
            self.wave.lost(),
        );
    }
}
