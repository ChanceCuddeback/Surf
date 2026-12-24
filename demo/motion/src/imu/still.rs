use skeg::{
    nalgebra,
    real::{Real, real},
};

use super::Imu;

/// How long readings may be missing while the device is held still, in µs.
const LONGEST_GAP: u64 = 200_000;

/// The readings since a device last moved.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(bound(
    serialize = "T: nalgebra::Scalar + serde::Serialize",
    deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
))]
pub struct Rest<T> {
    /// From the first to the last of them, in µs.
    pub micros: u64,
    /// How many there are.
    pub readings: u32,
    /// Their average.
    pub mean: Imu<T>,
}

impl<T: Real> Rest<T> {
    pub(crate) const fn new(first: Imu<T>) -> Self {
        Self {
            micros: 0,
            readings: 1,
            mean: first,
        }
    }

    /// Adds a reading that came `since_last` µs after the last one, or starts over if the device moved.
    pub(crate) fn add(&mut self, new: Imu<T>, since_last: u64) {
        let gyro = new.gyro - self.mean.gyro;
        let accel = new.accel - self.mean.accel;
        // 3 °/s, and a tilt by 2 degrees. Noise stays far below that.
        let moved = gyro.amax() > real(0.05) || accel.amax() > real(0.35);
        if moved || since_last > LONGEST_GAP {
            *self = Self::new(new);
            return;
        }
        self.readings = self.readings.saturating_add(1);
        self.micros = self.micros.saturating_add(since_last);
        let part = T::one() / real::<T>(f64::from(self.readings));
        self.mean.gyro += gyro * part;
        self.mean.accel += accel * part;
    }
}
