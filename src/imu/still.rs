use embassy_time::{Duration, Instant};

use super::Imu;
use crate::{
    Sample,
    kalman::{Real, real},
};

/// How long readings may be missing while the device is held still.
const LONGEST_GAP: Duration = Duration::from_millis(200);

/// Readings since the device last moved.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub(crate) struct Window<T> {
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    since: Instant,
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    until: Instant,
    pub(crate) readings: u32,
    pub(crate) mean: Imu<T>,
}

impl<T: Real> Window<T> {
    /// How long the device has been still.
    pub(crate) const fn lasts(&self) -> Duration {
        self.until.saturating_duration_since(self.since)
    }

    pub(crate) const fn new(first: Sample<Imu<T>>) -> Self {
        Self {
            since: first.at,
            until: first.at,
            readings: 1,
            mean: first.value,
        }
    }

    /// Adds a reading, or starts over if the device moved.
    pub(crate) fn add(&mut self, new: Sample<Imu<T>>) {
        let gyro = new.value.gyro - self.mean.gyro;
        let accel = new.value.accel - self.mean.accel;
        // 3 °/s, and a tilt by 2 degrees. Noise stays far below that.
        let moved = gyro.amax() > real(0.05) || accel.amax() > real(0.35);
        if moved || new.at.saturating_duration_since(self.until) > LONGEST_GAP {
            *self = Self::new(new);
            return;
        }
        self.readings += 1;
        self.until = new.at;
        let part = T::one() / real::<T>(f64::from(self.readings));
        self.mean.gyro += gyro * part;
        self.mean.accel += accel * part;
    }
}
