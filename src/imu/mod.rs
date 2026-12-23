//! Readings of a motion sensor (IMU): how fast something turns, and what pushes on it.
//!
//! # Calibration
//!
//! No sensor is perfect. A still gyroscope does not read 0, and an accelerometer has offsets,
//! scales that are off by a few percent, and axes that are not quite at right angles. That turns
//! into a tilt that is wrong by degrees, and nothing later on can notice it.
//!
//! [`Calibrator`] finds a [`Calibration`] while you hold the device in different positions, and
//! [`Compensate`] applies it:
//!
//! ```text
//! sensor -> RAW -> Compensate -> COMPENSATED -> AttitudeFilter -> ATTITUDE
//!            |         ^
//!            |         +---- CALIBRATION
//!            v                    ^
//!   START -> Calibrator ----------+
//! ```
//!
//! Both waves carry an [`Imu`], so whatever listens to one can listen to the other.
//!
//! The only thing it relies on is that gravity is equally strong in all positions. That is why
//! the positions do not have to be exact. It also means that it cannot find everything:
//!
//! - **How the sensor is turned in its case.** For that you need something that is known to be level.
//! - **The gyroscope's scale.** It has to turn by a known angle for that.
//! - **Changes with temperature.** Let the device warm up first, and calibrate again if it is much
//!   colder or warmer.

mod calibration;
pub(crate) mod still;

#[cfg(feature = "black-box")]
pub use calibration::CalibratorState;
pub use calibration::{
    Calibrated, Calibration, Calibrator, Compensate, Failure, Poses, Progress, Side, Start,
};

use nalgebra::Vector3;

use crate::kalman::{Real, real};

/// The pull of gravity in m/s². The real one differs by up to 0.3 % around the world.
pub const GRAVITY: f64 = 9.806_65;

/// One reading of a gyroscope and an accelerometer that share their axes.
///
/// The axes must form a right-handed system: if x points to the right and y away from you,
/// then z points up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Imu<T> {
    /// How fast it turns around each axis, in rad/s. Positive is counterclockwise if you
    /// look at the tip of the axis.
    pub gyro: Vector3<T>,
    /// What pushes on it, in m/s². At rest that is the table, so the axis that points up
    /// reads +9.81. In free fall all are 0.
    pub accel: Vector3<T>,
}

impl<T: Real> Imu<T> {
    /// Converts from the units that most sensors use: degrees per second, and multiples of
    /// gravity.
    pub fn from_dps_and_g(gyro: [T; 3], accel: [T; 3]) -> Self {
        Self {
            gyro: Vector3::from(gyro) * real::<T>(core::f64::consts::PI / 180.0),
            accel: Vector3::from(accel) * real::<T>(GRAVITY),
        }
    }
}

#[cfg(feature = "stream")]
impl<T: postcard_schema::Schema> postcard_schema::Schema for Imu<T> {
    const SCHEMA: &'static postcard_schema::schema::NamedType = {
        use postcard_schema::schema::{DataModelType, NamedType, NamedValue};

        use crate::kalman::Numbers;

        &NamedType {
            name: "Imu",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "gyro",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "accel",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
            ]),
        }
    };
}
