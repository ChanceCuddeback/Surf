//! Finds out how a device is held, from its motion sensor (IMU).
//!
//! - [`attitude`]: which way is up, from a gyroscope and an accelerometer.
//! - [`imu`]: a reading of such a sensor, and a calibration that somebody does by hand.
//! - [`riders`]: how to connect these two in Surf, with a calibration that can change while they run.
//!
//! The first two are math on top of [`skeg`] and know nothing about Surf. They are about one kind of sensor, so they
//! are not in Skeg itself. Once a second project needs them, they should move into a library for such models.
#![no_std]

pub mod attitude;
pub mod imu;
pub mod riders;
mod schema;
mod time;

pub use riders::{Calibrate, Compensate, Leveler, Start};
