#![doc = include_str!("../README.md")]
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Riders are spawned on a single Embassy executor, so their futures need not be `Send`.
#![allow(async_fn_in_trait)]

#[cfg(feature = "std")]
extern crate std;

pub mod align;
pub mod clock;
pub mod halt;
#[cfg(feature = "nalgebra")]
pub mod health;
mod interpolate;
#[cfg(feature = "nalgebra")]
pub mod kalman;
mod launch;
mod merge;
pub mod ops;
pub mod replay;
mod rider;
mod sample;
#[cfg(feature = "std")]
pub mod stress;
pub mod time;
mod uncertain;
mod wake;
pub mod wave;

pub use embassy_futures::select::Either;
pub use interpolate::{Angle, Fraction, Held, Interpolate, Linear};
pub use merge::{InOrder, Merge};
#[cfg(feature = "nalgebra")]
pub use nalgebra;
pub use rider::{Pass, Ride, RideExt, RideFn, Rider, Sink, Source, Then, ride_fn};
pub use sample::{Sample, TimeError};
pub use uncertain::Uncertain;
pub use wake::Wake;
