#![doc = include_str!("../README.md")]
#![no_std]
// Tests may do all this, so it cannot be in `Cargo.toml`.
#![cfg_attr(
    not(test),
    warn(
        clippy::cast_possible_truncation,
        clippy::cast_possible_wrap,
        clippy::cast_sign_loss,
        clippy::expect_used,
        clippy::float_cmp,
        clippy::unwrap_used
    )
)]
#![expect(
    async_fn_in_trait,
    reason = "that of a rider is `Send` if its parts are, and only an interrupt executor needs it"
)]

#[cfg(feature = "std")]
extern crate std;

/// Compiles the examples in the guide.
#[cfg(all(doctest, feature = "std"))]
#[doc = include_str!("../docs/RIDERS.md")]
struct Guide;

pub mod align;
#[cfg(feature = "nalgebra")]
pub mod attitude;
pub mod background;
#[cfg(feature = "black-box")]
pub mod black_box;
#[cfg(feature = "stream")]
pub mod camera;
pub mod clock;
#[cfg(feature = "stream")]
pub mod codec;
#[cfg(feature = "nalgebra")]
pub mod control;
mod counter;
#[cfg(feature = "stream")]
pub mod def;
#[cfg(feature = "flash")]
pub mod flash;
pub mod halt;
#[cfg(feature = "nalgebra")]
pub mod health;
#[cfg(feature = "nalgebra")]
pub mod imu;
mod interpolate;
#[cfg(feature = "nalgebra")]
pub mod kalman;
mod launch;
#[cfg(all(feature = "stream", feature = "nalgebra"))]
pub mod lidar;
#[cfg(feature = "stream")]
pub mod link;
mod merge;
mod meter;
#[cfg(feature = "black-box")]
mod narrow;
mod opaque;
pub mod ops;
#[cfg(feature = "stream")]
pub mod pack;
pub mod prelude;
pub mod replay;
mod rider;
#[cfg(feature = "black-box")]
mod ring;
mod sample;
#[cfg(feature = "std")]
pub mod stress;
pub mod time;
mod uncertain;
mod wake;
pub mod watch;
pub mod wave;

pub use counter::Counter;
pub use interpolate::{Angle, Fraction, Held, Interpolate, Linear};
pub use merge::{Either, InOrder, Merge};
#[cfg(feature = "nalgebra")]
pub use nalgebra;
#[cfg(feature = "stream")]
pub use postcard_schema;

pub use embassy_time::TICK_HZ;
pub use rider::{Pass, PutInto, Ride, RideExt, RideFn, Rider, Sink, Source, Then, ride_fn};
pub use sample::{Sample, TimeError};
pub use skeg;
pub use uncertain::Uncertain;
pub use wake::Wake;
#[cfg(feature = "black-box")]
pub use {postcard, serde};
