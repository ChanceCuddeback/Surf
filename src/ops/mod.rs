//! Ready-made logic for time series.
//!
//! Everything here is generic over the float type and works on [`Sample`]s, so
//! outputs keep the timestamp of the sample that caused them unless noted.
//! They also pass on its timing error, or the largest one if several samples took part.
//!
//! [`Sample`]: crate::Sample

mod filter;
mod map;
mod threshold;
mod window;

pub use filter::{Decimate, Latency, LowPass, Rate, WithSigma};
pub use map::{Map, map};
pub use threshold::{Crossing, SureThreshold, Threshold};
pub use window::{RollingMean, RollingStats, Stats, Windowed};
