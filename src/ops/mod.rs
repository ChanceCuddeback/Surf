//! Ready-made logic for time series.
//!
//! Everything here is generic over the float type and works on [`Sample`]s, so
//! outputs keep the timestamp of the sample that caused them unless noted.
//!
//! [`Sample`]: crate::Sample

mod filter;
mod threshold;
mod window;

pub use filter::{Decimate, Latency, LowPass, Rate};
pub use threshold::{Crossing, Threshold};
pub use window::{RollingMean, RollingStats, Stats, Windowed};
