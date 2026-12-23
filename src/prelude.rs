//! What nearly every pipeline needs, for `use surf::prelude::*;`.
//!
//! ```
//! use surf::prelude::*;
//!
//! let mut double = ride_fn(|n: u32| Some(2 * n)).then(Pass);
//! assert_eq!(double.ride(4), Some(8));
//! ```

pub use crate::{
    Pass, Ride, RideExt, Rider, Sample, Sink, Source, launch,
    ops::map,
    ride_fn,
    wave::{Broadcast, Latest, Overflow, Queue},
};
