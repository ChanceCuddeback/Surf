use crate::{Fraction, Interpolate, Linear};

/// A value and how uncertain it is.
///
/// Get one from a sensor with [`WithSigma`](crate::ops::WithSigma), or from a Kalman
/// filter's estimate. Decide with
/// [`Threshold::when_sure`](crate::ops::Threshold::when_sure).
///
/// Interpolating and averaging it blend the uncertainty like the value. That is the right
/// answer if the errors of all samples are the same, and too cautious if they are
/// independent. It never claims that averaging removed an error it knows nothing about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct Uncertain<T> {
    /// The most likely value.
    pub value: T,
    /// Its standard deviation, in the same unit.
    pub sigma: T,
}

impl<T: Interpolate> Interpolate for Uncertain<T> {
    fn interpolate(&self, later: &Self, fraction: Fraction) -> Option<Self> {
        Some(Self {
            value: self.value.interpolate(&later.value, fraction)?,
            sigma: self.sigma.interpolate(&later.sigma, fraction)?,
        })
    }
}

impl<T: Linear> Linear for Uncertain<T> {}
