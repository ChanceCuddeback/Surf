//! Combine noisy sensors into one estimate, with an honest uncertainty.
//!
//! A [`Kalman`] filter is logic like any other, built from parts you inject: a
//! [`Motion`] model that says how the state evolves, and a [`SensorModel`] per sensor
//! that says what it measures and how noisy it is.
//!
//! ```
//! use embassy_time::Instant;
//! use surf::{Either, Ride, Sample};
//! use surf::kalman::{Estimate, Kalman, LinearMotion, ScalarSensor};
//! use surf::nalgebra::{Matrix2, RowVector2, Vector2};
//!
//! // State: position in m and velocity in m/s. Accelerations are random, with a
//! // density of 0.5 m²/s³.
//! let motion = LinearMotion::constant_velocity(0.5_f32);
//! let sensors = (
//!     ScalarSensor::new(RowVector2::new(1.0, 0.0), 0.2), // position, 0.2 m noise
//!     ScalarSensor::new(RowVector2::new(0.0, 1.0), 0.05), // velocity, 0.05 m/s noise
//! );
//! // Start out ignorant: 0 m and 0 m/s, give or take 10.
//! let start = Estimate::new(Vector2::zeros(), Matrix2::identity() * 100.0);
//! let mut filter = Kalman::new(motion, sensors, start).with_gate(4.0);
//!
//! filter.ride(Sample::new(Instant::from_millis(0), Either::First(3.0)));
//! let out = filter.ride(Sample::new(Instant::from_millis(20), Either::Second(1.0)));
//! let estimate = out.unwrap().value.estimate;
//! assert!((estimate.mean[0] - 3.02).abs() < 0.01);
//! assert!(estimate.sigma(1) < 0.051);
//! ```
//!
//! On a device, feed it with [`InOrder`](crate::InOrder), which merges the sensors by
//! timestamp and yields exactly the `Either` that a pair of sensor models expects.
//!
//! # Feed it raw readings, not aligned rows
//!
//! The filter does not need its inputs to coincide. It moves the state to the exact
//! time of each reading. Rows from [`Align`](crate::align::Align) would harm it: if a
//! slow sensor is interpolated onto faster rows, one reading shows up in several
//! rows. The filter would count it as fresh evidence each time and become
//! overconfident. The same goes for sensors behind a low-pass or rolling filter,
//! whose successive outputs share the same noise. Turn those off, or accept that the
//! reported uncertainty is too small.
//!
//! # What makes it valid
//!
//! - **Exact time steps.** [`LinearMotion`] solves the differential equation over the
//!   real gap between readings, for the noise as well. Splitting a gap in two changes
//!   nothing, so the result does not depend on sample rates or jitter.
//! - **Physical noise units.** Motion noise is a density, per second. It does not need
//!   retuning when a rate changes.
//! - **It can be checked.** Every output carries its [`Verdict::surprise`]. Averaged
//!   over time this equals the number of measured values if your noise figures are
//!   right. Well above means the filter is overconfident, well below that it is too
//!   cautious.
//!
//! # What it assumes
//!
//! Noise is independent between readings, zero on average and roughly Gaussian. A
//! constant sensor bias is none of these. Add the bias to the state if another sensor
//! can reveal it. A timing error of standard deviation `s` acts like extra noise of `s`
//! times the signal's rate of change, so add its square to the variance if it matters.
//!
//! The state is a plain vector. Orientation in 3D does not fit in one and needs a
//! different kind of filter.

use embassy_time::Instant;
use nalgebra::{RealField, RowSVector, SMatrix, SVector};
use num_traits::float::FloatCore;

use crate::{Either, Ride, Sample, sample::seconds};

/// A float the filter can compute with: `f32` or `f64`.
pub trait Real: RealField + FloatCore {}

impl<T: RealField + FloatCore> Real for T {}

fn real<T: Real>(value: f64) -> T {
    nalgebra::convert(value)
}

/// What is known about a state of `N` numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate<T, const N: usize> {
    /// The most likely state.
    pub mean: SVector<T, N>,
    /// How uncertain it is, and how the errors are related.
    pub covariance: SMatrix<T, N, N>,
}

impl<T: Real, const N: usize> Estimate<T, N> {
    /// An estimate with a symmetric, positive definite covariance.
    ///
    /// For a starting point, be generous with the uncertainty. Claiming too much
    /// certainty makes the filter ignore good readings, while claiming too little only
    /// costs it a few readings to settle.
    pub const fn new(mean: SVector<T, N>, covariance: SMatrix<T, N, N>) -> Self {
        Self { mean, covariance }
    }

    /// The standard deviation of one element.
    ///
    /// # Panics
    ///
    /// If `index` is not below `N`.
    pub fn sigma(&self, index: usize) -> T {
        nalgebra::ComplexField::sqrt(self.covariance[(index, index)])
    }
}

/// How a state changes over a time step. See [`Motion`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step<T, const N: usize> {
    /// The expected new state.
    pub state: SVector<T, N>,
    /// How the new state responds to small changes in the old one (the Jacobian).
    pub transition: SMatrix<T, N, N>,
    /// Covariance of the randomness that entered during the step.
    pub noise: SMatrix<T, N, N>,
}

/// How the state evolves on its own.
///
/// Use [`LinearMotion`] if you can. Implement this yourself for nonlinear physics,
/// which makes the filter an extended Kalman filter.
pub trait Motion<T, const N: usize> {
    /// Moves `state` forward by `dt` seconds.
    fn step(&self, state: &SVector<T, N>, dt: T) -> Step<T, N>;
}

/// Motion that follows `dx/dt = rates * x + drive + noise`.
///
/// That covers drifting offsets, constant velocity, springs, and heat or charge
/// leaking away. Steps of any length are solved exactly, up to rounding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearMotion<T, const N: usize> {
    rates: SMatrix<T, N, N>,
    drive: SVector<T, N>,
    density: SMatrix<T, N, N>,
}

impl<T: Real, const N: usize> LinearMotion<T, N> {
    /// `rates` is per second. `density` is how fast random influences add variance, in
    /// units of the state squared per second. It must be symmetric.
    pub fn new(rates: SMatrix<T, N, N>, density: SMatrix<T, N, N>) -> Self {
        Self {
            rates,
            drive: SVector::zeros(),
            density,
        }
    }

    /// Adds a constant known influence per second, such as gravity.
    pub const fn with_drive(mut self, drive: SVector<T, N>) -> Self {
        self.drive = drive;
        self
    }
}

impl<T: Real> LinearMotion<T, 1> {
    /// A quantity that drifts at random, such as a temperature or a sensor bias.
    ///
    /// After `t` seconds without readings its variance has grown by `density * t`.
    pub fn random_walk(density: T) -> Self {
        Self::new(SMatrix::zeros(), SMatrix::from_element(density))
    }
}

impl<T: Real> LinearMotion<T, 2> {
    /// A position and its velocity, disturbed by random acceleration.
    ///
    /// After `t` seconds the velocity's variance has grown by `density * t`. For
    /// accelerations of about `a` that last about `t` seconds, start with `a² * t`.
    pub fn constant_velocity(density: T) -> Self {
        let (zero, one) = (T::zero(), T::one());
        Self::new(
            SMatrix::<T, 2, 2>::new(zero, one, zero, zero),
            SMatrix::<T, 2, 2>::new(zero, zero, zero, density),
        )
    }
}

impl<T: Real, const N: usize> Motion<T, N> for LinearMotion<T, N> {
    fn step(&self, state: &SVector<T, N>, dt: T) -> Step<T, N> {
        // Solve a short step with a Taylor series, then double it back up. For the
        // series to converge fast, the state must barely change in the short step.
        let half = real::<T>(0.5);
        let size = (self.rates * dt).abs();
        let speed = RealField::max(size.row_sum().max(), size.column_sum().max());
        let (mut h, mut change, mut doublings) = (dt, speed, 0);
        while change > real(0.125) && doublings < 100 {
            h *= half;
            change *= half;
            doublings += 1;
        }

        let mut transition = SMatrix::<T, N, N>::identity();
        let mut noise = self.density * h;
        let mut drive = self.drive * h;
        let (mut f, mut q, mut d) = (transition, noise, drive);
        // The remainder after 12 terms is below the precision of `f64`.
        for k in 1..=12 {
            let k = real::<T>(f64::from(k));
            let next = k + T::one();
            f = self.rates * f * (h / k);
            let grown = self.rates * q;
            q = (grown + grown.transpose()) * (h / next);
            d = self.rates * d * (h / next);
            transition += f;
            noise += q;
            drive += d;
            // Simple models are exact after a few terms.
            if f.iter()
                .chain(q.iter())
                .chain(d.iter())
                .all(|x| x.is_zero())
            {
                break;
            }
        }
        for _ in 0..doublings {
            noise += transition * noise * transition.transpose();
            drive += transition * drive;
            transition *= transition;
        }
        Step {
            state: transition * state + drive,
            transition,
            noise,
        }
    }
}

/// How well a reading fitted the prediction.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Verdict<T> {
    /// Whether the reading was used. If not, the estimate is a pure prediction.
    pub accepted: bool,
    /// The squared distance between reading and prediction, relative to its expected
    /// size (also called NIS). It averages `values` in a filter with correct noise
    /// figures. Infinite for a reading that makes no sense, such as NaN.
    pub surprise: T,
    /// How many numbers the reading had.
    pub values: usize,
}

/// The filter's output after a reading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fused<T, const N: usize> {
    /// The state at the time of the reading.
    pub estimate: Estimate<T, N>,
    /// How the reading was judged.
    pub verdict: Verdict<T>,
}

/// What is expected just before a reading is used. See [`SensorModel`].
#[derive(Clone, Copy, Debug)]
pub struct Prediction<'a, T, const N: usize> {
    estimate: &'a Estimate<T, N>,
    gate: Option<T>,
}

impl<T: Real, const N: usize> Prediction<'_, T, N> {
    /// The expected state. Linearize around this.
    pub const fn state(&self) -> &SVector<T, N> {
        &self.estimate.mean
    }

    /// Corrects the prediction with a reading of `M` numbers.
    ///
    /// - `residual`: the reading minus what `state` predicts. Wrap it if it is an angle.
    /// - `jacobian`: how the reading responds to small changes in the state.
    /// - `noise`: the reading's covariance.
    pub fn correct<const M: usize>(
        self,
        residual: SVector<T, M>,
        jacobian: SMatrix<T, M, N>,
        noise: SMatrix<T, M, M>,
    ) -> Fused<T, N> {
        let Estimate { mean, covariance } = *self.estimate;
        let reject = |surprise| Fused {
            estimate: *self.estimate,
            verdict: Verdict {
                accepted: false,
                surprise,
                values: M,
            },
        };

        let shared = jacobian * covariance;
        let expected = shared * jacobian.transpose() + noise;
        // Fails if the noise or the covariance is not a valid one, or contains NaN.
        let Some(expected) = expected.cholesky() else {
            return reject(T::infinity());
        };
        let surprise = residual.dot(&expected.solve(&residual));
        if !FloatCore::is_finite(surprise) {
            return reject(T::infinity());
        }
        if self.gate.is_some_and(|sigmas| surprise > limit(sigmas, M)) {
            return reject(surprise);
        }

        let gain = expected.solve(&shared).transpose();
        // The Joseph form. It costs more than the textbook one, but rounding cannot make
        // the covariance invalid, which matters with `f32`.
        let keep = SMatrix::<T, N, N>::identity() - gain * jacobian;
        let covariance = keep * covariance * keep.transpose() + gain * noise * gain.transpose();
        Fused {
            estimate: Estimate {
                mean: mean + gain * residual,
                covariance: symmetric(covariance),
            },
            verdict: Verdict {
                accepted: true,
                surprise,
                values: M,
            },
        }
    }
}

/// Removes the asymmetry that rounding causes.
fn symmetric<T: Real, const N: usize>(m: SMatrix<T, N, N>) -> SMatrix<T, N, N> {
    (m + m.transpose()) * real::<T>(0.5)
}

/// The surprise that `values` Gaussian numbers exceed as rarely as one Gaussian number
/// exceeds `sigmas` on one side (Wilson and Hilferty's approximation).
fn limit<T: Real>(sigmas: T, values: usize) -> T {
    let n = real::<T>(values as f64);
    let spread = real::<T>(2.0 / 9.0) / n;
    let root = T::one() - spread + sigmas * nalgebra::ComplexField::sqrt(spread);
    n * root * root * root
}

/// What a sensor measures, and how well.
///
/// Use [`ScalarSensor`] or [`LinearSensor`] if the reading is a weighted sum of the
/// state. Implement this for anything else, such as a distance or a bearing: work out
/// the residual and the Jacobian, and pass them to [`Prediction::correct`].
///
/// A pair of models handles a pair of sensors merged by
/// [`InOrder`](crate::InOrder). Nest the pairs the same way as the sources.
pub trait SensorModel<T, const N: usize> {
    /// What the sensor reports.
    type Value;

    /// Corrects the prediction with a reading.
    fn update(&self, value: &Self::Value, prediction: Prediction<'_, T, N>) -> Fused<T, N>;
}

/// A sensor that reports one number: a weighted sum of the state, plus noise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScalarSensor<T, const N: usize> {
    weights: RowSVector<T, N>,
    variance: T,
}

impl<T: Real, const N: usize> ScalarSensor<T, N> {
    /// `sigma` is the noise's standard deviation, in the unit of the reading. Measure it
    /// by logging the sensor at rest.
    pub fn new(weights: RowSVector<T, N>, sigma: T) -> Self {
        Self {
            weights,
            variance: sigma * sigma,
        }
    }
}

impl<T: Real, const N: usize> SensorModel<T, N> for ScalarSensor<T, N> {
    type Value = T;

    fn update(&self, value: &T, prediction: Prediction<'_, T, N>) -> Fused<T, N> {
        let residual = SVector::<T, 1>::new(*value) - self.weights * prediction.state();
        prediction.correct(residual, self.weights, SMatrix::from_element(self.variance))
    }
}

/// A sensor that reports `M` numbers at once, each a weighted sum of the state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearSensor<T, const N: usize, const M: usize> {
    weights: SMatrix<T, M, N>,
    noise: SMatrix<T, M, M>,
}

impl<T: Real, const N: usize, const M: usize> LinearSensor<T, N, M> {
    /// `noise` is the covariance of one reading. It must be symmetric and positive
    /// definite.
    pub const fn new(weights: SMatrix<T, M, N>, noise: SMatrix<T, M, M>) -> Self {
        Self { weights, noise }
    }
}

impl<T: Real, const N: usize, const M: usize> SensorModel<T, N> for LinearSensor<T, N, M> {
    type Value = SVector<T, M>;

    fn update(&self, value: &Self::Value, prediction: Prediction<'_, T, N>) -> Fused<T, N> {
        let residual = value - self.weights * prediction.state();
        prediction.correct(residual, self.weights, self.noise)
    }
}

impl<T, const N: usize, A: SensorModel<T, N>, B: SensorModel<T, N>> SensorModel<T, N> for (A, B) {
    type Value = Either<A::Value, B::Value>;

    fn update(&self, value: &Self::Value, prediction: Prediction<'_, T, N>) -> Fused<T, N> {
        match value {
            Either::First(value) => self.0.update(value, prediction),
            Either::Second(value) => self.1.update(value, prediction),
        }
    }
}

/// A Kalman filter, as logic for a rider. See the [module docs](self).
///
/// Emits an updated estimate for every reading. Readings must come in time order. One
/// that is older than the last is dropped, because the state has already moved on.
#[derive(Clone, Copy, Debug)]
pub struct Kalman<T, const N: usize, P, S> {
    motion: P,
    sensors: S,
    estimate: Estimate<T, N>,
    /// When `estimate` is valid. `None` until the first reading.
    at: Option<Instant>,
    gate: Option<T>,
}

impl<T: Real, const N: usize, P: Motion<T, N>, S: SensorModel<T, N>> Kalman<T, N, P, S> {
    /// `start` is what you know at the time of the first reading.
    pub const fn new(motion: P, sensors: S, start: Estimate<T, N>) -> Self {
        Self {
            motion,
            sensors,
            estimate: start,
            at: None,
            gate: None,
        }
    }

    /// Ignores readings that are too far off to be noise, such as glitches.
    ///
    /// `sigmas` sets how far. A good reading is rejected about 1 time in 740 at 3, and 1
    /// in 30 000 at 4.
    ///
    /// A gate cannot tell a bad sensor from a filter that is wrong itself. While readings
    /// are being rejected the uncertainty keeps growing, so the filter does open up again,
    /// but slowly: when it is off by `e`, only once the variance reaches about
    /// `(e / sigmas)²`. If you see a long run of rejections in [`Verdict::accepted`] and
    /// cannot wait, start a new filter. Without motion noise it never opens up.
    pub const fn with_gate(mut self, sigmas: T) -> Self {
        self.gate = Some(sigmas);
        self
    }

    /// The estimate at `at`, without any new reading.
    ///
    /// Use it to look ahead, for instance to make up for an actuator's delay. Returns
    /// `None` before the first reading, or for a time before the last one.
    pub fn predict(&self, at: Instant) -> Option<Estimate<T, N>> {
        let dt = seconds(at.checked_duration_since(self.at?)?)?;
        if dt == T::zero() {
            return Some(self.estimate);
        }
        let step = self.motion.step(&self.estimate.mean, dt);
        let moved = step.transition * self.estimate.covariance * step.transition.transpose();
        Some(Estimate {
            mean: step.state,
            covariance: symmetric(moved + step.noise),
        })
    }
}

impl<T, const N: usize, P, S> Ride<Sample<S::Value>> for Kalman<T, N, P, S>
where
    T: Real,
    P: Motion<T, N>,
    S: SensorModel<T, N>,
{
    type Out = Sample<Fused<T, N>>;

    fn ride(&mut self, input: Sample<S::Value>) -> Option<Self::Out> {
        self.at.get_or_insert(input.at);
        let estimate = self.predict(input.at)?;
        let prediction = Prediction {
            estimate: &estimate,
            gate: self.gate,
        };
        let fused = self.sensors.update(&input.value, prediction);
        self.estimate = fused.estimate;
        self.at = Some(input.at);
        Some(Sample::new(input.at, fused))
    }
}
