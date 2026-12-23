//! Which way is up: 3D orientation from a gyroscope and an accelerometer.
//!
//! [`AttitudeFilter`] is a Kalman filter for orientation. The gyroscope says how the board
//! turns, and that is precise for seconds but drifts over minutes. The accelerometer feels
//! gravity, which never drifts, but every shake disturbs it. The filter takes the best of both,
//! and finds out how far off the gyroscope is on the way.
//!
//! ```
//! use embassy_time::Instant;
//! use surf::{Ride, Sample, attitude::{AttitudeFilter, Noise}, imu::Imu};
//!
//! let mut filter = AttitudeFilter::new(Noise::default());
//!
//! // Lying on its side: gravity is felt along y and not along z.
//! let reading = Imu::from_dps_and_g([0.0_f32, 0.0, 0.0], [0.0, 1.0, 0.0]);
//! let out = filter.ride(Sample::new(Instant::from_millis(0), reading)).unwrap();
//! assert!((out.value.roll().to_degrees() - 90.0).abs() < 0.01);
//! ```
//!
//! # What it cannot know
//!
//! - **North.** Gravity says nothing about it. [`Attitude::yaw`] starts at 0 and drifts, and
//!   [`Attitude::yaw_sigma`] says how far. Only a compass or a camera could help.
//! - **The gyroscope's error around the vertical axis,** for the same reason. It shows once the
//!   board lies still in another position. [`Attitude::covariance`] tells which axis is still
//!   unknown.
//! - **Tilt while it speeds up steadily.** In a car that accelerates with 1 m/s², "up" is felt 6°
//!   off. The filter bridges that with the gyroscope: it is off by 0.2° after 2 seconds, by 2.4°
//!   after 10, and by all of it in the end. If the push is there from the first reading, nothing
//!   gives it away. The same goes for a long curve.
//!
//! # How exact it is
//!
//! In simulations of a hand that swings the board by about 15° around each axis, with a cheap
//! gyroscope that nobody calibrated:
//!
//! | Distance to the joint | Typical error of the tilt | In 95 % of all cases |
//! |---|---|---|
//! | 0 | 0.1° | 0.2° |
//! | 10 cm | 0.2° | 0.3° |
//! | 20 cm | 0.3° to 0.5° | 0.5° to 1.1° |
//! | 35 cm | 0.4° | 0.8° |
//!
//! That is if it **lies still for a second first**, because the filter learns the gyroscope's
//! offset only then. If it moves from the start, errors of 2° to 4° are normal until it lies still
//! for the first time. [`Attitude::tilt_sigma`] says so.
//!
//! # What it needs
//!
//! - Both sensors read at the same moment, 50 times per second or more. The turning rate between
//!   two readings is taken to change evenly.
//! - A gyroscope that does not hit its limit. The filter cannot tell, and will be off by what
//!   was cut away.
//! - A sensor whose axes are right. An accelerometer that is off by 0.1 m/s² tilts everything by
//!   0.6°, and the filter cannot see that. Correct such errors before, see
//!   [calibration](crate::imu#calibration).
//!
//! # How it works
//!
//! An orientation is not a plain vector, so [`Kalman`](crate::kalman::Kalman) cannot
//! estimate it. This filter keeps it as a quaternion, and estimates the small error around that:
//! three angles and the gyroscope's three offsets. After each reading the error is moved into the
//! quaternion. (This is known as a multiplicative extended Kalman filter.) It has no position in
//! which it stops working, such as straight up.
//!
//! The difficult part is that whatever turns is also pushed. Three rules deal with that:
//!
//! - The faster it turns, the less the accelerometer counts, see [`Noise::arm`].
//! - The gyroscope's offset is only learned while the device is still. Otherwise the filter would
//!   explain a swing with an offset, and that error feeds itself.
//! - Readings within 0.1 s are pushed in the same way, so they do not count as independent. That is
//!   why the claimed uncertainty is honest, and why it does not depend on the sample rate.

use embassy_time::{Duration, Instant};
use nalgebra::{
    ComplexField, Matrix2, Matrix2x6, Matrix3, Matrix6, UnitQuaternion, Vector2, Vector3, Vector6,
};
use num_traits::float::FloatCore;

use crate::{
    Either, Ride, Sample,
    counter::{Counter, Dropped},
    imu::{Calibration, GRAVITY, Imu, still::Window},
    kalman::{Estimate, Offset, Prediction, Real, Verdict, real, symmetric},
    sample::{Late, seconds},
};

/// How far the sensors can be trusted.
///
/// The [default](Self::default) suits cheap sensors in a device that people hold and move.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Noise<T> {
    /// How much the gyroscope scatters, in rad/s/√Hz. After a second, the angle is off by about
    /// this many radians. Datasheets call it noise density and use °/s/√Hz. Take a few times more
    /// than that, to make up for axes that are not perfectly aligned and scaled.
    pub gyro: T,
    /// How fast the gyroscope's offset wanders, in rad/s²/√Hz. After a second, the offset has
    /// changed by about this many rad/s. It mostly follows the temperature.
    pub drift: T,
    /// How strongly the device is usually pushed around while it moves, in m/s². A larger figure
    /// makes the filter calmer, and slower to correct itself. It does not depend on how often you
    /// read the sensor, because a movement lasts: readings within 0.1 s count as one.
    pub accel: T,
    /// How far the device usually is from the joint around which it turns, such as a wrist, in m.
    /// The faster it turns, the more it is pushed then. With 0, the filter believes that it turns
    /// around itself.
    pub arm: T,
}

impl<T: Real> Default for Noise<T> {
    /// 0.001 rad/s/√Hz, 0.0001 rad/s²/√Hz, 0.5 m/s² and 0.2 m.
    fn default() -> Self {
        Self {
            gyro: real(0.001),
            drift: real(0.000_1),
            accel: real(0.5),
            arm: real(0.2),
        }
    }
}

/// An orientation, and how sure it is.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Attitude<T> {
    /// Turns directions as the sensor sees them into directions in the room, where z is up.
    pub orientation: UnitQuaternion<T>,
    /// How fast it turns around the sensor's axes, in rad/s, without the gyroscope's offset.
    pub rate: Vector3<T>,
    /// What the gyroscope reads when it does not turn, in rad/s.
    pub bias: Vector3<T>,
    /// How uncertain this is, and how the errors are related: first the angles around the
    /// sensor's axes in rad, then the bias in rad/s.
    pub covariance: Matrix6<T>,
    /// How well the accelerometer's reading fitted. Not accepted means that it made no sense, such
    /// as NaN or exactly 0, and that only the gyroscope was used. The surprise is
    /// normally far below 2, because each reading only counts as a part of a longer push.
    pub verdict: Verdict<T>,
}

/// What most riders need of an [`Attitude`], for waves on small chips.
///
/// With `f32`, a [`Sample`] of it has 56 bytes instead of 216 on a 32-bit chip. Shorten it in the filter's own rider,
/// so that the large one never gets into a wave:
///
/// ```
/// use surf::{Sample, attitude::{Attitude, AttitudeFilter, Noise}, prelude::*};
///
/// let filter = AttitudeFilter::<f32>::new(Noise::default())
///     .then(map(|attitude: Attitude<f32>| attitude.brief()));
/// ```
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Brief<T> {
    /// Turns directions as the sensor sees them into directions in the room, where z is up.
    pub orientation: UnitQuaternion<T>,
    /// How fast it turns around the sensor's axes, in rad/s, without the gyroscope's offset.
    pub rate: Vector3<T>,
    /// The standard deviation of the tilt in rad. See [`Attitude::tilt_sigma`].
    pub tilt_sigma: T,
    /// The standard deviation of the yaw in rad. See [`Attitude::yaw_sigma`].
    pub yaw_sigma: T,
    /// Whether the accelerometer's reading made sense. See [`Attitude::verdict`].
    pub accepted: bool,
}

impl<T: Real> PartialEq for Brief<T> {
    fn eq(&self, other: &Self) -> bool {
        self.orientation == other.orientation
            && self.rate == other.rate
            && self.tilt_sigma == other.tilt_sigma
            && self.yaw_sigma == other.yaw_sigma
            && self.accepted == other.accepted
    }
}

// `nalgebra` compares quaternions only for floats, which a derive does not ask for.
impl<T: Real> PartialEq for Attitude<T> {
    fn eq(&self, other: &Self) -> bool {
        self.orientation == other.orientation
            && self.rate == other.rate
            && self.bias == other.bias
            && self.covariance == other.covariance
            && self.verdict == other.verdict
    }
}

/// The directions of something with an `orientation`.
macro_rules! directions {
    ($name:ident) => {
        impl<T: Real> $name<T> {
            /// The direction that is up, as the sensor sees it. Its length is 1.
            ///
            /// Prefer this over angles in calculations. It has no jumps, and no drift.
            pub fn up(&self) -> Vector3<T> {
                self.orientation.inverse_transform_vector(&Vector3::z())
            }

            /// The angle around the sensor's x axis in rad, from -π to π. Positive lifts the y axis.
            pub fn roll(&self) -> T {
                let up = self.up();
                up.y.atan2(up.z)
            }

            /// The angle of the sensor's x axis below the horizon in rad, from -π/2 to π/2.
            ///
            /// Positive **lowers** the x axis, because that is a counterclockwise turn around y. If x
            /// points forward and you want the nose's height, change the sign.
            pub fn pitch(&self) -> T {
                let up = self.up();
                (-up.x).atan2(ComplexField::sqrt(up.y * up.y + up.z * up.z))
            }

            /// The direction of the sensor's x axis seen from above in rad, from -π to π, compared to the
            /// start. Positive is counterclockwise. It drifts, and means nothing if x points straight up
            /// or down.
            pub fn yaw(&self) -> T {
                let forward = self.orientation.transform_vector(&Vector3::x());
                forward.y.atan2(forward.x)
            }
        }
    };
}

directions!(Attitude);
directions!(Brief);

impl<T: Real> Attitude<T> {
    /// The same without the covariance and the bias, in a quarter of the memory.
    pub fn brief(&self) -> Brief<T> {
        Brief {
            orientation: self.orientation,
            rate: self.rate,
            tilt_sigma: self.tilt_sigma(),
            yaw_sigma: self.yaw_sigma(),
            accepted: self.verdict.accepted,
        }
    }

    /// The standard deviation of the tilt in rad, around each horizontal axis.
    ///
    /// It covers noise, movement as described by [`Noise`], and the gyroscope's offset. It does not
    /// cover what nobody can see from inside: a push that lasts for many seconds, or an accelerometer
    /// that is off, see [calibration](crate::imu#calibration).
    pub fn tilt_sigma(&self) -> T {
        let all = self.angles().trace();
        root((all - self.vertical_variance()) * real::<T>(0.5))
    }

    /// The standard deviation of the angle around the vertical axis in rad, compared to the start.
    /// It stops growing at 104°, which means that it could be any direction.
    pub fn yaw_sigma(&self) -> T {
        root(self.vertical_variance())
    }

    fn vertical_variance(&self) -> T {
        let up = self.up();
        up.dot(&(self.angles() * up))
    }

    fn angles(&self) -> Matrix3<T> {
        self.covariance.fixed_view::<3, 3>(0, 0).into_owned()
    }
}

/// The square root of something that only rounding can make negative.
fn root<T: Real>(value: T) -> T {
    ComplexField::sqrt(FloatCore::max(value, T::zero()))
}

/// How long a push lasts, in seconds. Readings that are closer together are pushed in the same
/// way, so they do not count as independent.
const PUSH: f64 = 0.1;

/// Over how many seconds to smooth the change of the turning rate, because the gyroscope's noise
/// would look like very fast changes.
const SMOOTH: f64 = 0.02;

/// How long the device must be still before the filter believes it.
const CALM: Duration = Duration::from_millis(500);

/// How strongly a device is pushed that is still, in m/s²: a table that shakes, and the sensor's own
/// noise.
const STILL: f64 = 0.1;

/// The variance of an angle if any direction is as likely as any other.
fn anywhere<T: Real>() -> T {
    T::pi() * T::pi() * real::<T>(1.0 / 3.0)
}

/// What the filter knows after a reading.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
struct Known<T> {
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    at: Instant,
    orientation: UnitQuaternion<T>,
    bias: Vector3<T>,
    covariance: Matrix6<T>,
    /// The last reading of the gyroscope.
    gyro: Vector3<T>,
    /// How fast that changes, in rad/s², smoothed.
    spin: Vector3<T>,
    /// The readings since the device last moved.
    window: Window<T>,
}

/// A Kalman filter for orientation, as logic for a rider. See the [module docs](self).
///
/// Emits an [`Attitude`] for every reading, starting with the first one that makes sense. The
/// first one also decides where up is, so it settles faster if the device is held still then.
///
/// Nothing comes out for a reading without a valid turning rate, such as NaN, or for one that is
/// older than the last. After 8 of those in a row, it takes the last timestamp for wrong and starts
/// over, as after a gap. If the gyroscope fails for good, the output stops, so watch it with a
/// [`Timeout`](crate::time::Timeout) or `trip_if_idle`.
#[derive(Clone, Copy, Debug)]
pub struct AttitudeFilter<T> {
    noise: Noise<T>,
    bias: Vector3<T>,
    bias_sigma: T,
    longest_gap: Duration,
    known: Option<Known<T>>,
    late: Late,
    dropped: Dropped,
}

impl<T: Real> AttitudeFilter<T> {
    /// A filter that knows nothing yet, for a gyroscope that may be off by about 5 °/s.
    pub fn new(noise: Noise<T>) -> Self {
        Self {
            noise,
            bias: Vector3::zeros(),
            bias_sigma: real(0.1),
            longest_gap: Duration::from_millis(200),
            known: None,
            late: Late::default(),
            dropped: Dropped::NOWHERE,
        }
    }

    /// Says what the gyroscope reads when it does not turn, give or take `sigma`, in rad/s.
    ///
    /// With a good value, the filter is precise from the start, and the yaw drifts less. Do not claim
    /// too much: an offset that is more than about 3 `sigma` away looks like a slow turn, and is
    /// never learned.
    #[must_use]
    pub const fn with_bias(mut self, bias: Vector3<T>, sigma: T) -> Self {
        self.bias = bias;
        self.bias_sigma = sigma;
        self
    }

    /// Finds up anew if no reading comes for longer than `gap`. It is 200 ms unless you change
    /// it.
    ///
    /// Nobody knows how the board turned in that time. The yaw is kept as a guess, and
    /// [`Attitude::yaw_sigma`] jumps to over 100°. What is known about the bias stays.
    #[must_use]
    pub const fn with_longest_gap(mut self, gap: Duration) -> Self {
        self.longest_gap = gap;
        self
    }

    /// Counts readings that are dropped, because they are late, contain NaN or
    /// come before gravity could be felt.
    #[must_use]
    pub const fn count_dropped(mut self, counter: &'static Counter) -> Self {
        self.dropped = Dropped(Some(counter));
        self
    }

    /// Uses a reading, or drops it.
    fn update(&mut self, input: Sample<Imu<T>>) -> Option<Sample<Attitude<T>>> {
        let Sample { at, value, .. } = input;
        if !value.gyro.iter().all(|rate| FloatCore::is_finite(*rate)) {
            return None;
        }
        let Some(last) = &self.known else {
            // The yaw is 0 by definition.
            let known = self.level(input, &self.nothing(input), T::zero())?;
            return Some(self.finish(input, known, None));
        };
        if self.late.drops(at, last.at) {
            return None;
        }
        // If the clock went back, nobody knows how long the gap was.
        let gap = at.checked_duration_since(last.at);
        let Some(gap) = gap.filter(|gap| *gap <= self.longest_gap) else {
            let known = self.level(input, last, anywhere())?;
            return Some(self.finish(input, known, None));
        };
        let dt = seconds(gap)?;
        let mut known = self.turn(last, input, dt);
        let verdict = self.correct(&mut known, &value.accel, dt);
        Some(self.finish(input, known, Some(verdict)))
    }

    /// What is known before the first reading.
    fn nothing(&self, first: Sample<Imu<T>>) -> Known<T> {
        let mut covariance = Matrix6::zeros();
        for i in 3..6 {
            covariance[(i, i)] = self.bias_sigma * self.bias_sigma;
        }
        Known {
            at: first.at,
            orientation: UnitQuaternion::identity(),
            bias: self.bias,
            covariance,
            gyro: Vector3::zeros(),
            spin: Vector3::zeros(),
            window: Window::new(first),
        }
    }

    /// Finds up from a single reading. `yaw` is the variance to assume for the yaw, in rad².
    ///
    /// `None` if gravity cannot be felt.
    fn level(&self, new: Sample<Imu<T>>, last: &Known<T>, yaw: T) -> Option<Known<T>> {
        let reading = new.value;
        let felt = last.orientation.transform_vector(&reading.accel);
        if felt.norm() < real(GRAVITY / 10.0) || !FloatCore::is_finite(felt.norm()) {
            return None;
        }
        // The shortest way. If it is upside down, all ways are equally short.
        let correction = UnitQuaternion::rotation_between(&felt, &Vector3::z())
            .unwrap_or_else(|| UnitQuaternion::from_axis_angle(&Vector3::x_axis(), T::pi()));
        let orientation = correction * last.orientation;

        let up = orientation.inverse_transform_vector(&Vector3::z());
        let vertical = up * up.transpose();
        // No angle can be more uncertain than one that is anywhere.
        let push = self.noise.accel * self.noise.accel;
        let tilt = FloatCore::min(gravity_variance(&reading.accel, push), anywhere());
        let angles = (Matrix3::identity() - vertical) * tilt + vertical * yaw;
        let mut covariance = Matrix6::zeros();
        covariance.fixed_view_mut::<3, 3>(0, 0).copy_from(&angles);
        let bias = last.covariance.fixed_view::<3, 3>(3, 3);
        covariance.fixed_view_mut::<3, 3>(3, 3).copy_from(&bias);
        Some(Known {
            at: new.at,
            orientation,
            covariance,
            gyro: reading.gyro,
            bias: last.bias,
            spin: Vector3::zeros(),
            window: Window::new(new),
        })
    }

    /// Turns by what the gyroscope measured on average since the last reading.
    fn turn(&self, last: &Known<T>, new: Sample<Imu<T>>, dt: T) -> Known<T> {
        let gyro = new.value.gyro;
        let half = real::<T>(0.5);
        let angle = ((last.gyro + gyro) * half - last.bias) * dt;
        let turn = UnitQuaternion::from_scaled_axis(angle);

        let mut transition = Matrix6::identity();
        transition
            .fixed_view_mut::<3, 3>(0, 0)
            .copy_from(turn.inverse().to_rotation_matrix().matrix());
        transition
            .fixed_view_mut::<3, 3>(0, 3)
            .copy_from(&((Matrix3::identity() - angle.cross_matrix() * half) * -dt));

        // The exact noise of an angle that is the sum of a noisy rate with a wandering offset.
        let (gyro_density, drift_density) = (
            self.noise.gyro * self.noise.gyro,
            self.noise.drift * self.noise.drift,
        );
        let angles = gyro_density * dt + drift_density * dt * dt * dt * real::<T>(1.0 / 3.0);
        let both = -drift_density * dt * dt * half;
        let mut covariance = transition * last.covariance * transition.transpose();
        for i in 0..3 {
            covariance[(i, i)] += angles;
            covariance[(i, i + 3)] += both;
            covariance[(i + 3, i)] += both;
            covariance[(i + 3, i + 3)] += drift_density * dt;
        }
        let orientation = UnitQuaternion::new_normalize((last.orientation * turn).into_inner());
        let covariance = limit_yaw(&symmetric(covariance), &orientation);
        // Two readings at the same time say nothing about a change.
        let spin = if dt > T::zero() {
            let part = FloatCore::min(dt / real(SMOOTH), T::one());
            last.spin + ((gyro - last.gyro) / dt - last.spin) * part
        } else {
            last.spin
        };
        let mut window = last.window;
        window.add(new);
        Known {
            at: new.at,
            orientation,
            bias: last.bias,
            covariance,
            gyro,
            spin,
            window,
        }
    }

    /// Whether the device lies still, so that the accelerometer feels gravity and nothing else.
    ///
    /// Three things can look like that and are not. If it turns steadily, the gyroscope says more
    /// than its offset can explain. If it is pushed steadily, up seems to jump, although nothing
    /// turned. `off` is that angle in rad. Only a push that was there from the start goes unnoticed.
    fn is_still(known: &Known<T>, off: T) -> bool {
        let turning = known.window.mean.gyro - known.bias;
        let turns = (0..3).any(|i| {
            let sigma = root(known.covariance[(i + 3, i + 3)]);
            FloatCore::abs(turning[i]) > real::<T>(0.05) + sigma * real(3.0)
        });
        let up = known.orientation.inverse_transform_vector(&Vector3::z());
        let angles = known.covariance.fixed_view::<3, 3>(0, 0);
        let tilt = (angles.trace() - up.dot(&(angles * up))) * real(0.5);
        let noise = real::<T>(STILL / GRAVITY);
        // 4 sigma.
        let jumps = off * off > (tilt + noise * noise) * real(16.0);
        known.window.lasts() >= CALM && !turns && !jumps
    }

    /// Remembers what is known now, and puts it into words.
    fn finish(
        &mut self,
        input: Sample<Imu<T>>,
        known: Known<T>,
        verdict: Option<Verdict<T>>,
    ) -> Sample<Attitude<T>> {
        self.known = Some(known);
        // There was nothing to compare the first reading with, so it is as expected.
        let verdict = verdict.unwrap_or_else(|| Verdict {
            sensor: 0,
            accepted: true,
            surprise: T::zero(),
            lean: T::zero(),
            values: 0,
        });
        input.map(|_| Attitude {
            orientation: known.orientation,
            rate: known.gyro - known.bias,
            bias: known.bias,
            covariance: known.covariance,
            verdict,
        })
    }

    /// Corrects the tilt with the direction in which gravity is felt, `dt` seconds after the last
    /// time.
    ///
    /// The gyroscope's offset is only learned while the device is still. When it swings around a
    /// joint, the push belongs to the turn, and a wrong offset would explain it well. That error
    /// feeds itself: without this rule, the offset runs away to hundreds of degrees per second.
    fn correct(&self, known: &mut Known<T>, accel: &Vector3<T>, dt: T) -> Verdict<T> {
        let up = known.orientation.inverse_transform_vector(&Vector3::z());
        // Two directions that are level. Only errors along them can be seen.
        let mut other = Vector3::zeros();
        other[up.iamin()] = T::one();
        let first = up.cross(&other).normalize();
        let level = [first, up.cross(&first)];

        let felt = accel / accel.norm();
        let aside = Vector2::new(level[0].dot(&felt), level[1].dot(&felt));
        // The angle, and not its sine, so that being upside down is noticed.
        let (sine, cosine) = (aside.norm(), up.dot(&felt));
        let residual = if sine > real(1e-6) {
            aside * (sine.atan2(cosine) / sine)
        } else if cosine < T::zero() {
            Vector2::new(T::pi(), T::zero())
        } else {
            aside
        };
        let mut jacobian = Matrix2x6::zeros();
        for (i, direction) in level.iter().enumerate() {
            let row = direction.cross(&up).transpose();
            jacobian.fixed_view_mut::<1, 3>(i, 0).copy_from(&row);
        }
        let still = Self::is_still(known, residual.norm());
        let push = if still {
            real(STILL * STILL)
        } else {
            let turning = (known.gyro - known.bias).norm_squared();
            let lever = self.noise.arm * (known.spin.norm() + turning);
            self.noise.accel * self.noise.accel + lever * lever
        };
        let shared = FloatCore::max(real::<T>(PUSH) / dt, T::one());
        // Without this, two readings at the same time would divide by 0.
        let shared = FloatCore::min(shared, real(1e6));
        let noise = Matrix2::identity() * (gravity_variance(accel, push) * shared);

        // The state is the error, which is 0 as far as anyone knows. Both sensors share their
        // timestamp, so if that is off, they still fit together.
        let error = Estimate::new(Vector6::zeros(), known.covariance);
        let correction = Prediction::on_time(&error)
            .only(if still { 6 } else { 3 })
            .correct(residual, jacobian, noise, &mut Offset::default());
        let fused = correction.fused();
        if fused.verdict.accepted {
            let error = fused.estimate.mean;
            let angle: Vector3<T> = error.fixed_rows::<3>(0).into_owned();
            let turn = UnitQuaternion::from_scaled_axis(angle);
            known.orientation =
                UnitQuaternion::new_normalize((known.orientation * turn).into_inner());
            known.bias += error.fixed_rows::<3>(3);
            // The errors are now seen from the corrected orientation. Turning them all the way keeps
            // the yaw's error around the new vertical. With half of the turn, as some textbooks have
            // it, part of that error would look like tilt. The next reading would correct it, and the
            // filter would slowly believe to know the yaw, and the offset around the vertical axis.
            let mut change = Matrix6::identity();
            change
                .fixed_view_mut::<3, 3>(0, 0)
                .copy_from(turn.inverse().to_rotation_matrix().matrix());
            known.covariance = symmetric(change * fused.estimate.covariance * change.transpose());
        }
        fused.verdict
    }
}

/// Keeps the yaw from becoming more uncertain than any direction.
///
/// Nothing ever corrects it, so its variance grows for as long as the filter runs. In single
/// precision, it would then drown the small numbers next to it. This shrinks the yaw's error without
/// changing how it is related to the others.
fn limit_yaw<T: Real>(covariance: &Matrix6<T>, orientation: &UnitQuaternion<T>) -> Matrix6<T> {
    let up = orientation.inverse_transform_vector(&Vector3::z());
    let angles = covariance.fixed_view::<3, 3>(0, 0);
    let yaw = up.dot(&(angles * up));
    if yaw <= anywhere() {
        return *covariance;
    }
    let less = T::one() - root(anywhere::<T>() / yaw);
    let mut change = Matrix6::identity();
    let shrink = Matrix3::identity() - up * up.transpose() * less;
    change.fixed_view_mut::<3, 3>(0, 0).copy_from(&shrink);
    symmetric(change * covariance * change.transpose())
}

/// How uncertain the direction of a reading is, in rad². `push` is the variance of what pushes besides
/// gravity, in m²/s⁴.
///
/// If the strength is not that of gravity, something else pushes. How much of that points sideways
/// is unknown, so take it to be as much again, unless it is expected anyway.
fn gravity_variance<T: Real>(accel: &Vector3<T>, push: T) -> T {
    let strength = accel.norm();
    let excess = strength - real(GRAVITY);
    FloatCore::max(push, excess * excess) / (strength * strength)
}

impl<T: Real> Ride<Sample<Imu<T>>> for AttitudeFilter<T> {
    type Out = Sample<Attitude<T>>;

    fn ride(&mut self, input: Sample<Imu<T>>) -> Option<Self::Out> {
        let output = self.update(input);
        self.dropped.unless(output)
    }
}

/// For an input that is merged with the calibrations that [`Compensate`](crate::imu::Compensate)
/// gets. A new one changes what the gyroscope reads when it is still, so what the filter has learned
/// about that is wrong from then on. It starts over with the next reading, and the yaw with 0.
impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Calibration<T>>>> for AttitudeFilter<T> {
    type Out = Sample<Attitude<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Calibration<T>>>) -> Option<Self::Out> {
        match input {
            Either::First(reading) => self.ride(reading),
            Either::Second(_) => {
                self.known = None;
                self.late = Late::default();
                None
            }
        }
    }
}

/// What [`AttitudeFilter`] remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(bound(
    serialize = "T: nalgebra::Scalar + serde::Serialize",
    deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
))]
pub struct AttitudeState<T>(Option<Known<T>>, Late);

#[cfg(feature = "black-box")]
impl<T> crate::black_box::Memory for AttitudeFilter<T>
where
    T: Real + serde::Serialize + serde::de::DeserializeOwned,
{
    type State = AttitudeState<T>;

    fn state(&self) -> Self::State {
        AttitudeState(self.known, self.late)
    }

    fn restore(&mut self, state: Self::State) {
        self.known = state.0;
        self.late = state.1;
    }
}

#[cfg(feature = "stream")]
impl<T: postcard_schema::Schema> postcard_schema::Schema for Attitude<T> {
    const SCHEMA: &'static postcard_schema::schema::NamedType = {
        use postcard_schema::schema::{DataModelType, NamedType, NamedValue};

        use crate::kalman::Numbers;

        &NamedType {
            name: "Attitude",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "orientation",
                    // In the order x, y, z, w.
                    ty: Numbers::<T, 4>::SCHEMA,
                },
                &NamedValue {
                    name: "rate",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "bias",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "covariance",
                    ty: &NamedType {
                        name: "Matrix",
                        ty: &DataModelType::Tuple(&[Numbers::<T, 6>::SCHEMA; 6]),
                    },
                },
                &NamedValue {
                    name: "verdict",
                    ty: Verdict::<T>::SCHEMA,
                },
            ]),
        }
    };
}

#[cfg(feature = "stream")]
impl<T: postcard_schema::Schema> postcard_schema::Schema for Brief<T> {
    const SCHEMA: &'static postcard_schema::schema::NamedType = {
        use postcard_schema::schema::{DataModelType, NamedType, NamedValue};

        use crate::kalman::Numbers;

        &NamedType {
            name: "Brief",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "orientation",
                    // In the order x, y, z, w.
                    ty: Numbers::<T, 4>::SCHEMA,
                },
                &NamedValue {
                    name: "rate",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "tilt_sigma",
                    ty: T::SCHEMA,
                },
                &NamedValue {
                    name: "yaw_sigma",
                    ty: T::SCHEMA,
                },
                &NamedValue {
                    name: "accepted",
                    ty: bool::SCHEMA,
                },
            ]),
        }
    };
}
