use embassy_time::{Duration, Instant};
use nalgebra::{ComplexField, Matrix3, SMatrix, SVector, Vector3};
use num_traits::float::FloatCore;

use super::{GRAVITY, Imu};
use crate::{
    Either, Ride, Sample,
    kalman::{Real, limit, real},
};

/// What to correct in the readings of one particular sensor.
///
/// From a [`Calibrator`], or made by hand. It can be kept with [`to_bytes`](Self::to_bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Calibration<T> {
    /// What the gyroscope reads when it does not turn, in rad/s.
    pub gyro_offset: Vector3<T>,
    /// What the accelerometer would read in free fall, in m/s².
    pub accel_offset: Vector3<T>,
    /// Corrects the scale of the accelerometer's axes, and the angles between them. Applied after
    /// the offset is gone. Without errors it is the identity.
    pub accel_matrix: Matrix3<T>,
}

impl<T: Real> Default for Calibration<T> {
    fn default() -> Self {
        Self::none()
    }
}

impl<T: Real> Calibration<T> {
    /// Changes nothing.
    #[must_use]
    pub fn none() -> Self {
        Self {
            gyro_offset: Vector3::zeros(),
            accel_offset: Vector3::zeros(),
            accel_matrix: Matrix3::identity(),
        }
    }

    /// Corrects a reading.
    pub fn apply(&self, raw: &Imu<T>) -> Imu<T> {
        Imu {
            gyro: raw.gyro - self.gyro_offset,
            accel: self.accel_matrix * (raw.accel - self.accel_offset),
        }
    }

    /// Whether a working sensor could need this: up to 0.35 rad/s (20 °/s), 3 m/s², and 20 %.
    ///
    /// Check it before you use one that came from somewhere else, for instance with
    /// `Setting::new(Calibration::none()).checked(Calibration::is_plausible)`.
    pub fn is_plausible(&self) -> bool {
        let within = |numbers: &[T], most: f64| {
            // NaN is not within anything.
            numbers.iter().all(|n| FloatCore::abs(*n) <= real(most))
        };
        let change = self.accel_matrix - Matrix3::identity();
        within(self.gyro_offset.as_slice(), WORST_GYRO)
            && within(self.accel_offset.as_slice(), 3.0)
            && within(change.as_slice(), 0.2)
    }
}

/// The largest gyroscope offset that a working sensor has, in rad/s.
const WORST_GYRO: f64 = 0.35;

#[cfg(feature = "black-box")]
impl Calibration<f32> {
    /// How many bytes [`to_bytes`](Self::to_bytes) gives. It is a multiple of 4, as flash needs it.
    pub const BYTES: usize = 68;

    /// The last one is the version. Change it if the format changes.
    const HEADER: [u8; 4] = *b"IMU\x01";

    /// For flash or a file: a header with a version, the 15 numbers and a checksum.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::BYTES] {
        let mut bytes = [0; Self::BYTES];
        let (content, checksum) = bytes.split_at_mut(Self::BYTES - 4);
        let numbers = self.gyro_offset.iter().chain(&self.accel_offset);
        // Row by row.
        let matrix = self.accel_matrix.transpose();
        let numbers = numbers.chain(&matrix).map(|n| n.to_le_bytes());
        let words = core::iter::once(Self::HEADER).chain(numbers);
        for (place, word) in content.chunks_exact_mut(4).zip(words) {
            place.copy_from_slice(&word);
        }
        checksum.copy_from_slice(&crate::black_box::CHECKSUM.checksum(content).to_le_bytes());
        bytes
    }

    /// Reads what [`to_bytes`](Self::to_bytes) wrote. Ignores anything after it.
    ///
    /// `None` if it is something else, such as empty flash, or if it is damaged, from another
    /// version or not [plausible](Self::is_plausible).
    #[must_use]
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        let (content, checksum) = bytes.get(..Self::BYTES)?.split_at(Self::BYTES - 4);
        let expected = crate::black_box::CHECKSUM.checksum(content).to_le_bytes();
        let numbers = content.strip_prefix(&Self::HEADER)?;
        if checksum != expected {
            return None;
        }
        let mut words = numbers
            .chunks_exact(4)
            .map(|word| f32::from_le_bytes([word[0], word[1], word[2], word[3]]));
        let mut three = || Some(Vector3::new(words.next()?, words.next()?, words.next()?));
        let found = Self {
            gyro_offset: three()?,
            accel_offset: three()?,
            accel_matrix: Matrix3::from_columns(&[three()?, three()?, three()?]).transpose(),
        };
        found.is_plausible().then_some(found)
    }
}

/// Applies a [`Calibration`] to every reading, as logic for a rider.
///
/// The input is a [`Merge`](crate::Merge) of the readings and of new calibrations. For one that
/// never changes, `map(|raw| calibration.apply(&raw))` is enough.
///
/// ```
/// use embassy_time::Instant;
/// use surf::{Either, Ride, Sample, imu::{Calibration, Compensate, Imu}, nalgebra::Vector3};
///
/// let at = Instant::from_millis(0);
/// let raw = Imu { gyro: Vector3::new(0.1_f32, 0.0, 0.0), accel: Vector3::new(0.0, 0.0, 9.8) };
/// let mut logic = Compensate::new(Calibration::none());
/// assert_eq!(logic.ride(Either::First(Sample::new(at, raw))).unwrap().value, raw);
///
/// let new = Calibration { gyro_offset: raw.gyro, ..Calibration::none() };
/// logic.ride(Either::Second(Sample::new(at, new)));
/// let better = logic.ride(Either::First(Sample::new(at, raw))).unwrap().value;
/// assert_eq!(better.gyro, Vector3::zeros());
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Compensate<T> {
    calibration: Calibration<T>,
}

impl<T: Real> Compensate<T> {
    /// Uses `calibration` until another one arrives.
    pub const fn new(calibration: Calibration<T>) -> Self {
        Self { calibration }
    }
}

impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Calibration<T>>>> for Compensate<T> {
    type Out = Sample<Imu<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Calibration<T>>>) -> Option<Self::Out> {
        match input {
            Either::First(raw) => Some(raw.map(|raw| self.calibration.apply(&raw))),
            Either::Second(new) => {
                self.calibration = new.value;
                None
            }
        }
    }
}

/// Tells a [`Calibrator`] to begin, or to begin again.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct Start;

/// A side of the sensor, by the axis that points up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub enum Side {
    /// The x axis points up.
    XUp,
    /// The x axis points down.
    XDown,
    /// The y axis points up.
    YUp,
    /// The y axis points down.
    YDown,
    /// The z axis points up.
    ZUp,
    /// The z axis points down.
    ZDown,
}

impl Side {
    /// All of them, in the order of [`Poses::sides`].
    pub const ALL: [Self; 6] = [
        Self::XUp,
        Self::XDown,
        Self::YUp,
        Self::YDown,
        Self::ZUp,
        Self::ZDown,
    ];

    /// The direction of up that belongs to this side.
    #[must_use]
    pub fn up<T: Real>(self) -> Vector3<T> {
        match self {
            Self::XUp => Vector3::x(),
            Self::XDown => -Vector3::x(),
            Self::YUp => Vector3::y(),
            Self::YDown => -Vector3::y(),
            Self::ZUp => Vector3::z(),
            Self::ZDown => -Vector3::z(),
        }
    }

    /// The side that is up, give or take 40 degrees. That is 30 as documented, and the rest is for
    /// the offset of a bad sensor.
    fn of<T: Real>(up: &Vector3<T>) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|side| side.up::<T>().dot(up) > real(0.766))
    }
}

/// The positions that a [`Calibrator`] has seen so far.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
pub struct Poses {
    /// Which sides were up already, in the order of [`Side::ALL`]. All of them are needed.
    pub sides: [bool; 6],
    /// How many positions there are, with those in between.
    pub taken: u8,
    /// How many are needed at least.
    pub wanted: u8,
}

impl Poses {
    /// Whether this side was up already.
    #[must_use]
    pub const fn has(&self, side: Side) -> bool {
        self.sides[side as usize]
    }
}

/// A calibration, and how sure it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub struct Calibrated<T> {
    /// What to correct.
    pub calibration: Calibration<T>,
    /// The standard deviation of each of its numbers.
    pub sigma: Calibration<T>,
}

/// Why there is no calibration. The one before stays in use.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "stream", derive(postcard_schema::Schema))]
#[non_exhaustive]
pub enum Failure {
    /// No new position for too long.
    TooSlow,
    /// The gyroscope read something else in each position, so the device was turning.
    Turning,
    /// Gravity was not equally strong in all positions, however the sensor is corrected. Something
    /// pushed, or the sensor is broken.
    NotGravity,
}

/// How a calibration is going. The output of a [`Calibrator`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
pub enum Progress<T> {
    /// It waits for the next position. Comes once at the start, and then after each position.
    Waiting(Poses),
    /// The last position is taken, and this is the result.
    Done(Calibrated<T>),
    /// It gave up.
    Failed(Failure),
}

/// Room for positions.
const MOST_POSES: usize = 24;

/// How long readings may be missing while the device is held still.
const LONGEST_GAP: Duration = Duration::from_millis(200);

/// Readings since the device last moved.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
struct Window<T> {
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    since: Instant,
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    until: Instant,
    readings: u32,
    mean: Imu<T>,
}

impl<T: Real> Window<T> {
    const fn new(first: Sample<Imu<T>>) -> Self {
        Self {
            since: first.at,
            until: first.at,
            readings: 1,
            mean: first.value,
        }
    }

    /// Adds a reading, or starts over if the device moved.
    fn add(&mut self, new: Sample<Imu<T>>) {
        let gyro = new.value.gyro - self.mean.gyro;
        let accel = new.value.accel - self.mean.accel;
        // 3 °/s, and a tilt by 2 degrees. Noise stays far below that.
        let moved = gyro.amax() > real(0.05) || accel.amax() > real(0.35);
        if moved || new.at.saturating_duration_since(self.until) > LONGEST_GAP {
            *self = Self::new(new);
            return;
        }
        self.readings += 1;
        self.until = new.at;
        let part = T::one() / real::<T>(f64::from(self.readings));
        self.mean.gyro += gyro * part;
        self.mean.accel += accel * part;
    }
}

/// A calibration that is going on.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "black-box", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "black-box",
    serde(bound(
        serialize = "T: nalgebra::Scalar + serde::Serialize",
        deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
    ))
)]
struct Run<T> {
    /// When it started, or got its last position.
    #[cfg_attr(feature = "black-box", serde(with = "crate::black_box::instant"))]
    since: Instant,
    window: Option<Window<T>>,
    /// What was measured in each position on average.
    poses: heapless::Vec<Imu<T>, MOST_POSES>,
    sides: [bool; 6],
}

/// Finds a [`Calibration`] while you hold the device in different positions, as logic for a rider.
///
/// Its input is a [`Merge`](crate::Merge) of the **raw** readings and of something that sends
/// [`Start`], such as a button. Then it guides you with [`Progress`]:
///
/// 1. Put the device down, or hold it against something that does not move. After a second, the
///    position is taken.
/// 2. Go on with another side up, until each of the six was up once. The order does not matter, and
///    neither does the exact angle, as long as it is within 30 degrees.
///
/// Positions in between are used as well if they differ from all others by 25 degrees or more. The
/// six sides give the offsets and scales. The angles between the axes only show in positions in
/// between, so ask for 12 or more [`with_poses`](Self::with_poses) if these matter to you.
///
/// What to expect from a cheap sensor that tilts by up to 9 degrees without a calibration, in
/// simulations with a hand that is not perfectly calm:
///
/// | Positions | Tilt that is left, in 95 % of all cases |
/// |---|---|
/// | 6 | below 1.4 degrees |
/// | 12 | below 0.8 degrees |
/// | 18 | below 0.5 degrees |
///
/// It refuses to give a result that does not fit what it measured, see [`Failure`]. With only six
/// positions it cannot notice everything: a push in one of them looks like a sensor that is off in
/// another way. While no calibration is going on, it ignores all readings.
#[derive(Clone, Debug)]
pub struct Calibrator<T> {
    hold: Duration,
    patience: Duration,
    wanted: usize,
    noise: T,
    run: Option<Run<T>>,
}

impl<T: Real> Default for Calibrator<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Real> Calibrator<T> {
    /// Takes the six sides, each held for one second, and gives up after a minute without a new
    /// one.
    #[must_use]
    pub fn new() -> Self {
        Self {
            hold: Duration::from_secs(1),
            patience: Duration::from_secs(60),
            wanted: 6,
            noise: real(0.03),
            run: None,
        }
    }

    /// How long the device must be still. A longer time averages more noise away.
    #[must_use]
    pub const fn with_hold(mut self, hold: Duration) -> Self {
        self.hold = hold;
        self
    }

    /// How long to wait for the next position before it gives up.
    #[must_use]
    pub const fn with_patience(mut self, patience: Duration) -> Self {
        self.patience = patience;
        self
    }

    /// Takes at least this many positions, instead of just the six sides.
    ///
    /// # Panics
    ///
    /// If it is not from 6 to 24.
    #[must_use]
    pub const fn with_poses(mut self, poses: usize) -> Self {
        assert!(
            poses >= 6 && poses <= MOST_POSES,
            "a calibration takes 6 to 24 positions"
        );
        self.wanted = poses;
        self
    }

    /// How far the accelerometer's average in one position may be off, in m/s². It is 0.03 unless
    /// you change it, which allows for a hand that is not perfectly calm.
    #[must_use]
    pub const fn with_noise(mut self, sigma: T) -> Self {
        self.noise = sigma;
        self
    }

    fn poses(&self, run: &Run<T>) -> Poses {
        let small = |n: usize| u8::try_from(n).unwrap_or(u8::MAX);
        Poses {
            sides: run.sides,
            taken: small(run.poses.len()),
            wanted: small(self.wanted),
        }
    }

    fn reading(&mut self, new: Sample<Imu<T>>) -> Option<Progress<T>> {
        let mut run = self.run.take()?;
        if new.at.saturating_duration_since(run.since) > self.patience {
            return Some(Progress::Failed(Failure::TooSlow));
        }
        let all = new.value.gyro.iter().chain(&new.value.accel);
        if all.copied().all(FloatCore::is_finite) {
            match &mut run.window {
                Some(window) => window.add(new),
                none => *none = Some(Window::new(new)),
            }
        } else {
            run.window = None;
        }
        let done = run.window.filter(|window| {
            window.until.saturating_duration_since(window.since) >= self.hold
                && window.readings >= 20
        });
        let progress = done.and_then(|window| {
            run.window = None;
            run.take(window.mean).then(|| {
                run.since = new.at;
                if run.sides == [true; 6] && run.poses.len() >= self.wanted {
                    match solve(&run.poses, self.noise) {
                        Ok(calibrated) => Progress::Done(calibrated),
                        Err(failure) => Progress::Failed(failure),
                    }
                } else {
                    Progress::Waiting(self.poses(&run))
                }
            })
        });
        if !matches!(progress, Some(Progress::Done(_) | Progress::Failed(_))) {
            self.run = Some(run);
        }
        progress
    }
}

impl<T: Real> Run<T> {
    /// Uses a position if it is new. Returns whether it was.
    fn take(&mut self, pose: Imu<T>) -> bool {
        let Some(up) = pose.accel.try_normalize(real(GRAVITY / 2.0)) else {
            return false;
        };
        let known = self.poses.iter().any(|other| {
            // The cosine of 25 degrees.
            other.accel.normalize().dot(&up) > real(0.906)
        });
        if known || pose.gyro.amax() > real(WORST_GYRO) {
            return false;
        }
        let side = Side::of(&up).filter(|side| !self.sides[*side as usize]);
        let missing = self.sides.iter().filter(|seen| !**seen).count();
        // Keep room for the sides that are still missing.
        if side.is_none() && self.poses.len() + missing >= MOST_POSES {
            return false;
        }
        if let Some(side) = side {
            self.sides[side as usize] = true;
        }
        self.poses.push(pose).is_ok()
    }
}

impl<T: Real> Ride<Either<Sample<Imu<T>>, Sample<Start>>> for Calibrator<T> {
    type Out = Sample<Progress<T>>;

    fn ride(&mut self, input: Either<Sample<Imu<T>>, Sample<Start>>) -> Option<Self::Out> {
        match input {
            Either::First(new) => {
                let progress = self.reading(new)?;
                Some(new.map(|_| progress))
            }
            Either::Second(start) => {
                let run = Run {
                    since: start.at,
                    window: None,
                    poses: heapless::Vec::new(),
                    sides: [false; 6],
                };
                let progress = Progress::Waiting(self.poses(&run));
                self.run = Some(run);
                Some(start.map(|_| progress))
            }
        }
    }
}

#[cfg(feature = "black-box")]
impl<T> crate::black_box::Memory for Compensate<T>
where
    T: Real + serde::Serialize + serde::de::DeserializeOwned,
{
    type State = Calibration<T>;

    fn state(&self) -> Self::State {
        self.calibration
    }

    fn restore(&mut self, state: Self::State) {
        self.calibration = state;
    }
}

/// What a [`Calibrator`] remembers, for a recording.
#[cfg(feature = "black-box")]
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(bound(
    serialize = "T: nalgebra::Scalar + serde::Serialize",
    deserialize = "T: nalgebra::Scalar + serde::Deserialize<'de>"
))]
pub struct CalibratorState<T>(Option<Run<T>>);

#[cfg(feature = "black-box")]
impl<T> crate::black_box::Memory for Calibrator<T>
where
    T: Real + serde::Serialize + serde::de::DeserializeOwned,
{
    type State = CalibratorState<T>;

    fn state(&self) -> Self::State {
        CalibratorState(self.run.clone())
    }

    fn restore(&mut self, state: Self::State) {
        self.run = state.0;
    }
}

/// How far off a sensor may be before anything is measured: standard deviations of the offset as a
/// share of gravity, of the scale, and of the angle between two axes in rad.
const USUAL: [f64; 3] = [0.1, 0.05, 0.02];

fn solve<T: Real>(poses: &[Imu<T>], noise: T) -> Result<Calibrated<T>, Failure> {
    let (gyro_offset, gyro_sigma) = still_rate(poses).ok_or(Failure::Turning)?;
    let (accel, sigma) = fit(poses, noise).ok_or(Failure::NotGravity)?;
    let calibration = Calibration {
        gyro_offset,
        ..accel
    };
    if !calibration.is_plausible() {
        return Err(Failure::NotGravity);
    }
    Ok(Calibrated {
        calibration,
        sigma: Calibration {
            gyro_offset: gyro_sigma,
            ..sigma
        },
    })
}

/// What the gyroscope reads when it is still, and how sure that is.
///
/// A device that is held by hand turns a little, so the readings of the positions differ. The
/// median ignores a few that are far off. `None` if they do not agree.
fn still_rate<T: Real>(poses: &[Imu<T>]) -> Option<(Vector3<T>, Vector3<T>)> {
    let median = |of: &dyn Fn(&Imu<T>) -> T| {
        let mut values: heapless::Vec<T, MOST_POSES> = poses.iter().map(of).collect();
        values.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
        let middle = values.len() / 2;
        (values[middle] + values[(values.len() - 1) / 2]) * real(0.5)
    };
    let mut offset = Vector3::zeros();
    let mut sigma = Vector3::zeros();
    for axis in 0..3 {
        let center = median(&|pose| pose.gyro[axis]);
        let distance = median(&|pose| FloatCore::abs(pose.gyro[axis] - center));
        offset[axis] = center;
        // The first factor turns a median distance into a standard deviation. The second one is how
        // much more a median scatters than a mean.
        let scatter = distance * real(1.4826 * 1.2533);
        sigma[axis] = scatter / ComplexField::sqrt(real::<T>(poses.len() as f64));
    }
    // 0.6 °/s.
    (sigma.amax() < real(0.01)).then_some((offset, sigma))
}

/// Finds the offset, scale and axes for which gravity is equally strong in all positions.
///
/// The unknowns are measured in units of [`USUAL`], and each is taken to be about 1 at most. That
/// keeps those in check that the positions say little about. The solution is found step by step
/// (Gauss-Newton), because the strength depends on them in a way that is not quite linear.
///
/// The matrix is symmetric. Any rotation of it would explain the measurements equally well, and
/// this one turns the axes the least.
fn fit<T: Real>(poses: &[Imu<T>], noise: T) -> Option<(Calibration<T>, Calibration<T>)> {
    let usual = SVector::<T, 9>::from_fn(|i, _| real(USUAL[i / 3]));
    let gravity = real::<T>(GRAVITY);
    let weight = gravity / noise;
    let mut found = SVector::<T, 9>::zeros();
    for step in 0.. {
        let (offset, matrix) = unpack(&found.component_mul(&usual));
        let mut precision = SMatrix::<T, 9, 9>::identity();
        let mut pull = -found;
        let mut misfit = found.norm_squared();
        for pose in poses {
            let level = pose.accel / gravity - offset;
            let corrected = matrix * level;
            let strength = corrected.norm();
            let up = corrected / strength;
            let by_offset = -(matrix * up);
            let slope = SVector::<T, 9>::from_column_slice(&[
                by_offset.x,
                by_offset.y,
                by_offset.z,
                up.x * level.x,
                up.y * level.y,
                up.z * level.z,
                up.x * level.y + up.y * level.x,
                up.x * level.z + up.z * level.x,
                up.y * level.z + up.z * level.y,
            ])
            .component_mul(&usual)
                * weight;
            let residual = (T::one() - strength) * weight;
            precision += slope * slope.transpose();
            pull += slope * residual;
            misfit += residual * residual;
        }
        let solver = precision.cholesky()?;
        let change = solver.solve(&pull);
        if change.norm() < real(1e-3) {
            // For the right model and noise, this is as large as there are positions, on average.
            if misfit > limit(real(4.0), poses.len()) {
                return None;
            }
            let sigma = solver.inverse().diagonal().map(ComplexField::sqrt);
            let (offset_sigma, matrix_sigma) = unpack(&sigma.component_mul(&usual));
            let whole = |accel_offset: Vector3<T>, accel_matrix| Calibration {
                gyro_offset: Vector3::zeros(),
                accel_offset: accel_offset * gravity,
                accel_matrix,
            };
            return Some((
                whole(offset, matrix),
                whole(offset_sigma, matrix_sigma - Matrix3::identity()),
            ));
        }
        if step == 20 {
            return None;
        }
        found += change;
    }
    None
}

/// The offset and the matrix from a list of all unknowns.
fn unpack<T: Real>(all: &SVector<T, 9>) -> (Vector3<T>, Matrix3<T>) {
    let matrix = Matrix3::new(
        T::one() + all[3],
        all[6],
        all[7],
        all[6],
        T::one() + all[4],
        all[8],
        all[7],
        all[8],
        T::one() + all[5],
    );
    (all.fixed_rows::<3>(0).into_owned(), matrix)
}

/// Describes the types to a viewer. Matrices are written out column by column.
#[cfg(feature = "stream")]
mod schema {
    use postcard_schema::{
        Schema,
        schema::{DataModelType, DataModelVariant, NamedType, NamedValue, NamedVariant},
    };

    use super::{Calibrated, Calibration, Failure, Poses, Progress};
    use crate::kalman::Numbers;

    impl<T: Schema> Schema for Calibration<T> {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Calibration",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "gyro_offset",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "accel_offset",
                    ty: Numbers::<T, 3>::SCHEMA,
                },
                &NamedValue {
                    name: "accel_matrix",
                    ty: &NamedType {
                        name: "Matrix",
                        ty: &DataModelType::Tuple(&[Numbers::<T, 3>::SCHEMA; 3]),
                    },
                },
            ]),
        };
    }

    impl<T: Schema> Schema for Calibrated<T> {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Calibrated",
            ty: &DataModelType::Struct(&[
                &NamedValue {
                    name: "calibration",
                    ty: Calibration::<T>::SCHEMA,
                },
                &NamedValue {
                    name: "sigma",
                    ty: Calibration::<T>::SCHEMA,
                },
            ]),
        };
    }

    impl<T: Schema> Schema for Progress<T> {
        const SCHEMA: &'static NamedType = &NamedType {
            name: "Progress",
            ty: &DataModelType::Enum(&[
                &NamedVariant {
                    name: "Waiting",
                    ty: &DataModelVariant::NewtypeVariant(Poses::SCHEMA),
                },
                &NamedVariant {
                    name: "Done",
                    ty: &DataModelVariant::NewtypeVariant(Calibrated::<T>::SCHEMA),
                },
                &NamedVariant {
                    name: "Failed",
                    ty: &DataModelVariant::NewtypeVariant(Failure::SCHEMA),
                },
            ]),
        };
    }
}
