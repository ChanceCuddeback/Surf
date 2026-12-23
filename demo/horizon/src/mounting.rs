use surf::{
    imu::{Imu, Poses, Side},
    nalgebra::Matrix3,
};

/// How a motion sensor sits in a device: which way its axes x, y and z point.
///
/// The rows are the device's directions: right, far edge, and out of the screen. Put 1 or -1 where
/// the sensor's axis points in the direction of the row, and 0 everywhere else.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mounting([[i8; 3]; 3]);

impl Mounting {
    /// Checks the table, and does it while compiling if this is a constant.
    ///
    /// # Panics
    ///
    /// If no real sensor can be mounted like this, for instance because one sign is wrong.
    #[must_use]
    pub const fn new(rows: [[i8; 3]; 3]) -> Self {
        let mut row = 0;
        while row < 3 {
            let [a, b, c] = rows[row];
            assert!(
                a.abs() <= 1 && b.abs() <= 1 && c.abs() <= 1 && a.abs() + b.abs() + c.abs() == 1,
                "each row needs one 1 or -1, and two 0"
            );
            row += 1;
        }
        let [[a, b, c], [d, e, f], [g, h, i]] = rows;
        let determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        assert!(
            determinant == 1,
            "no real sensor is mounted like this: a sign is wrong, or two rows are swapped"
        );
        Self(rows)
    }

    /// Turns a reading from the sensor's axes to those of the device.
    #[must_use]
    pub fn turn(&self, reading: Imu<f32>) -> Imu<f32> {
        let turn = Matrix3::from_fn(|row, column| f32::from(self.0[row][column]));
        Imu {
            gyro: turn * reading.gyro,
            accel: turn * reading.accel,
        }
    }

    /// Which of the device's sides were up already. The order is right, left, far edge, near edge,
    /// screen up and screen down, the same as [`Side::ALL`] with the device's axes.
    #[must_use]
    pub fn sides(&self, poses: &Poses) -> [bool; 6] {
        let turn = Matrix3::from_fn(|row, column| f32::from(self.0[row][column]));
        Side::ALL.map(|wanted| {
            let seen = |side: &Side| turn * side.up::<f32>() == wanted.up() && poses.has(*side);
            Side::ALL.iter().any(seen)
        })
    }
}
