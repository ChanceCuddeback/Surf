//! How the motion sensor sits on the board.

use surf::{imu::Imu, nalgebra::Matrix3};

/// Which way the sensor's axes x, y and z point, seen from the screen. The rows are the board's
/// directions: right, far edge, and out of the screen.
///
/// Nothing that Waveshare publishes says how the sensor is turned, so this is a guess. The README
/// tells how to find out with the log. Then put 1 or -1 where the sensor's axis points in the
/// direction of the row.
const MOUNTING: [[i8; 3]; 3] = [
    [1, 0, 0], // right
    [0, 1, 0], // far edge
    [0, 0, 1], // out of the screen
];

const _: () = {
    let [[a, b, c], [d, e, f], [g, h, i]] = MOUNTING;
    let determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    assert!(
        determinant == 1,
        "no real sensor is mounted like this: one sign is wrong, or two rows are swapped"
    );
};

/// Turns a reading from the sensor's axes to those of the board.
pub fn from_sensor(reading: Imu<f32>) -> Imu<f32> {
    let turn = Matrix3::from_fn(|row, column| f32::from(MOUNTING[row][column]));
    Imu {
        gyro: turn * reading.gyro,
        accel: turn * reading.accel,
    }
}
