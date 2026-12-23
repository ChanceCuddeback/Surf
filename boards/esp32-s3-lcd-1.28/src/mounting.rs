//! How the motion sensor sits on the board.

use horizon::Mounting;

/// Which way the sensor's axes x, y and z point, seen from the screen. The rows are the board's
/// directions: right, far edge, and out of the screen.
///
/// Nothing that Waveshare publishes says how the sensor is turned, so this is a guess. The README
/// tells how to find out with the log. Then put 1 or -1 where the sensor's axis points in the
/// direction of the row. A table that no real sensor can have does not compile.
pub const MOUNTING: Mounting = Mounting::new([
    [1, 0, 0], // right
    [0, 1, 0], // far edge
    [0, 0, 1], // out of the screen
]);
