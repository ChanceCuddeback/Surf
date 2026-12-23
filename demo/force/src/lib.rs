//! What the force sensor says. Both programs use this, so they cannot disagree.

use surf::watch::Warning;

surf::messages! {
    /// All messages of the force sensor.
    pub FORCE: Force {
        /// In newtons, 80 times per second.
        newtons: Stream<f32>,
        /// Something is wrong with the readings, or no longer.
        warnings: Stream<Warning>,
    }
}
