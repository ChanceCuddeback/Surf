//! What the fan controller says and hears.
//!
//! The firmware and the programs on the computer use this crate, so the compiler checks both
//! against the same definitions. To change a message, change it here.

#![no_std]

use postcard_schema::Schema;
use serde::{Deserialize, Serialize};
use surf::{Uncertain, watch::Warning};

/// Why the controller has stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub enum Fault {
    /// Someone has asked for it.
    Requested,
    /// The thermometer is silent.
    NoTemperature,
    /// The thermometer says something that cannot be.
    Nonsense,
    /// A part of the firmware hangs.
    RiderStuck,
}

surf::messages! {
    /// Every message of the fan controller. Temperatures are in degrees Celsius.
    pub FAN: Fan {
        /// Every reading of the thermometer.
        temperature: Stream<f32>,
        /// The average of the last readings, with their scatter.
        smooth: Stream<Uncertain<f32>>,
        /// Whether the fan runs.
        on: State<bool> = "fan",
        /// Something is wrong with the readings, or no longer.
        warnings: Stream<Warning>,
        /// Why the controller has stopped, if it has.
        fault: State<Option<Fault>>,

        /// The temperature at which the fan starts. From 15 to 40.
        limit: Setting<f32>,
        /// The highest temperature since the last time someone asked.
        peak: Command<(), Option<f32>>,
        /// Puts everything into its safe state. Only a restart ends that.
        stop: Command<()>,
    }
}
