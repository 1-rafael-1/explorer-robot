//! The sensor's lifecycle state, as the UI names it.
//!
//! A neutral type the firmware maps its own `LiDAR` lifecycle onto, so the touch
//! UI never depends on firmware state. The four states are distinguishable by
//! their [`SensorState::label`] and are the caption the Room Scan screen draws.

/// A sensor's lifecycle state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorState {
    /// Powered down; no mode needs the sensor.
    Off,
    /// Powered on and waiting for the rotor to settle.
    Warming,
    /// Warmed up and producing scans.
    Streaming,
    /// A lifecycle attempt failed; the sensor stays powered down.
    Failed,
}

impl SensorState {
    /// The short caption that names this state on screen.
    ///
    /// The `LiDAR` noun is part of the caption for the Room Scan screen. Use
    /// [`Self::state_label`] when the row already names the sensor.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "LiDAR off",
            Self::Warming => "LiDAR warming",
            Self::Streaming => "LiDAR streaming",
            Self::Failed => "LiDAR failed",
        }
    }

    /// The lifecycle name alone, without the sensor noun.
    #[must_use]
    pub const fn state_label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Warming => "Warming",
            Self::Streaming => "Streaming",
            Self::Failed => "Failed",
        }
    }
}
