use std::fmt;

/// Operational modes of the spacecraft.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SpacecraftState {
    SafeMode,
    Detumbling,
    NominalOperation,
    ManeuverPrep,
    Maneuvering,
    Emergency,
}

impl SpacecraftState {
    /// Human-readable name (also the value written to telemetry).
    pub const fn name(self) -> &'static str {
        match self {
            Self::SafeMode => "Safe Mode",
            Self::Detumbling => "Detumbling",
            Self::NominalOperation => "Nominal Operation",
            Self::ManeuverPrep => "Maneuver Preparation",
            Self::Maneuvering => "Maneuvering",
            Self::Emergency => "Emergency",
        }
    }

    /// Whether the attitude controller is active in this mode.
    pub const fn attitude_control_enabled(self) -> bool {
        !matches!(self, Self::SafeMode | Self::Emergency)
    }

    /// Whether orbit-guidance thrust may be applied in this mode.
    pub const fn thrust_enabled(self) -> bool {
        matches!(self, Self::Maneuvering)
    }
}

impl fmt::Display for SpacecraftState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}
