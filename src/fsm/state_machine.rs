use super::spacecraft_states::SpacecraftState;
use std::fmt;

/// Thresholds and dwell times that drive the state machine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FsmConfig {
    /// Body rate below which the vehicle counts as stable \[rad/s\].
    pub stable_rate: f64,
    /// Body rate above which the vehicle enters Emergency \[rad/s\].
    pub emergency_rate: f64,
    /// Minimum time spent in ManeuverPrep before burning \[s\].
    pub maneuver_prep_time: f64,
    /// Minimum time spent in Emergency before returning to Safe Mode \[s\].
    pub emergency_recovery_time: f64,
}

impl Default for FsmConfig {
    fn default() -> Self {
        Self {
            stable_rate: 0.01,
            emergency_rate: 0.5,
            maneuver_prep_time: 5.0,
            emergency_recovery_time: 30.0,
        }
    }
}

/// A change of operational mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transition {
    pub from: SpacecraftState,
    pub to: SpacecraftState,
    /// Mission elapsed time of the transition \[s\].
    pub time: f64,
}

impl fmt::Display for Transition {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "t={:.2}s: {} -> {}", self.time, self.from, self.to)
    }
}

/// A maneuver was commanded while the vehicle was not in Nominal Operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
#[error("cannot start maneuver from state: {0}")]
pub struct ManeuverRejected(pub SpacecraftState);

/// The spacecraft mode manager.
///
/// ```text
/// Safe Mode ──rate high──▶ Detumbling ──rate low──▶ Nominal ──command──▶ Maneuver Prep
///     ▲                                               │                     │ stable + dwell
///     └──recovered── Emergency ◀──────rate critical───┴──── Maneuvering ◀───┘
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct SpacecraftFsm {
    config: FsmConfig,
    state: SpacecraftState,
    last_transition_time: f64,
}

impl Default for SpacecraftFsm {
    fn default() -> Self {
        Self::new(FsmConfig::default())
    }
}

impl SpacecraftFsm {
    /// Starts in Safe Mode.
    pub fn new(config: FsmConfig) -> Self {
        Self {
            config,
            state: SpacecraftState::SafeMode,
            last_transition_time: 0.0,
        }
    }

    pub fn state(&self) -> SpacecraftState {
        self.state
    }

    /// Mission time of the most recent transition \[s\].
    pub fn last_transition_time(&self) -> f64 {
        self.last_transition_time
    }

    /// Updates the mode from the current body rate magnitude \[rad/s\] and mission time \[s\].
    pub fn update(&mut self, angular_rate: f64, time: f64) -> Option<Transition> {
        use SpacecraftState as S;
        let cfg = &self.config;
        let dwell = time - self.last_transition_time;

        let next = match self.state {
            S::SafeMode if angular_rate > cfg.stable_rate => S::Detumbling,
            S::Detumbling if angular_rate < cfg.stable_rate => S::NominalOperation,
            S::NominalOperation | S::Maneuvering if angular_rate > cfg.emergency_rate => {
                S::Emergency
            }
            S::ManeuverPrep if angular_rate < cfg.stable_rate && dwell > cfg.maneuver_prep_time => {
                S::Maneuvering
            }
            S::Emergency
                if angular_rate < cfg.stable_rate && dwell > cfg.emergency_recovery_time =>
            {
                S::SafeMode
            }
            _ => return None,
        };
        Some(self.transition_to(next, time))
    }

    /// Requests an orbital maneuver; only accepted from Nominal Operation.
    pub fn command_maneuver(&mut self, time: f64) -> Result<Transition, ManeuverRejected> {
        if self.state == SpacecraftState::NominalOperation {
            Ok(self.transition_to(SpacecraftState::ManeuverPrep, time))
        } else {
            Err(ManeuverRejected(self.state))
        }
    }

    fn transition_to(&mut self, to: SpacecraftState, time: f64) -> Transition {
        let transition = Transition {
            from: self.state,
            to,
            time,
        };
        self.state = to;
        self.last_transition_time = time;
        transition
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use SpacecraftState as S;

    #[test]
    fn nominal_sequence() {
        let mut fsm = SpacecraftFsm::default();
        assert_eq!(fsm.update(0.1, 0.0).map(|t| t.to), Some(S::Detumbling));
        assert_eq!(fsm.update(0.05, 1.0), None);
        assert_eq!(
            fsm.update(0.001, 2.0).map(|t| t.to),
            Some(S::NominalOperation)
        );
        assert_eq!(fsm.command_maneuver(3.0).map(|t| t.to), Ok(S::ManeuverPrep));
        assert_eq!(fsm.update(0.001, 5.0), None, "prep dwell not yet elapsed");
        assert_eq!(fsm.update(0.001, 9.0).map(|t| t.to), Some(S::Maneuvering));
        assert!(fsm.state().thrust_enabled());
    }

    #[test]
    fn rejects_maneuver_outside_nominal() {
        let mut fsm = SpacecraftFsm::default();
        assert_eq!(
            fsm.command_maneuver(0.0),
            Err(ManeuverRejected(S::SafeMode))
        );
    }

    #[test]
    fn emergency_and_recovery() {
        let mut fsm = SpacecraftFsm::default();
        fsm.update(0.1, 0.0);
        fsm.update(0.0, 1.0);
        assert_eq!(fsm.update(1.0, 2.0).map(|t| t.to), Some(S::Emergency));
        assert!(!fsm.state().attitude_control_enabled());
        assert_eq!(fsm.update(0.0, 10.0), None);
        assert_eq!(fsm.update(0.0, 40.0).map(|t| t.to), Some(S::SafeMode));
    }
}
