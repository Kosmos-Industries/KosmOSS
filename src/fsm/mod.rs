//! Spacecraft operational-mode state machine.

pub mod spacecraft_states;
pub mod state_machine;

pub use spacecraft_states::SpacecraftState;
pub use state_machine::{FsmConfig, ManeuverRejected, SpacecraftFsm, Transition};
