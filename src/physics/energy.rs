//! Conserved quantities, used to monitor integration error.

use crate::constants::MU_EARTH;
use crate::models::State;
use nalgebra as na;

/// Two-body orbital energy (kinetic + potential) \[J\].
pub fn orbital_energy<T>(state: &State<'_, T>) -> f64 {
    let v = state.velocity.norm();
    0.5 * state.mass * v * v - MU_EARTH * state.mass / state.position.norm()
}

/// Orbital angular momentum `r × m v` \[kg m²/s\].
pub fn orbital_angular_momentum<T>(state: &State<'_, T>) -> na::Vector3<f64> {
    state.position.cross(&(state.velocity * state.mass))
}
