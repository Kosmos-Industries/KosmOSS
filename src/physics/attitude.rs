//! Rigid-body rotational dynamics.

use crate::constants::MU_EARTH;
use crate::models::State;
use nalgebra as na;

/// Gravity-gradient torque in the body frame \[N m\]: `τ = 3μ/r³ · (r̂ × I r̂)`.
pub fn gravity_gradient_torque<T>(state: &State<'_, T>) -> na::Vector3<f64> {
    let r = state.position.norm();
    let body_to_inertial = state.quaternion.to_rotation_matrix();
    let nadir_body = body_to_inertial.transpose() * (state.position / r);
    (3.0 * MU_EARTH / r.powi(3)) * nadir_body.cross(&(state.inertia_tensor * nadir_body))
}

/// Euler's rotation equation, `ω̇ = I⁻¹ (τ − ω × Iω)`, with gravity-gradient torque plus the
/// supplied body-frame control torque.
///
/// # Panics
///
/// Panics if the inertia tensor is singular.
pub fn angular_acceleration<T>(
    state: &State<'_, T>,
    control_torque: &na::Vector3<f64>,
) -> na::Vector3<f64> {
    let inertia = state.inertia_tensor;
    let w = state.angular_velocity;
    let torque = gravity_gradient_torque(state) + control_torque;
    let gyroscopic = w.cross(&(inertia * w));
    inertia
        .try_inverse()
        .expect("inertia tensor must be invertible")
        * (torque - gyroscopic)
}
