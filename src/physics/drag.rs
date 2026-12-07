//! Aerodynamic drag.

use super::environment::atmospheric_density;
use crate::models::SpacecraftProperties;
use nalgebra as na;

/// Drag force opposing `velocity` \[N\]. Assumes a non-rotating atmosphere.
pub fn drag_force<T: SpacecraftProperties>(
    spacecraft: &T,
    position: &na::Vector3<f64>,
    velocity: &na::Vector3<f64>,
) -> na::Vector3<f64> {
    let speed = velocity.norm();
    if speed == 0.0 {
        return na::Vector3::zeros();
    }
    let rho = atmospheric_density(position);
    -0.5 * spacecraft.drag_coefficient() * spacecraft.reference_area() * rho * speed * velocity
}
