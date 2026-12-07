//! Point-mass Earth gravity.

use crate::constants::MU_EARTH;
use nalgebra as na;

/// Two-body gravitational acceleration at `position` (GCRS, m) \[m/s²\].
pub fn gravity_acceleration(position: &na::Vector3<f64>) -> na::Vector3<f64> {
    let r = position.norm();
    -MU_EARTH / (r * r * r) * position
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn surface_gravity_is_about_9_8() {
        let g = gravity_acceleration(&na::Vector3::new(crate::constants::R_EARTH, 0.0, 0.0));
        assert_relative_eq!(g.x, -9.82, epsilon = 0.01);
        assert_eq!((g.y, g.z), (0.0, 0.0));
    }
}
