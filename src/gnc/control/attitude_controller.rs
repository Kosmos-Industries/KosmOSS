//! Geometric (SO(3)) attitude controller tracking the local RSW (radial / along-track /
//! cross-track) frame.

use crate::numerics::Quaternion;
use nalgebra as na;

/// PD controller on SO(3) (Lee, Leok & McClamroch, 2010) with smooth torque saturation.
#[derive(Debug, Clone, PartialEq)]
pub struct GeometricAttitudeController {
    kp: f64,
    kd: f64,
    inertia: na::Matrix3<f64>,
    max_torque: f64,
}

impl GeometricAttitudeController {
    /// Default actuator limit \[N m\].
    pub const DEFAULT_MAX_TORQUE: f64 = 1.0;

    pub fn new(kp: f64, kd: f64, inertia: na::Matrix3<f64>) -> Self {
        Self {
            kp,
            kd,
            inertia,
            max_torque: Self::DEFAULT_MAX_TORQUE,
        }
    }

    /// Overrides the actuator torque limit \[N m\].
    #[must_use]
    pub fn with_max_torque(mut self, max_torque: f64) -> Self {
        self.max_torque = max_torque;
        self
    }

    pub fn max_torque(&self) -> f64 {
        self.max_torque
    }

    /// Body-frame control torque \[N m\] that drives the body axes onto the RSW frame.
    ///
    /// `q_body_to_gcrs` maps body vectors into GCRS; `w_body` is the body angular velocity.
    pub fn compute_control_torque(
        &self,
        r_gcrs: &na::Vector3<f64>,
        v_gcrs: &na::Vector3<f64>,
        q_body_to_gcrs: &Quaternion,
        w_body: &na::Vector3<f64>,
    ) -> na::Vector3<f64> {
        // Desired attitude: the RSW frame, as a rotation RSW -> GCRS. It is undefined for
        // purely radial motion, in which case no torque is commanded.
        let h = r_gcrs.cross(v_gcrs);
        if h.norm() <= f64::EPSILON * r_gcrs.norm() * v_gcrs.norm() {
            return na::Vector3::zeros();
        }
        let r_unit = r_gcrs.normalize();
        let w_unit = h.normalize();
        let s_unit = w_unit.cross(&r_unit);
        let rsw_to_gcrs = na::Matrix3::from_columns(&[r_unit, s_unit, w_unit]);

        let body_to_gcrs = q_body_to_gcrs.to_rotation_matrix();

        // Attitude error e_R = ½ (R_dᵀR − RᵀR_d)^∨.
        let r_error = body_to_gcrs.transpose() * rsw_to_gcrs;
        let skew = (r_error.transpose() - r_error) * 0.5;
        let e_r = na::Vector3::new(skew[(2, 1)], skew[(0, 2)], skew[(1, 0)]);

        // The RSW frame rotates about +W at the instantaneous orbital rate |h| / r².
        let orbital_rate = h.norm() / r_gcrs.norm_squared();
        let w_desired = r_error * na::Vector3::new(0.0, 0.0, orbital_rate);
        let e_w = w_body - w_desired;

        let torque = self.inertia * (-self.kp * e_r - self.kd * e_w);
        self.saturate(torque)
    }

    /// Smooth saturation: magnitude `τ_max · tanh(|τ| / τ_max)`, direction preserved.
    fn saturate(&self, torque: na::Vector3<f64>) -> na::Vector3<f64> {
        let magnitude = torque.norm();
        if magnitude == 0.0 {
            return torque;
        }
        torque * (self.max_torque * (magnitude / self.max_torque).tanh() / magnitude)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use std::f64::consts::FRAC_PI_4;

    fn circular_state() -> (na::Vector3<f64>, na::Vector3<f64>) {
        (
            na::Vector3::new(7_000e3, 0.0, 0.0),
            na::Vector3::new(0.0, 7.8e3, 0.0),
        )
    }

    #[test]
    fn zero_error_gives_zero_torque() {
        let controller = GeometricAttitudeController::new(1.0, 0.1, na::Matrix3::identity());
        let (r, v) = circular_state();
        // At this point RSW coincides with GCRS, so identity attitude is perfectly aligned
        // when the body rotates with the frame.
        let orbital_rate = v.norm() / r.norm();
        let w = na::Vector3::new(0.0, 0.0, orbital_rate);

        let torque = controller.compute_control_torque(&r, &v, &Quaternion::IDENTITY, &w);
        assert_relative_eq!(torque.norm(), 0.0, epsilon = 1e-12);
    }

    #[test]
    fn misalignment_produces_bounded_restoring_torque() {
        let controller = GeometricAttitudeController::new(1.0, 0.1, na::Matrix3::identity());
        let (r, v) = circular_state();
        // Body yawed +90° about Z relative to RSW.
        let q = Quaternion::new(FRAC_PI_4.cos(), 0.0, 0.0, FRAC_PI_4.sin());
        let w = na::Vector3::new(0.0, 0.0, v.norm() / r.norm());

        let torque = controller.compute_control_torque(&r, &v, &q, &w);
        assert!(torque.norm() > 0.0);
        assert!(torque.norm() <= controller.max_torque());
        // Restoring torque pushes back towards RSW: negative yaw.
        assert!(torque.z < 0.0);
    }

    #[test]
    fn radial_motion_commands_no_torque() {
        let controller = GeometricAttitudeController::new(1.0, 0.1, na::Matrix3::identity());
        let r = na::Vector3::new(7_000e3, 0.0, 0.0);
        let torque = controller.compute_control_torque(
            &r,
            &(r * 1e-3),
            &Quaternion::IDENTITY,
            &na::Vector3::zeros(),
        );
        assert_eq!(torque, na::Vector3::zeros());
    }

    #[test]
    fn saturation_never_exceeds_limit() {
        let controller = GeometricAttitudeController::new(1e6, 1e6, na::Matrix3::identity())
            .with_max_torque(0.2);
        let (r, v) = circular_state();
        let torque = controller.compute_control_torque(
            &r,
            &v,
            &Quaternion::new(0.0, 1.0, 0.0, 0.0),
            &na::Vector3::new(1.0, 1.0, 1.0),
        );
        assert!(torque.norm() <= 0.2 + 1e-12);
    }
}
