//! Quaternions for spacecraft attitude, using the scalar-first convention `q = \[w, x, y, z\]`.

use nalgebra as na;
use std::ops::{Add, Mul};

/// A (not necessarily unit) quaternion `w + xi + yj + zk`.
///
/// When used as an attitude, `q` maps body-frame vectors into the inertial (GCRS) frame via
/// [`Quaternion::to_rotation_matrix`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quaternion {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Quaternion {
    pub const IDENTITY: Self = Self::new(1.0, 0.0, 0.0, 0.0);
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0, 0.0);

    pub const fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Self { w, x, y, z }
    }

    /// Builds a pure quaternion `(0, v)` from a 3-vector.
    pub fn pure(v: &na::Vector3<f64>) -> Self {
        Self::new(0.0, v.x, v.y, v.z)
    }

    pub fn scalar(&self) -> f64 {
        self.w
    }

    pub fn vector(&self) -> na::Vector3<f64> {
        na::Vector3::new(self.x, self.y, self.z)
    }

    pub fn norm(&self) -> f64 {
        (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    /// Returns the unit quaternion pointing in the same direction.
    #[must_use]
    pub fn normalize(&self) -> Self {
        *self * self.norm().recip()
    }

    #[must_use]
    pub fn conjugate(&self) -> Self {
        Self::new(self.w, -self.x, -self.y, -self.z)
    }

    /// Direction-cosine matrix that rotates body-frame vectors into the reference frame.
    pub fn to_rotation_matrix(&self) -> na::Matrix3<f64> {
        let Self { w, x, y, z } = *self;
        na::Matrix3::new(
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        )
    }

    /// Attitude kinematics `q̇ = ½ q ⊗ (0, ω)` for body-frame angular velocity `ω`.
    pub fn kinematics_derivative(&self, body_rate: &na::Vector3<f64>) -> Self {
        (*self * Self::pure(body_rate)) * 0.5
    }
}

impl Default for Quaternion {
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// Hamilton product.
impl Mul for Quaternion {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self {
        let (v1, v2) = (self.vector(), rhs.vector());
        let w = self.w * rhs.w - v1.dot(&v2);
        let v = self.w * v2 + rhs.w * v1 + v1.cross(&v2);
        Self::new(w, v.x, v.y, v.z)
    }
}

impl Mul<f64> for Quaternion {
    type Output = Self;

    fn mul(self, k: f64) -> Self {
        Self::new(self.w * k, self.x * k, self.y * k, self.z * k)
    }
}

impl Add for Quaternion {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self::new(
            self.w + rhs.w,
            self.x + rhs.x,
            self.y + rhs.y,
            self.z + rhs.z,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use std::f64::consts::FRAC_PI_2;

    fn about_z(angle: f64) -> Quaternion {
        Quaternion::new((angle / 2.0).cos(), 0.0, 0.0, (angle / 2.0).sin())
    }

    #[test]
    fn identity_is_neutral() {
        let q = Quaternion::new(0.5, 0.5, -0.5, 0.5);
        assert_eq!(q * Quaternion::IDENTITY, q);
        assert_eq!(Quaternion::IDENTITY * q, q);
    }

    #[test]
    fn rotation_matrix_rotates_vectors() {
        let r = about_z(FRAC_PI_2).to_rotation_matrix();
        let rotated = r * na::Vector3::x();
        assert_relative_eq!(rotated, na::Vector3::y(), epsilon = 1e-12);
        assert_relative_eq!(r * r.transpose(), na::Matrix3::identity(), epsilon = 1e-12);
    }

    #[test]
    fn product_composes_rotations() {
        let q = about_z(0.3) * about_z(0.4);
        assert_relative_eq!(q.w, about_z(0.7).w, epsilon = 1e-12);
        assert_relative_eq!(q.z, about_z(0.7).z, epsilon = 1e-12);
    }

    #[test]
    fn conjugate_inverts_unit_quaternion() {
        let q = Quaternion::new(1.0, 2.0, 3.0, 4.0).normalize();
        let p = q * q.conjugate();
        assert_relative_eq!(p.w, 1.0, epsilon = 1e-12);
        assert_relative_eq!(p.vector().norm(), 0.0, epsilon = 1e-12);
    }

    #[test]
    fn kinematics_matches_component_form() {
        let q = Quaternion::new(0.9, 0.1, -0.3, 0.2);
        let w = na::Vector3::new(0.05, -0.02, 0.01);
        let d = q.kinematics_derivative(&w);
        assert_relative_eq!(
            d.w,
            -0.5 * (q.x * w.x + q.y * w.y + q.z * w.z),
            epsilon = 1e-15
        );
        assert_relative_eq!(
            d.x,
            0.5 * (q.w * w.x + q.y * w.z - q.z * w.y),
            epsilon = 1e-15
        );
        assert_relative_eq!(
            d.y,
            0.5 * (q.w * w.y + q.z * w.x - q.x * w.z),
            epsilon = 1e-15
        );
        assert_relative_eq!(
            d.z,
            0.5 * (q.w * w.z + q.x * w.y - q.y * w.x),
            epsilon = 1e-15
        );
    }
}
