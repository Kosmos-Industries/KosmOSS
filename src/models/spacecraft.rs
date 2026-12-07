//! Spacecraft physical properties.

use nalgebra as na;

/// Physical properties the dynamics need to know about a vehicle.
pub trait SpacecraftProperties {
    /// Wet mass \[kg\].
    fn mass(&self) -> f64;
    /// Aerodynamic drag coefficient `C_D` \[-\].
    fn drag_coefficient(&self) -> f64;
    /// Reference area used for drag \[m²\].
    fn reference_area(&self) -> f64;
    /// Inertia tensor about the centre of mass, in the body frame \[kg m²\].
    fn inertia_tensor(&self) -> na::Matrix3<f64>;
}

/// A 100 kg spherical smallsat with an isotropic inertia tensor.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SimpleSat;

impl SimpleSat {
    pub const MASS: f64 = 100.0;
    pub const DRAG_COEFFICIENT: f64 = 2.2;
    pub const RADIUS: f64 = 1.0;
    pub const PRINCIPAL_INERTIA: f64 = 10.0;
}

impl SpacecraftProperties for SimpleSat {
    fn mass(&self) -> f64 {
        Self::MASS
    }

    fn drag_coefficient(&self) -> f64 {
        Self::DRAG_COEFFICIENT
    }

    fn reference_area(&self) -> f64 {
        std::f64::consts::PI * Self::RADIUS.powi(2)
    }

    fn inertia_tensor(&self) -> na::Matrix3<f64> {
        na::Matrix3::from_diagonal_element(Self::PRINCIPAL_INERTIA)
    }
}
