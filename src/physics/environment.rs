//! Simple space-environment models.

use crate::constants::{PI, R_EARTH, VACUUM_PERMEABILITY};
use nalgebra as na;

/// Sea-level atmospheric density \[kg/m³\].
const SEA_LEVEL_DENSITY: f64 = 1.225;
/// Atmospheric scale height \[m\].
const SCALE_HEIGHT: f64 = 7_200.0;
/// Earth's magnetic dipole moment \[A m²\].
const EARTH_DIPOLE_MOMENT: f64 = 7.94e22;
/// Solar flux at 1 AU \[W/m²\].
const SOLAR_CONSTANT: f64 = 1_361.0;

/// Exponential-atmosphere density at `position` (GCRS, m) \[kg/m³\].
pub fn atmospheric_density(position: &na::Vector3<f64>) -> f64 {
    let altitude = position.norm() - R_EARTH;
    SEA_LEVEL_DENSITY * (-altitude / SCALE_HEIGHT).exp()
}

/// Environmental conditions at a point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Environment {
    /// Height above the mean Earth radius \[m\].
    pub altitude: f64,
    /// Atmospheric density \[kg/m³\].
    pub density: f64,
    /// Magnetic field (simplified polar dipole) \[T\].
    pub magnetic_field: na::Vector3<f64>,
    /// Solar flux \[W/m²\].
    pub solar_flux: f64,
}

impl Environment {
    pub fn at(position: &na::Vector3<f64>) -> Self {
        let r = position.norm();
        let b0 = VACUUM_PERMEABILITY * EARTH_DIPOLE_MOMENT / (4.0 * PI * r.powi(3));
        Self {
            altitude: r - R_EARTH,
            density: atmospheric_density(position),
            magnetic_field: na::Vector3::new(0.0, 0.0, 2.0 * b0),
            solar_flux: SOLAR_CONSTANT,
        }
    }
}
