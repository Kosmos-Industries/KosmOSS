//! Physical and mathematical constants. All values are SI unless noted otherwise.

pub use std::f64::consts::PI;

/// Newtonian gravitational constant \[m³ kg⁻¹ s⁻²\].
pub const G: f64 = 6.674_30e-11;
/// Mass of the Earth \[kg\].
pub const M_EARTH: f64 = 5.972e24;
/// Earth's standard gravitational parameter, `G * M_EARTH` \[m³ s⁻²\].
pub const MU_EARTH: f64 = G * M_EARTH;
/// Mean (volumetric) radius of the Earth \[m\].
pub const R_EARTH: f64 = 6.371e6;
/// Earth's rotation rate \[rad/s\].
pub const EARTH_ANGULAR_VELOCITY: f64 = 7.292_115_0e-5;
/// Vacuum permeability μ₀ \[H/m\].
pub const VACUUM_PERMEABILITY: f64 = 4.0 * PI * 1e-7;
/// WGS84 semi-major axis \[m\].
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS84 flattening \[-\].
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// Arcseconds to radians.
pub const ARCSEC_TO_RAD: f64 = PI / (180.0 * 3600.0);
/// Julian date of the J2000.0 epoch.
pub const J2000_JD: f64 = 2_451_545.0;
