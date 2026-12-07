//! The full translational + rotational state of a spacecraft.

use crate::models::spacecraft::SpacecraftProperties;
use crate::numerics::Quaternion;
use hifitime::Epoch;
use nalgebra as na;
use std::ops::{Add, Mul};

/// Spacecraft state vector.
///
/// `State` doubles as its own time derivative inside the integrator, which is why it
/// implements [`Add`] and [`Mul<f64>`]: only the integrated quantities (position, velocity,
/// attitude and angular velocity) take part in that arithmetic. Bookkeeping fields such as
/// the epoch are carried through from the left-hand operand unchanged.
#[derive(Debug)]
pub struct State<'a, T> {
    pub spacecraft: &'a T,
    pub mass: f64,
    pub inertia_tensor: na::Matrix3<f64>,

    /// Position in GCRS \[m\].
    pub position: na::Vector3<f64>,
    /// Velocity in GCRS \[m/s\].
    pub velocity: na::Vector3<f64>,

    /// Body-to-GCRS attitude.
    pub quaternion: Quaternion,
    /// Body-frame angular velocity \[rad/s\].
    pub angular_velocity: na::Vector3<f64>,

    pub epoch: Epoch,
    /// Seconds since mission start.
    pub mission_elapsed_time: f64,
    pub fuel_mass: f64,
}

// Manual impls: deriving would wrongly require `T: Clone`/`T: Copy` even though only `&T`
// is stored.
impl<T> Clone for State<'_, T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for State<'_, T> {}

impl<'a, T: SpacecraftProperties> State<'a, T> {
    /// Initial state at mission start; mass and inertia come from the spacecraft model and
    /// 10 % of the mass is budgeted as fuel.
    pub fn new(
        spacecraft: &'a T,
        position: na::Vector3<f64>,
        velocity: na::Vector3<f64>,
        quaternion: Quaternion,
        angular_velocity: na::Vector3<f64>,
        epoch: Epoch,
    ) -> Self {
        let mass = spacecraft.mass();
        Self {
            spacecraft,
            mass,
            inertia_tensor: spacecraft.inertia_tensor(),
            position,
            velocity,
            quaternion,
            angular_velocity,
            epoch,
            mission_elapsed_time: 0.0,
            fuel_mass: mass * 0.1,
        }
    }
}

impl<T> State<'_, T> {
    /// A copy of `self` with every integrated quantity zeroed: the starting point for a
    /// time derivative.
    #[must_use]
    pub fn zeroed_derivative(&self) -> Self {
        Self {
            position: na::Vector3::zeros(),
            velocity: na::Vector3::zeros(),
            quaternion: Quaternion::ZERO,
            angular_velocity: na::Vector3::zeros(),
            mission_elapsed_time: 0.0,
            ..*self
        }
    }

    /// Height above the WGS84 ellipsoid measured along the radius vector \[m\].
    ///
    /// Cheaper than a full geodetic conversion and accurate to a few metres in LEO, which
    /// makes it suitable for per-step ground-impact checks.
    pub fn ellipsoid_altitude(&self) -> f64 {
        use crate::constants::{WGS84_A, WGS84_F};
        let r = self.position.norm();
        let b = WGS84_A * (1.0 - WGS84_F);
        let e2 = WGS84_F * (2.0 - WGS84_F);
        let cos_lat = self.position.xy().norm() / r;
        r - b / (1.0 - e2 * cos_lat * cos_lat).sqrt()
    }
}

impl<T> Add for State<'_, T> {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self {
            position: self.position + rhs.position,
            velocity: self.velocity + rhs.velocity,
            quaternion: self.quaternion + rhs.quaternion,
            angular_velocity: self.angular_velocity + rhs.angular_velocity,
            mission_elapsed_time: self.mission_elapsed_time + rhs.mission_elapsed_time,
            ..self
        }
    }
}

impl<T> Mul<f64> for State<'_, T> {
    type Output = Self;

    fn mul(self, k: f64) -> Self {
        Self {
            position: self.position * k,
            velocity: self.velocity * k,
            quaternion: self.quaternion * k,
            angular_velocity: self.angular_velocity * k,
            mission_elapsed_time: self.mission_elapsed_time * k,
            ..self
        }
    }
}
