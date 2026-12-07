//! Coupled translational and rotational equations of motion.

use super::attitude::angular_acceleration;
use super::drag::drag_force;
use super::gravity::gravity_acceleration;
use crate::models::{SpacecraftProperties, State};
use nalgebra as na;
use std::marker::PhantomData;

/// A system `ẋ = f(x)` that can be numerically integrated.
pub trait EquationsOfMotion {
    type State;

    fn derivative(&self, state: &Self::State) -> Self::State;
}

/// 6-DOF spacecraft dynamics under gravity, drag and constant (over a step) control inputs.
#[derive(Debug, Clone, Copy)]
pub struct SpacecraftDynamics<'a, T> {
    /// Thrust force in GCRS \[N\].
    pub thrust: na::Vector3<f64>,
    /// Control torque in the body frame \[N m\].
    pub torque: na::Vector3<f64>,
    _spacecraft: PhantomData<&'a T>,
}

impl<T> SpacecraftDynamics<'_, T> {
    pub fn new(thrust: na::Vector3<f64>, torque: na::Vector3<f64>) -> Self {
        Self {
            thrust,
            torque,
            _spacecraft: PhantomData,
        }
    }
}

impl<'a, T: SpacecraftProperties> EquationsOfMotion for SpacecraftDynamics<'a, T> {
    type State = State<'a, T>;

    fn derivative(&self, state: &Self::State) -> Self::State {
        let external_force =
            drag_force(state.spacecraft, &state.position, &state.velocity) + self.thrust;

        Self::State {
            position: state.velocity,
            velocity: gravity_acceleration(&state.position) + external_force / state.mass,
            angular_velocity: angular_acceleration(state, &self.torque),
            quaternion: state
                .quaternion
                .kinematics_derivative(&state.angular_velocity),
            ..state.zeroed_derivative()
        }
    }
}
