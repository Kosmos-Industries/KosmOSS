//! Classic fourth-order Runge–Kutta integrator.

use crate::physics::dynamics::EquationsOfMotion;
use std::ops::{Add, Mul};

/// Advances `state` by one fixed step `dt` using RK4.
pub fn rk4_step<E>(eom: &E, state: &E::State, dt: f64) -> E::State
where
    E: EquationsOfMotion,
    E::State: Copy + Add<Output = E::State> + Mul<f64, Output = E::State>,
{
    let s = *state;
    let k1 = eom.derivative(&s);
    let k2 = eom.derivative(&(s + k1 * (dt / 2.0)));
    let k3 = eom.derivative(&(s + k2 * (dt / 2.0)));
    let k4 = eom.derivative(&(s + k3 * dt));
    s + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (dt / 6.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// ẋ = x, exact solution x(t) = eᵗ.
    struct Exponential;

    impl EquationsOfMotion for Exponential {
        type State = f64;

        fn derivative(&self, x: &f64) -> f64 {
            *x
        }
    }

    #[test]
    fn integrates_exponential_to_fourth_order() {
        let dt = 0.01;
        let x = (0..100).fold(1.0, |x, _| rk4_step(&Exponential, &x, dt));
        assert_relative_eq!(x, std::f64::consts::E, epsilon = 1e-9);
    }
}
