//! Apsis-targeting (Hohmann-style) orbit-raising guidance.

use crate::constants::MU_EARTH;
use crate::models::SpacecraftProperties;
use crate::physics::orbital::{Apsides, Apsis};
use nalgebra as na;

/// Burns prograde/retrograde at the opposite apsis until the targeted apsis reaches
/// `target_radius`.
///
/// To change the apoapsis it burns at periapsis, and vice versa.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ApsisTargeting {
    target_radius: f64,
    target: Apsis,
    start_time: f64,
    /// Radius tolerance for both "at apsis" and "target reached" checks \[m\].
    tolerance: f64,
    /// Upper bound on the Δv requested per call \[m/s\].
    max_delta_v: f64,
}

impl ApsisTargeting {
    pub const DEFAULT_TOLERANCE: f64 = 100.0;
    pub const DEFAULT_MAX_DELTA_V: f64 = 100.0;

    /// Targets `target` to reach `target_radius` \[m\], starting at mission time `start_time` \[s\].
    pub fn new(target_radius: f64, target: Apsis, start_time: f64) -> Self {
        Self {
            target_radius,
            target,
            start_time,
            tolerance: Self::DEFAULT_TOLERANCE,
            max_delta_v: Self::DEFAULT_MAX_DELTA_V,
        }
    }

    pub fn target(&self) -> Apsis {
        self.target
    }

    pub fn target_radius(&self) -> f64 {
        self.target_radius
    }

    /// Commanded thrust force in GCRS \[N\] for the current state.
    ///
    /// The command is the force that would deliver the remaining Δv (clamped to
    /// `max_delta_v`) over one second.
    pub fn desired_force<T: SpacecraftProperties>(
        &self,
        spacecraft: &T,
        r: &na::Vector3<f64>,
        v: &na::Vector3<f64>,
        mission_time: f64,
    ) -> na::Vector3<f64> {
        if mission_time < self.start_time {
            return na::Vector3::zeros();
        }

        let apsides = Apsides::from_cartesian(r, v);
        if (apsides.radius(self.target) - self.target_radius).abs() <= self.tolerance {
            return na::Vector3::zeros();
        }

        let burn_apsis = match self.target {
            Apsis::Apoapsis => Apsis::Periapsis,
            Apsis::Periapsis => Apsis::Apoapsis,
        };
        let r_mag = r.norm();
        if apsides.nearest(r_mag, self.tolerance) != Some(burn_apsis) {
            return na::Vector3::zeros();
        }

        // Vis-viva speed for the orbit with apsides (r_mag, target_radius).
        let target_speed = (MU_EARTH * (2.0 / r_mag - 2.0 / (self.target_radius + r_mag))).sqrt();
        let delta_v = (target_speed - v.norm()).clamp(-self.max_delta_v, self.max_delta_v);

        v.normalize() * delta_v * spacecraft.mass()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::WGS84_A;
    use crate::models::SimpleSat;
    use crate::physics::orbital::KeplerianElements;

    #[test]
    fn burns_prograde_at_periapsis_to_raise_apoapsis() {
        let (r, v) =
            KeplerianElements::from_apsides(WGS84_A + 300e3, WGS84_A + 400e3, 0.0, 0.0, 0.0, 0.0)
                .to_cartesian();
        let guidance = ApsisTargeting::new(WGS84_A + 800e3, Apsis::Apoapsis, 0.0);
        let force = guidance.desired_force(&SimpleSat, &r, &v, 0.0);
        assert!(force.dot(&v) > 0.0);
    }

    #[test]
    fn idle_away_from_burn_apsis_or_before_start() {
        let elements =
            KeplerianElements::from_apsides(WGS84_A + 300e3, WGS84_A + 400e3, 0.0, 0.0, 0.0, 0.0);
        let guidance = ApsisTargeting::new(WGS84_A + 800e3, Apsis::Apoapsis, 10.0);

        let (r, v) = elements.to_cartesian();
        assert_eq!(
            guidance.desired_force(&SimpleSat, &r, &v, 0.0),
            na::Vector3::zeros()
        );

        let (r, v) = KeplerianElements {
            true_anomaly: 1.5,
            ..elements
        }
        .to_cartesian();
        assert_eq!(
            guidance.desired_force(&SimpleSat, &r, &v, 20.0),
            na::Vector3::zeros()
        );
    }
}
