//! Two-body orbital mechanics: Keplerian elements, apsides and anomaly conversions.

use crate::constants::{MU_EARTH, PI};
use nalgebra as na;

/// Below this, eccentricity / node-vector magnitudes are treated as zero.
const SINGULARITY_TOLERANCE: f64 = 1e-11;

/// Wraps an angle into `[0, 2π)`.
fn wrap_two_pi(angle: f64) -> f64 {
    angle.rem_euclid(2.0 * PI)
}

/// Classical Keplerian orbital elements. Distances in metres, angles in radians.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KeplerianElements {
    pub semi_major_axis: f64,
    pub eccentricity: f64,
    pub inclination: f64,
    /// Right ascension of the ascending node, Ω.
    pub raan: f64,
    /// Argument of periapsis, ω.
    pub arg_of_periapsis: f64,
    /// True anomaly, ν.
    pub true_anomaly: f64,
}

impl KeplerianElements {
    /// Elements of an orbit with the given periapsis and apoapsis radii \[m\].
    pub fn from_apsides(
        periapsis_radius: f64,
        apoapsis_radius: f64,
        inclination: f64,
        raan: f64,
        arg_of_periapsis: f64,
        true_anomaly: f64,
    ) -> Self {
        Self {
            semi_major_axis: (apoapsis_radius + periapsis_radius) / 2.0,
            eccentricity: (apoapsis_radius - periapsis_radius)
                / (apoapsis_radius + periapsis_radius),
            inclination,
            raan,
            arg_of_periapsis,
            true_anomaly,
        }
    }

    /// Converts a GCRS position \[m\] and velocity \[m/s\] to Keplerian elements.
    pub fn from_cartesian(r: &na::Vector3<f64>, v: &na::Vector3<f64>) -> Self {
        let mu = MU_EARTH;
        let h = r.cross(v);
        let n = na::Vector3::z().cross(&h);
        let n_mag = n.norm();

        let r_mag = r.norm();
        let v_mag = v.norm();
        let e_vec = ((v_mag * v_mag - mu / r_mag) * r - r.dot(v) * v) / mu;
        let e = e_vec.norm();

        let specific_energy = v_mag * v_mag / 2.0 - mu / r_mag;
        let circular = e < SINGULARITY_TOLERANCE;
        let equatorial = n_mag < SINGULARITY_TOLERANCE;

        let raan = if equatorial {
            0.0
        } else {
            wrap_two_pi(n.y.atan2(n.x))
        };

        let arg_of_periapsis = match (circular, equatorial) {
            (true, _) => 0.0,
            (false, true) => wrap_two_pi(e_vec.y.atan2(e_vec.x)),
            (false, false) => wrap_two_pi(h.dot(&n.cross(&e_vec)).atan2(h.norm() * n.dot(&e_vec))),
        };

        let true_anomaly = match (circular, equatorial) {
            (true, true) => wrap_two_pi(r.y.atan2(r.x)),
            (true, false) => wrap_two_pi(h.dot(&n.cross(r)).atan2(h.norm() * n.dot(r))),
            (false, _) => wrap_two_pi(h.dot(&e_vec.cross(r)).atan2(h.norm() * e_vec.dot(r))),
        };

        Self {
            semi_major_axis: -mu / (2.0 * specific_energy),
            eccentricity: e,
            inclination: (h.z / h.norm()).acos(),
            raan,
            arg_of_periapsis,
            true_anomaly,
        }
    }

    /// Converts to GCRS position \[m\] and velocity \[m/s\].
    pub fn to_cartesian(&self) -> (na::Vector3<f64>, na::Vector3<f64>) {
        let Self {
            semi_major_axis: a,
            eccentricity: e,
            true_anomaly: nu,
            ..
        } = *self;

        let p = a * (1.0 - e * e);
        let r_mag = p / (1.0 + e * nu.cos());
        let k = (MU_EARTH / p).sqrt();

        let r_perifocal = na::Vector3::new(r_mag * nu.cos(), r_mag * nu.sin(), 0.0);
        let v_perifocal = na::Vector3::new(-k * nu.sin(), k * (e + nu.cos()), 0.0);

        let perifocal_to_inertial =
            na::Rotation3::from_axis_angle(&na::Vector3::z_axis(), self.raan)
                * na::Rotation3::from_axis_angle(&na::Vector3::x_axis(), self.inclination)
                * na::Rotation3::from_axis_angle(&na::Vector3::z_axis(), self.arg_of_periapsis);

        (
            perifocal_to_inertial * r_perifocal,
            perifocal_to_inertial * v_perifocal,
        )
    }

    /// Orbital period \[s\].
    pub fn period(&self) -> f64 {
        orbital_period(self.semi_major_axis)
    }
}

/// Which end of the line of apsides.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Apsis {
    Periapsis,
    Apoapsis,
}

/// Periapsis and apoapsis radii \[m\].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Apsides {
    pub periapsis: f64,
    pub apoapsis: f64,
}

impl Apsides {
    /// Apsides of the osculating orbit through `r` \[m\], `v` \[m/s\].
    pub fn from_cartesian(r: &na::Vector3<f64>, v: &na::Vector3<f64>) -> Self {
        let mu = MU_EARTH;
        let specific_energy = v.norm_squared() / 2.0 - mu / r.norm();
        let h2 = r.cross(v).norm_squared();
        let a = -mu / (2.0 * specific_energy);
        let e = (1.0 + 2.0 * specific_energy * h2 / (mu * mu))
            .max(0.0)
            .sqrt();
        Self {
            periapsis: a * (1.0 - e),
            apoapsis: a * (1.0 + e),
        }
    }

    pub fn radius(&self, apsis: Apsis) -> f64 {
        match apsis {
            Apsis::Periapsis => self.periapsis,
            Apsis::Apoapsis => self.apoapsis,
        }
    }

    /// The apsis a body at radius `r` is within `tolerance` of, if any. Periapsis wins when
    /// the orbit is (near-)circular.
    pub fn nearest(&self, r: f64, tolerance: f64) -> Option<Apsis> {
        if (r - self.periapsis).abs() < tolerance {
            Some(Apsis::Periapsis)
        } else if (r - self.apoapsis).abs() < tolerance {
            Some(Apsis::Apoapsis)
        } else {
            None
        }
    }
}

/// Period of an orbit with semi-major axis `a` \[m\], in seconds.
pub fn orbital_period(a: f64) -> f64 {
    2.0 * PI * (a.powi(3) / MU_EARTH).sqrt()
}

/// Circular orbital speed at radius `r` \[m\], in m/s.
pub fn circular_velocity(r: f64) -> f64 {
    (MU_EARTH / r).sqrt()
}

/// True anomaly → eccentric anomaly, in `[0, 2π)`.
pub fn true_to_eccentric_anomaly(true_anomaly: f64, e: f64) -> f64 {
    if e < SINGULARITY_TOLERANCE {
        return true_anomaly;
    }
    let y = (1.0 - e * e).sqrt() * true_anomaly.sin();
    wrap_two_pi(y.atan2(e + true_anomaly.cos()))
}

/// Eccentric anomaly → mean anomaly (Kepler's equation), in `[0, 2π)`.
pub fn eccentric_to_mean_anomaly(eccentric_anomaly: f64, e: f64) -> f64 {
    wrap_two_pi(eccentric_anomaly - e * eccentric_anomaly.sin())
}

/// Solves Kepler's equation for the eccentric anomaly with Newton–Raphson.
pub fn mean_to_eccentric_anomaly(
    mean_anomaly: f64,
    e: f64,
    tolerance: f64,
    max_iterations: u32,
) -> f64 {
    if e < SINGULARITY_TOLERANCE {
        return mean_anomaly;
    }
    let m = wrap_two_pi(mean_anomaly);
    let mut ecc = if m < PI { m + e / 2.0 } else { m - e / 2.0 };
    for _ in 0..max_iterations {
        let delta = (ecc - e * ecc.sin() - m) / (1.0 - e * ecc.cos());
        ecc -= delta;
        if delta.abs() <= tolerance {
            break;
        }
    }
    wrap_two_pi(ecc)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::WGS84_A;
    use approx::assert_relative_eq;

    fn sample_orbit() -> KeplerianElements {
        KeplerianElements {
            semi_major_axis: 7_000e3,
            eccentricity: 0.05,
            inclination: 51.6_f64.to_radians(),
            raan: 1.2,
            arg_of_periapsis: 0.7,
            true_anomaly: 2.1,
        }
    }

    #[test]
    fn cartesian_round_trip() {
        let elements = sample_orbit();
        let (r, v) = elements.to_cartesian();
        let back = KeplerianElements::from_cartesian(&r, &v);
        assert_relative_eq!(
            back.semi_major_axis,
            elements.semi_major_axis,
            max_relative = 1e-9
        );
        assert_relative_eq!(back.eccentricity, elements.eccentricity, epsilon = 1e-9);
        assert_relative_eq!(back.inclination, elements.inclination, epsilon = 1e-9);
        assert_relative_eq!(back.raan, elements.raan, epsilon = 1e-9);
        assert_relative_eq!(
            back.arg_of_periapsis,
            elements.arg_of_periapsis,
            epsilon = 1e-9
        );
        assert_relative_eq!(back.true_anomaly, elements.true_anomaly, epsilon = 1e-9);
    }

    #[test]
    fn apsides_match_elements() {
        let rp = WGS84_A + 300e3;
        let ra = WGS84_A + 800e3;
        let (r, v) = KeplerianElements::from_apsides(rp, ra, 0.5, 0.0, 0.0, 1.0).to_cartesian();
        let apsides = Apsides::from_cartesian(&r, &v);
        assert_relative_eq!(apsides.periapsis, rp, max_relative = 1e-9);
        assert_relative_eq!(apsides.apoapsis, ra, max_relative = 1e-9);
    }

    #[test]
    fn kepler_equation_round_trip() {
        for &e in &[0.0, 0.1, 0.5, 0.9] {
            for i in 0..12 {
                let ecc = f64::from(i) * PI / 6.0;
                let m = eccentric_to_mean_anomaly(ecc, e);
                let solved = mean_to_eccentric_anomaly(m, e, 1e-14, 50);
                let diff = (solved - ecc).sin().atan2((solved - ecc).cos());
                assert_relative_eq!(diff, 0.0, epsilon = 1e-10);
            }
        }
    }

    #[test]
    fn leo_period_is_about_90_minutes() {
        assert_relative_eq!(orbital_period(WGS84_A + 400e3) / 60.0, 92.4, epsilon = 0.2);
    }
}
