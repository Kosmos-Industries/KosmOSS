//! GCRS → ITRS → geodetic transformations.

use super::eop::EopData;
use crate::constants::{ARCSEC_TO_RAD, J2000_JD, PI, WGS84_A, WGS84_F};
use hifitime::Epoch;
use nalgebra as na;

/// WGS84 geodetic coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geodetic {
    /// Longitude, east positive \[deg\], in `(-180, 180]`.
    pub longitude_deg: f64,
    /// Geodetic latitude \[deg\].
    pub latitude_deg: f64,
    /// Height above the WGS84 ellipsoid \[m\]. Negative below the surface.
    pub altitude_m: f64,
}

/// Converts an ITRS (Earth-fixed) position \[m\] to WGS84 geodetic coordinates.
pub fn itrs_to_geodetic(pos: &na::Vector3<f64>) -> Geodetic {
    let (x, y, z) = (pos.x, pos.y, pos.z);
    let a = WGS84_A;
    let f = WGS84_F;
    let b = a * (1.0 - f);
    let e2 = f * (2.0 - f);
    let p = x.hypot(y);

    if p < 1e-10 {
        return Geodetic {
            longitude_deg: 0.0,
            latitude_deg: if z < 0.0 { -90.0 } else { 90.0 },
            altitude_m: z.abs() - b,
        };
    }

    let normal_radius = |lat: f64| a / (1.0 - e2 * lat.sin().powi(2)).sqrt();
    let mut latitude = z.atan2(p * (1.0 - e2));
    for _ in 0..10 {
        let n = normal_radius(latitude);
        let h = p / latitude.cos() - n;
        let next = z.atan2(p * (1.0 - e2 * n / (n + h)));
        let converged = (next - latitude).abs() < 1e-12;
        latitude = next;
        if converged {
            break;
        }
    }

    Geodetic {
        longitude_deg: y.atan2(x).to_degrees(),
        latitude_deg: latitude.to_degrees(),
        altitude_m: p / latitude.cos() - normal_radius(latitude),
    }
}

/// Converts a GCRS position to ITRS with a simplified IAU 2006/2000A CIO-based model
/// (`W · R₃(ERA − s) · Q`).
pub fn gcrs_to_itrs(position: &na::Vector3<f64>, epoch: &Epoch, eop: &EopData) -> na::Vector3<f64> {
    // Precession–nutation is a function of TT; Earth rotation of UT1.
    let t = (epoch.to_jde_tt_days() - J2000_JD) / 36_525.0;
    let ut1_jd = epoch.to_jde_utc_days() + eop.ut1_utc / 86_400.0;
    let era = 2.0 * PI * (0.779_057_273_264 + 1.002_737_811_911_354_5 * (ut1_jd - J2000_JD));

    // CIP coordinates X, Y (truncated series, ~1 mas) and CIO locator s.
    let x = (-0.016_617 + 2_004.191_898 * t - 0.429_782_9 * t * t - 0.198_618_34 * t.powi(3))
        * ARCSEC_TO_RAD;
    let y = (-0.006_951 - 0.025_896 * t - 22.407_274_7 * t * t + 0.001_900_59 * t.powi(3))
        * ARCSEC_TO_RAD;
    let s = (-0.001_550_6 + (-0.000_172_9 - 0.000_000_127 * t) * t) * ARCSEC_TO_RAD;

    let d = 1.0 + 0.5 * (x * x + y * y);
    #[rustfmt::skip]
    let q = na::Matrix3::new(
        1.0 - x * x / 2.0 / d, -x * y / 2.0 / d,        -x / d,
        -x * y / 2.0 / d,       1.0 - y * y / 2.0 / d,  -y / d,
        x,                      y,                       1.0 / d,
    );

    // R₃(θ) is a frame rotation, i.e. an active rotation of vectors by −θ.
    let earth_rotation = na::Rotation3::from_axis_angle(&na::Vector3::z_axis(), -(era - s));
    let polar_motion = na::Rotation3::from_euler_angles(
        -eop.y_pole * ARCSEC_TO_RAD,
        -eop.x_pole * ARCSEC_TO_RAD,
        0.0,
    );

    polar_motion * (earth_rotation * (q * position))
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn geodetic_on_equator_and_pole() {
        let g = itrs_to_geodetic(&na::Vector3::new(WGS84_A + 1_000.0, 0.0, 0.0));
        assert_relative_eq!(g.latitude_deg, 0.0, epsilon = 1e-9);
        assert_relative_eq!(g.longitude_deg, 0.0, epsilon = 1e-9);
        assert_relative_eq!(g.altitude_m, 1_000.0, epsilon = 1e-6);

        let g = itrs_to_geodetic(&na::Vector3::new(0.0, 0.0, -7_000e3));
        assert_eq!(g.latitude_deg, -90.0);
    }

    #[test]
    fn geodetic_mid_latitude_round_trip() {
        let (lat, lon, h) = (45_f64.to_radians(), 30_f64.to_radians(), 400e3);
        let e2 = WGS84_F * (2.0 - WGS84_F);
        let n = WGS84_A / (1.0 - e2 * lat.sin().powi(2)).sqrt();
        let pos = na::Vector3::new(
            (n + h) * lat.cos() * lon.cos(),
            (n + h) * lat.cos() * lon.sin(),
            (n * (1.0 - e2) + h) * lat.sin(),
        );
        let g = itrs_to_geodetic(&pos);
        assert_relative_eq!(g.latitude_deg, 45.0, epsilon = 1e-9);
        assert_relative_eq!(g.longitude_deg, 30.0, epsilon = 1e-9);
        assert_relative_eq!(g.altitude_m, h, epsilon = 1e-4);
    }

    #[test]
    fn earth_rotation_angle_at_j2000() {
        // At J2000.0 the Earth Rotation Angle is ≈ 280.46°, so the inertial +X axis (the
        // equinox direction) sits at longitude ≈ −280.46° ≡ +79.54°.
        let epoch = Epoch::from_gregorian_utc_hms(2000, 1, 1, 12, 0, 0);
        let eop = EopData {
            ut1_utc: 0.355,
            x_pole: 0.0,
            y_pole: 0.0,
            ..EopData::default()
        };
        let itrs = gcrs_to_itrs(&na::Vector3::new(WGS84_A, 0.0, 0.0), &epoch, &eop);
        let g = itrs_to_geodetic(&itrs);
        assert_relative_eq!(g.longitude_deg, 79.54, epsilon = 0.02);
    }

    #[test]
    fn inertially_fixed_point_drifts_west() {
        let t0 = Epoch::from_gregorian_utc_hms(2024, 3, 1, 0, 0, 0);
        let t1 = t0 + hifitime::Duration::from_seconds(600.0);
        let r = na::Vector3::new(WGS84_A, 0.0, 0.0);
        let eop = EopData::default();
        let lon0 = itrs_to_geodetic(&gcrs_to_itrs(&r, &t0, &eop)).longitude_deg;
        let lon1 = itrs_to_geodetic(&gcrs_to_itrs(&r, &t1, &eop)).longitude_deg;
        let drift = (lon1 - lon0 + 540.0).rem_euclid(360.0) - 180.0;
        assert_relative_eq!(drift, -600.0 * 360.0 / 86_164.1, epsilon = 0.01);
    }
}
