//! End-to-end mission scenario: propagates the spacecraft under GNC and FSM control and
//! streams telemetry.

use crate::constants::WGS84_A;
use crate::coordinates::{gcrs_to_itrs, itrs_to_geodetic, EopTable};
use crate::fsm::{SpacecraftFsm, Transition};
use crate::gnc::control::GeometricAttitudeController;
use crate::gnc::guidance::ApsisTargeting;
use crate::integrators::rk4_step;
use crate::models::{SimpleSat, SpacecraftProperties, State};
use crate::numerics::Quaternion;
use crate::physics::dynamics::SpacecraftDynamics;
use crate::physics::energy::{orbital_angular_momentum, orbital_energy};
use crate::physics::orbital::{Apsis, KeplerianElements};
use hifitime::{Duration, Epoch};
use nalgebra as na;
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::fmt;

/// Scenario parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct MissionConfig {
    pub start_epoch: Epoch,
    /// Total simulated time \[s\].
    pub duration: f64,
    /// Integration step \[s\].
    pub time_step: f64,
    /// Write a telemetry row every this many steps (rows are also written while thrusting).
    pub telemetry_interval: usize,
    pub initial_orbit: KeplerianElements,
    pub initial_attitude: Quaternion,
    /// Initial body rates \[rad/s\].
    pub initial_angular_velocity: na::Vector3<f64>,
    /// Attitude controller gains (proportional, derivative).
    pub attitude_gains: (f64, f64),
    /// Mission time at which an orbit maneuver is commanded \[s\].
    pub maneuver_time: f64,
    /// Apsis targeted by the maneuver and its target altitude above the WGS84 radius \[m\].
    pub maneuver_target: (Apsis, f64),
}

impl Default for MissionConfig {
    /// Orbit raise: a tumbling vehicle on a 300 × 400 km near-polar orbit, starting at
    /// apoapsis, detumbles, is commanded to maneuver at T+1000 s, burns prograde at the next
    /// periapsis (≈T+2670 s) to raise apoapsis to 800 km, then coasts up to the new apoapsis.
    fn default() -> Self {
        Self {
            start_epoch: Epoch::from_gregorian_utc_hms(2024, 3, 1, 23, 10, 0),
            duration: 6_000.0,
            time_step: 0.01,
            telemetry_interval: 600,
            initial_orbit: KeplerianElements::from_apsides(
                WGS84_A + 300e3,
                WGS84_A + 400e3,
                89_f64.to_radians(),
                std::f64::consts::PI,
                0.075 * std::f64::consts::PI,
                std::f64::consts::PI,
            ),
            initial_attitude: Quaternion::IDENTITY,
            initial_angular_velocity: na::Vector3::new(0.05, 0.02, 0.01),
            // ζ ≈ 0.95 (kd / 2√kp). The previous (1.0, 0.1) gave ζ ≈ 0.05 and could
            // overshoot into Emergency from some starting attitudes.
            attitude_gains: (0.1, 0.6),
            maneuver_time: 1_000.0,
            maneuver_target: (Apsis::Apoapsis, 800e3),
        }
    }
}

/// One telemetry row. Field names are the CSV headers consumed by the dashboard.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TelemetryRecord {
    #[serde(rename = "UTC Time")]
    pub utc_time: String,
    #[serde(rename = "Time (s)")]
    pub time: f64,
    #[serde(rename = "Position X (km)")]
    pub position_x: f64,
    #[serde(rename = "Position Y (km)")]
    pub position_y: f64,
    #[serde(rename = "Position Z (km)")]
    pub position_z: f64,
    #[serde(rename = "Velocity X (km/s)")]
    pub velocity_x: f64,
    #[serde(rename = "Velocity Y (km/s)")]
    pub velocity_y: f64,
    #[serde(rename = "Velocity Z (km/s)")]
    pub velocity_z: f64,
    #[serde(rename = "Longitude (deg)")]
    pub longitude: f64,
    #[serde(rename = "Latitude (deg)")]
    pub latitude: f64,
    #[serde(rename = "Altitude (km)")]
    pub altitude: f64,
    #[serde(rename = "Quaternion W")]
    pub quaternion_w: f64,
    #[serde(rename = "Quaternion X")]
    pub quaternion_x: f64,
    #[serde(rename = "Quaternion Y")]
    pub quaternion_y: f64,
    #[serde(rename = "Quaternion Z")]
    pub quaternion_z: f64,
    #[serde(rename = "Angular Velocity X (rad/s)")]
    pub angular_velocity_x: f64,
    #[serde(rename = "Angular Velocity Y (rad/s)")]
    pub angular_velocity_y: f64,
    #[serde(rename = "Angular Velocity Z (rad/s)")]
    pub angular_velocity_z: f64,
    #[serde(rename = "Energy Error")]
    pub energy_error: f64,
    #[serde(rename = "Angular Momentum Error")]
    pub angular_momentum_error: f64,
    #[serde(rename = "Control Torque X (N⋅m)")]
    pub torque_x: f64,
    #[serde(rename = "Control Torque Y (N⋅m)")]
    pub torque_y: f64,
    #[serde(rename = "Control Torque Z (N⋅m)")]
    pub torque_z: f64,
    #[serde(rename = "Thrust X (N)")]
    pub thrust_x: f64,
    #[serde(rename = "Thrust Y (N)")]
    pub thrust_y: f64,
    #[serde(rename = "Thrust Z (N)")]
    pub thrust_z: f64,
    #[serde(rename = "Current State")]
    pub fsm_state: String,
    #[serde(rename = "Time Since State Change (s)")]
    pub time_in_state: f64,
}

/// Something notable that happened during the mission.
#[derive(Debug, Clone, PartialEq)]
pub enum MissionEvent {
    Transition(Transition),
    ManeuverCommanded { time: f64 },
    ManeuverRejected { time: f64, reason: String },
    GroundImpact { time: f64 },
}

impl fmt::Display for MissionEvent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Transition(t) => write!(f, "State transition at {t}"),
            Self::ManeuverCommanded { time } => write!(f, "Maneuver commanded at t={time:.2}s"),
            Self::ManeuverRejected { time, reason } => write!(f, "t={time:.2}s: {reason}"),
            Self::GroundImpact { time } => write!(f, "Ground impact at t={time:.2}s"),
        }
    }
}

/// Where EOP values came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EopSource {
    Embedded,
    Downloaded,
    Defaults,
}

/// Outcome of a mission run.
#[derive(Debug, Clone, PartialEq)]
pub struct MissionSummary {
    pub steps: usize,
    pub records: usize,
    pub final_time: f64,
    pub events: Vec<MissionEvent>,
    pub eop_source: EopSource,
}

/// Failures that abort a mission run.
#[derive(Debug, thiserror::Error)]
pub enum MissionError {
    #[error("failed to write telemetry: {0}")]
    Telemetry(#[from] csv::Error),
    #[error(transparent)]
    Eop(#[from] crate::coordinates::EopError),
}

/// Runs the scenario, streaming telemetry to `sink`.
///
/// `on_event` is called as events happen, so callers can report progress live.
pub fn run<S, E>(
    config: &MissionConfig,
    mut sink: S,
    mut on_event: E,
) -> Result<MissionSummary, MissionError>
where
    S: FnMut(&TelemetryRecord) -> Result<(), csv::Error>,
    E: FnMut(&MissionEvent),
{
    let spacecraft = SimpleSat;
    let (eop_table, eop_source) = load_eop_table();

    let (position, velocity) = config.initial_orbit.to_cartesian();
    let mut state = State::new(
        &spacecraft,
        position,
        velocity,
        config.initial_attitude,
        config.initial_angular_velocity,
        config.start_epoch,
    );

    let initial_energy = orbital_energy(&state);
    let initial_momentum = orbital_angular_momentum(&state);

    let (kp, kd) = config.attitude_gains;
    let attitude_controller = GeometricAttitudeController::new(kp, kd, spacecraft.inertia_tensor());
    let (target_apsis, target_altitude) = config.maneuver_target;
    let guidance = ApsisTargeting::new(WGS84_A + target_altitude, target_apsis, 0.0);
    let mut fsm = SpacecraftFsm::default();

    let mut events = Vec::new();
    let mut emit = |event: MissionEvent, events: &mut Vec<MissionEvent>| {
        on_event(&event);
        events.push(event);
    };

    let steps = (config.duration / config.time_step).round() as usize;
    let mut maneuver_commanded = false;
    let mut last_rejection_time = f64::NEG_INFINITY;
    let mut records = 0;
    let mut step = 0;

    while step < steps {
        let time = step as f64 * config.time_step;
        state.mission_elapsed_time = time;
        state.epoch = config.start_epoch + Duration::from_seconds(time);

        let impact = state.ellipsoid_altitude() <= 0.0;

        if let Some(transition) = fsm.update(state.angular_velocity.norm(), time) {
            emit(MissionEvent::Transition(transition), &mut events);
        }

        if !maneuver_commanded && time >= config.maneuver_time {
            match fsm.command_maneuver(time) {
                Ok(transition) => {
                    maneuver_commanded = true;
                    emit(MissionEvent::ManeuverCommanded { time }, &mut events);
                    emit(MissionEvent::Transition(transition), &mut events);
                }
                Err(rejected) if time - last_rejection_time > 10.0 => {
                    last_rejection_time = time;
                    let reason = rejected.to_string();
                    emit(MissionEvent::ManeuverRejected { time, reason }, &mut events);
                }
                Err(_) => {}
            }
        }

        let mode = fsm.state();
        let torque = if mode.attitude_control_enabled() {
            attitude_controller.compute_control_torque(
                &state.position,
                &state.velocity,
                &state.quaternion,
                &state.angular_velocity,
            )
        } else {
            na::Vector3::zeros()
        };
        let thrust = if mode.thrust_enabled() {
            guidance.desired_force(&spacecraft, &state.position, &state.velocity, time)
        } else {
            na::Vector3::zeros()
        };

        if impact || step % config.telemetry_interval == 0 || thrust != na::Vector3::zeros() {
            let eop = eop_table
                .as_deref()
                .map(|table| table.at(state.epoch))
                .transpose()?
                .unwrap_or_default();
            let geodetic = itrs_to_geodetic(&gcrs_to_itrs(&state.position, &state.epoch, &eop));
            let energy_error = ((orbital_energy(&state) - initial_energy) / initial_energy).abs();
            let momentum_error = (orbital_angular_momentum(&state) - initial_momentum).norm()
                / initial_momentum.norm();

            sink(&TelemetryRecord {
                utc_time: state.epoch.to_string(),
                time,
                position_x: state.position.x / 1e3,
                position_y: state.position.y / 1e3,
                position_z: state.position.z / 1e3,
                velocity_x: state.velocity.x / 1e3,
                velocity_y: state.velocity.y / 1e3,
                velocity_z: state.velocity.z / 1e3,
                longitude: geodetic.longitude_deg,
                latitude: geodetic.latitude_deg,
                altitude: geodetic.altitude_m / 1e3,
                quaternion_w: state.quaternion.w,
                quaternion_x: state.quaternion.x,
                quaternion_y: state.quaternion.y,
                quaternion_z: state.quaternion.z,
                angular_velocity_x: state.angular_velocity.x,
                angular_velocity_y: state.angular_velocity.y,
                angular_velocity_z: state.angular_velocity.z,
                energy_error,
                angular_momentum_error: momentum_error,
                torque_x: torque.x,
                torque_y: torque.y,
                torque_z: torque.z,
                thrust_x: thrust.x,
                thrust_y: thrust.y,
                thrust_z: thrust.z,
                fsm_state: mode.to_string(),
                time_in_state: time - fsm.last_transition_time(),
            })?;
            records += 1;
        }

        if impact {
            emit(MissionEvent::GroundImpact { time }, &mut events);
            break;
        }

        let dynamics = SpacecraftDynamics::new(thrust, torque);
        state = rk4_step(&dynamics, &state, config.time_step);
        // RK4 does not preserve the unit-norm constraint; re-project after every step.
        state.quaternion = state.quaternion.normalize();
        step += 1;
    }

    Ok(MissionSummary {
        steps: step,
        records,
        final_time: step as f64 * config.time_step,
        events,
        eop_source,
    })
}

fn load_eop_table() -> (Option<Cow<'static, EopTable>>, EopSource) {
    if let Some(table) = EopTable::embedded() {
        return (Some(Cow::Borrowed(table)), EopSource::Embedded);
    }
    match EopTable::download() {
        Ok(table) => (Some(Cow::Owned(table)), EopSource::Downloaded),
        Err(_) => (None, EopSource::Defaults),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::orbital::Apsides;

    /// Positions/velocities in telemetry are in km and km/s.
    fn apsides_of(record: &TelemetryRecord) -> Apsides {
        let r = na::Vector3::new(record.position_x, record.position_y, record.position_z) * 1e3;
        let v = na::Vector3::new(record.velocity_x, record.velocity_y, record.velocity_z) * 1e3;
        Apsides::from_cartesian(&r, &v)
    }

    #[test]
    fn orbit_raise_burns_at_periapsis_and_reaches_target() {
        // Start shortly before periapsis so the test stays fast in debug builds.
        let base = MissionConfig::default();
        let config = MissionConfig {
            duration: 800.0,
            telemetry_interval: 1_000,
            initial_orbit: KeplerianElements {
                true_anomaly: 2.0 * std::f64::consts::PI - 0.6,
                ..base.initial_orbit
            },
            initial_angular_velocity: na::Vector3::new(0.02, 0.0, 0.0),
            maneuver_time: 100.0,
            ..base
        };

        let mut records = Vec::new();
        let summary = run(
            &config,
            |record| {
                records.push(record.clone());
                Ok(())
            },
            |_| {},
        )
        .unwrap();

        assert!(summary
            .events
            .iter()
            .any(|e| matches!(e, MissionEvent::ManeuverCommanded { .. })));
        let burns = records
            .iter()
            .filter(|r| (r.thrust_x, r.thrust_y, r.thrust_z) != (0.0, 0.0, 0.0))
            .count();
        assert!(burns > 0, "orbit-raise burn never fired");

        let final_apsides = apsides_of(records.last().unwrap());
        let target = WGS84_A + config.maneuver_target.1;
        assert!(
            (final_apsides.apoapsis - target).abs() <= ApsisTargeting::DEFAULT_TOLERANCE,
            "apoapsis {:.0} m, target {target:.0} m",
            final_apsides.apoapsis
        );
        assert!((final_apsides.periapsis - (WGS84_A + 300e3)).abs() < 1e3);
    }
}
