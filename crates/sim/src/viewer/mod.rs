//! Live 3D view in the rerun.io viewer (feature `viewer`).
//!
//! World is NED, which rerun shows directly as FRD view coordinates (x north, y east, z down).
//!
//! | entity | shows |
//! |---|---|
//! | `world/drone/cad` | CAD meshes, propellers spinning (slowed down for display) |
//! | `world/drone/thrust` | thrust per rotor, green in free air, magenta in ground effect |
//! | `world/drone/downwash` | air pushed through each disc (induced velocity) |
//! | `world/wind_at_drone` | total wind at the drone incl. turbulence |
//! | `world/wind_field` | mean wind + gusts on a grid, only where > 0.3 m/s (toggle with the eye icon) |
//! | `world/trail` | flight path |
//! | `plots/...` | altitude, speed, wind, battery, rotor rpm, ground-effect factor, induced velocity |

mod cad;
mod scene;
mod wind_field;

use std::f64::consts::TAU;

use drone_physics::{Vehicle, VehicleModel};
use drone_wind::WindField;
use nalgebra::Vector3;
use rerun::{Arrows3D, Color, LineStrips3D, Quaternion, RecordingStream, Scalars, Transform3D, ViewCoordinates};

pub use cad::CadMeshes;
use scene::f32x3;

/// Log at 50 Hz of simulated time; the physics runs much faster.
const LOG_PERIOD_S: f64 = 0.02;
/// Re-send the trail and the wind field every this many logs (5 Hz).
const SLOW_EVERY: usize = 10;
const TRAIL_MAX_POINTS: usize = 20_000;
const WIND_AT_DRONE_M_PER_MPS: f64 = 0.2;

pub struct Viewer {
    rec: RecordingStream,
    next_log_s: f64,
    last_log_s: f64,
    logs: usize,
    trail: Vec<[f32; 3]>,
    props: Option<cad::SpinningProps>,
}

impl Viewer {
    /// Start a `rerun` viewer process (binary on PATH) and log the static scene.
    pub fn spawn(model: &VehicleModel, cad: Option<&CadMeshes>) -> anyhow::Result<Self> {
        let rec = rerun::RecordingStreamBuilder::new("erc-drone-sim").spawn()?;
        rec.log_static("world", &ViewCoordinates::FRD())?;
        rec.log_static("world/ground", &scene::ground_grid())?;
        scene::log_airframe(&rec, model)?;
        let props = cad.map(|c| cad::log(&rec, model, c)).transpose()?;
        Ok(Self { rec, next_log_s: 0.0, last_log_s: 0.0, logs: 0, trail: Vec::new(), props })
    }

    pub fn log(&mut self, vehicle: &Vehicle, wind_at_drone: Vector3<f64>, wind: &WindField) -> anyhow::Result<()> {
        if vehicle.time_s < self.next_log_s {
            return Ok(());
        }
        let dt = vehicle.time_s - self.last_log_s;
        self.last_log_s = vehicle.time_s;
        self.next_log_s = vehicle.time_s + LOG_PERIOD_S;
        self.logs += 1;

        let rec = &self.rec;
        let s = &vehicle.state;
        let rotors = &vehicle.model.rotors;
        let loads = &vehicle.last.rotor_loads;
        rec.set_duration_secs("sim_time", vehicle.time_s);

        let q = s.attitude.quaternion();
        #[allow(clippy::cast_possible_truncation)]
        let rotation = Quaternion::from_xyzw([q.i as f32, q.j as f32, q.k as f32, q.w as f32]);
        rec.log("world/drone", &Transform3D::from_translation_rotation(f32x3(s.position_ned_m), rotation))?;

        if let Some(props) = &mut self.props {
            props.update(rec, &s.rotor_speeds_radps, dt)?;
        }
        if loads.len() == rotors.len() {
            rec.log("world/drone/thrust", &scene::thrust_arrows(rotors, loads))?;
            rec.log("world/drone/downwash", &scene::downwash_arrows(rotors, loads, vehicle.model.propeller.radius_m))?;
        }
        rec.log(
            "world/wind_at_drone",
            &Arrows3D::from_vectors([f32x3(wind_at_drone * WIND_AT_DRONE_M_PER_MPS)])
                .with_origins([f32x3(s.position_ned_m)])
                .with_colors([Color::from_rgb(200, 200, 200)]),
        )?;

        if self.trail.len() < TRAIL_MAX_POINTS {
            self.trail.push(f32x3(s.position_ned_m));
        }
        if self.logs.is_multiple_of(SLOW_EVERY) {
            rec.log(
                "world/trail",
                &LineStrips3D::new([self.trail.clone()]).with_colors([Color::from_rgb(255, 220, 0)]),
            )?;
            wind_field::log(rec, wind, vehicle.time_s, s.position_ned_m)?;
        }

        let power = &vehicle.last.power;
        rec.log("plots/altitude_m", &Scalars::single(-s.position_ned_m.z))?;
        rec.log("plots/speed_mps", &Scalars::single(s.velocity_ned_mps.norm()))?;
        rec.log("plots/wind_mps", &Scalars::single(wind_at_drone.norm()))?;
        rec.log("plots/battery/voltage_v", &Scalars::single(power.bus_voltage_v))?;
        rec.log("plots/battery/current_a", &Scalars::single(power.battery_current_a))?;
        for ((mount, omega), load) in rotors.iter().zip(&s.rotor_speeds_radps).zip(loads) {
            rec.log(format!("plots/rotor_rpm/{}", mount.label), &Scalars::single(omega * 60.0 / TAU))?;
            rec.log(format!("plots/ground_effect/{}", mount.label), &Scalars::single(load.ground_effect_factor))?;
            rec.log(format!("plots/downwash_mps/{}", mount.label), &Scalars::single(load.induced_velocity_mps))?;
        }
        Ok(())
    }
}
