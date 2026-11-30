//! Live 3D view in the rerun.io viewer (feature `viewer`).
//!
//! World is NED, which rerun shows directly as FRD view coordinates (x north, y east, z down).
//! Logged: drone pose with the CAD meshes (optional), arms, rotor discs (orange CW, blue CCW) and thrust arrows,
//! flight trail, wind arrow, and time plots of altitude, battery and rotor speeds.

use std::f64::consts::TAU;
use std::path::{Path, PathBuf};

use drone_physics::{Vehicle, VehicleModel};
use nalgebra::Vector3;
use rerun::{
    Arrows3D, Asset3D, Color, LineStrips3D, Quaternion, RecordingStream, Scalars, Transform3D, ViewCoordinates,
};

/// Log at 50 Hz of simulated time; the physics runs much faster.
const LOG_PERIOD_S: f64 = 0.02;
/// Re-send the whole trail every this many logs.
const TRAIL_EVERY: usize = 10;
const TRAIL_MAX_POINTS: usize = 20_000;
/// Thrust arrow length per newton.
const THRUST_ARROW_M_PER_N: f32 = 0.02;
const CW_RGB: (u8, u8, u8) = (255, 140, 0);
const CCW_RGB: (u8, u8, u8) = (40, 140, 255);
const GROUND_HALF_SIZE_M: i32 = 20;

/// CAD meshes for display: STL files in the CAD assembly frame (mm, x forward, y left, z up,
/// origin centred between the motors). Display only; physics never reads them.
pub struct CadMeshes {
    pub dir: PathBuf,
    /// Height of the propeller plane in the CAD frame, mm (the physics datum height).
    pub prop_plane_mm: f64,
}

pub struct Viewer {
    rec: RecordingStream,
    next_log_s: f64,
    logs: usize,
    trail: Vec<[f32; 3]>,
}

#[allow(clippy::cast_possible_truncation)] // f64 -> f32 for display only
fn f32x3(v: Vector3<f64>) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

impl Viewer {
    /// Start a `rerun` viewer process (binary on PATH) and log the static scene.
    pub fn spawn(model: &VehicleModel, cad: Option<&CadMeshes>) -> anyhow::Result<Self> {
        let rec = rerun::RecordingStreamBuilder::new("erc-drone-sim").spawn()?;
        rec.log_static("world", &ViewCoordinates::FRD())?;
        rec.log_static("world/ground", &ground_grid())?;
        log_airframe(&rec, model)?;
        if let Some(cad) = cad {
            log_cad(&rec, model, cad)?;
        }
        Ok(Self { rec, next_log_s: 0.0, logs: 0, trail: Vec::new() })
    }

    pub fn log(&mut self, vehicle: &Vehicle, wind_ned: Vector3<f64>) -> anyhow::Result<()> {
        if vehicle.time_s < self.next_log_s {
            return Ok(());
        }
        self.next_log_s = vehicle.time_s + LOG_PERIOD_S;
        self.logs += 1;

        let rec = &self.rec;
        let s = &vehicle.state;
        rec.set_duration_secs("sim_time", vehicle.time_s);

        let q = s.attitude.quaternion();
        #[allow(clippy::cast_possible_truncation)]
        let rotation = Quaternion::from_xyzw([q.i as f32, q.j as f32, q.k as f32, q.w as f32]);
        rec.log("world/drone", &Transform3D::from_translation_rotation(f32x3(s.position_ned_m), rotation))?;

        let rotors = &vehicle.model.rotors;
        #[allow(clippy::cast_possible_truncation)]
        let thrust: Vec<[f32; 3]> =
            vehicle.last.rotor_loads.iter().map(|l| [0.0, 0.0, -(l.thrust_n as f32) * THRUST_ARROW_M_PER_N]).collect();
        if thrust.len() == rotors.len() {
            rec.log(
                "world/drone/thrust",
                &Arrows3D::from_vectors(thrust)
                    .with_origins(rotors.iter().map(|r| f32x3(r.position_body_m)))
                    .with_colors([Color::from_rgb(80, 220, 80)]),
            )?;
        }

        rec.log(
            "world/wind",
            &Arrows3D::from_vectors([f32x3(wind_ned * 0.2)])
                .with_origins([f32x3(s.position_ned_m)])
                .with_colors([Color::from_rgb(200, 200, 200)]),
        )?;

        if self.trail.len() < TRAIL_MAX_POINTS {
            self.trail.push(f32x3(s.position_ned_m));
        }
        if self.logs.is_multiple_of(TRAIL_EVERY) {
            rec.log(
                "world/trail",
                &LineStrips3D::new([self.trail.clone()]).with_colors([Color::from_rgb(255, 220, 0)]),
            )?;
        }

        let power = &vehicle.last.power;
        rec.log("plots/altitude_m", &Scalars::single(-s.position_ned_m.z))?;
        rec.log("plots/speed_mps", &Scalars::single(s.velocity_ned_mps.norm()))?;
        rec.log("plots/wind_mps", &Scalars::single(wind_ned.norm()))?;
        rec.log("plots/battery/voltage_v", &Scalars::single(power.bus_voltage_v))?;
        rec.log("plots/battery/current_a", &Scalars::single(power.battery_current_a))?;
        for (mount, omega) in rotors.iter().zip(&s.rotor_speeds_radps) {
            rec.log(format!("plots/rotor_rpm/{}", mount.label), &Scalars::single(omega * 60.0 / TAU))?;
        }
        Ok(())
    }
}

/// Arms from the CoG to each hub, and a disc per rotor coloured by spin direction.
fn log_airframe(rec: &RecordingStream, model: &VehicleModel) -> anyhow::Result<()> {
    let arms: Vec<Vec<[f32; 3]>> = model.rotors.iter().map(|r| vec![[0.0; 3], f32x3(r.position_body_m)]).collect();
    rec.log_static("world/drone/arms", &LineStrips3D::new(arms).with_colors([Color::from_rgb(220, 220, 220)]))?;

    let radius = model.propeller.radius_m;
    let discs: Vec<Vec<[f32; 3]>> = model
        .rotors
        .iter()
        .map(|r| {
            (0..=32)
                .map(|i| {
                    let a = TAU * f64::from(i) / 32.0;
                    f32x3(r.position_body_m + radius * Vector3::new(a.cos(), a.sin(), 0.0))
                })
                .collect()
        })
        .collect();
    let colors = model.rotors.iter().map(|r| {
        let (red, green, blue) = if r.spin_sign > 0.0 { CW_RGB } else { CCW_RGB };
        Color::from_rgb(red, green, blue)
    });
    rec.log_static("world/drone/rotors", &LineStrips3D::new(discs).with_colors(colors))?;
    Ok(())
}

/// Place the CAD meshes in the body frame (FRD, origin at the CoG).
///
/// `p_body = R_x(180 deg) * 0.001 * p_cad + t`, where `t` puts the CAD propeller-plane centre on the
/// physics datum (mean rotor position).
fn log_cad(rec: &RecordingStream, model: &VehicleModel, cad: &CadMeshes) -> anyhow::Result<()> {
    let rotor_count = model.rotors.len() as f64;
    let datum_body = model.rotors.iter().map(|r| r.position_body_m).sum::<Vector3<f64>>() / rotor_count;
    let offset = datum_body + Vector3::new(0.0, 0.0, cad.prop_plane_mm / 1000.0);
    let flip = Quaternion::from_xyzw([1.0, 0.0, 0.0, 0.0]);
    rec.log_static("world/drone/cad", &Transform3D::from_translation_rotation_scale(f32x3(offset), flip, 0.001))?;

    let mut stls: Vec<PathBuf> = std::fs::read_dir(&cad.dir)?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("stl")))
        .collect();
    anyhow::ensure!(!stls.is_empty(), "no .stl files in {}", cad.dir.display());
    stls.sort();
    for path in &stls {
        let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("part");
        rec.log_static(
            format!("world/drone/cad/{name}"),
            &Asset3D::from_file_path(path)?.with_albedo_factor(part_color(path)),
        )?;
    }
    Ok(())
}

/// Rough part colours so the model reads well: carbon dark, props by group, the rest light.
fn part_color(path: &Path) -> rerun::Rgba32 {
    let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or_default();
    let (r, g, b) = match name {
        n if n.contains("Plate") || n.contains("Posts") || n.contains("Feet") => (45, 45, 50),
        n if n.starts_with('P') && n.contains("CW") => (230, 230, 235),
        n if n.starts_with('M') && n.contains("bell") => (190, 40, 40),
        n if n.starts_with("Batt") => (40, 110, 200),
        n if n.starts_with("Ant") => (240, 200, 0),
        _ => (160, 160, 160),
    };
    rerun::Rgba32::from_rgb(r, g, b)
}

/// 1 m grid on the ground plane (z = 0).
fn ground_grid() -> LineStrips3D {
    let n = GROUND_HALF_SIZE_M;
    #[allow(clippy::cast_precision_loss)]
    let (lo, hi) = (-n as f32, n as f32);
    #[allow(clippy::cast_precision_loss)]
    let lines = (-n..=n).flat_map(|i| {
        let c = i as f32;
        [vec![[c, lo, 0.0], [c, hi, 0.0]], vec![[lo, c, 0.0], [hi, c, 0.0]]]
    });
    LineStrips3D::new(lines).with_colors([Color::from_rgb(70, 70, 70)])
}
