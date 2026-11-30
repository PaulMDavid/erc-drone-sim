//! CAD meshes on the drone, with the propellers spinning at the simulated rotor speeds.
//!
//! The CAD assembly frame is mm, x forward, y left, z up, origin centred between the motors.
//! `p_body = R_x(180 deg) * 0.001 * p_cad + t`, with `t` putting the CAD propeller-plane centre on
//! the physics datum (mean rotor position). Display only: the physics never reads the meshes.

use std::path::{Path, PathBuf};

use drone_physics::VehicleModel;
use nalgebra::Vector3;
use rerun::{Angle, Asset3D, Quaternion, RecordingStream, RotationAxisAngle, Transform3D};

use super::scene::f32x3;
use crate::stl;

/// Props are drawn at this fraction of their real speed: at 50 frames/s, 10 000 rpm would alias
/// (wagon-wheel effect), so 10 000 rpm shows as 100 rpm.
const DISPLAY_SPIN_RATIO: f64 = 0.01;

pub struct CadMeshes {
    pub dir: PathBuf,
    /// Height of the propeller plane in the CAD frame, mm.
    pub prop_plane_mm: f64,
}

/// One propeller mesh, tied to the rotor it sits on.
struct Prop {
    entity: String,
    rotor_index: usize,
    /// Spin axis position in the CAD frame (mm, z irrelevant).
    centre_cad: [f32; 3],
    /// Display angle about CAD +z (up).
    angle_rad: f64,
    /// +1: counter-clockwise seen from above in CAD (+z up) terms.
    direction: f64,
}

pub struct SpinningProps {
    props: Vec<Prop>,
}

/// Log all meshes; the propeller meshes (`P<digit>...stl`) get their own spinning transforms.
pub fn log(rec: &RecordingStream, model: &VehicleModel, cad: &CadMeshes) -> anyhow::Result<SpinningProps> {
    let rotor_count = model.rotors.len() as f64;
    let datum_body = model.rotors.iter().map(|r| r.position_body_m).sum::<Vector3<f64>>() / rotor_count;
    let offset = datum_body + Vector3::new(0.0, 0.0, cad.prop_plane_mm / 1000.0);
    let flip = Quaternion::from_xyzw([1.0, 0.0, 0.0, 0.0]);
    rec.log_static("world/drone/cad", &Transform3D::from_translation_rotation_scale(f32x3(offset), flip, 0.001))?;

    // Rotor hubs in CAD coordinates (inverse of the transform above, x/y only).
    let hubs_cad: Vec<Vector3<f64>> = model
        .rotors
        .iter()
        .map(|r| {
            let d = (r.position_body_m - offset) * 1000.0;
            Vector3::new(d.x, -d.y, 0.0)
        })
        .collect();

    let mut props = Vec::new();
    for path in stl_files(&cad.dir)? {
        let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("part").to_owned();
        let asset = Asset3D::from_file_path(&path)?.with_albedo_factor(part_color(&name));
        if !is_prop(&name) {
            rec.log_static(format!("world/drone/cad/{name}"), &asset)?;
            continue;
        }
        let c = stl::bbox_centre(&path)?;
        let (rotor_index, hub) = hubs_cad
            .iter()
            .enumerate()
            .min_by(|a, b| distance_xy(a.1, c).total_cmp(&distance_xy(b.1, c)))
            .expect("vehicle has rotors");
        let centre_cad = f32x3(*hub);
        let entity = format!("world/drone/cad/props/{name}");
        let back = centre_cad.map(|x| -x);
        rec.log_static(
            format!("{entity}/mesh"),
            &[&Transform3D::from_translation(back) as &dyn rerun::AsComponents, &asset],
        )?;
        props.push(Prop {
            entity,
            rotor_index,
            centre_cad,
            angle_rad: 0.0,
            // CW seen from above (spin_sign +1) is a negative rotation about CAD +z (up).
            direction: -model.rotors[rotor_index].spin_sign,
        });
    }
    Ok(SpinningProps { props })
}

impl SpinningProps {
    /// Advance each prop by its rotor speed (scaled for display) over `dt` and log its transform.
    pub fn update(&mut self, rec: &RecordingStream, rotor_speeds_radps: &[f64], dt: f64) -> anyhow::Result<()> {
        for p in &mut self.props {
            let omega = rotor_speeds_radps[p.rotor_index];
            p.angle_rad =
                (p.angle_rad + p.direction * omega * DISPLAY_SPIN_RATIO * dt).rem_euclid(std::f64::consts::TAU);
            #[allow(clippy::cast_possible_truncation)]
            let rotation = RotationAxisAngle::new([0.0, 0.0, 1.0], Angle::from_radians(p.angle_rad as f32));
            rec.log(p.entity.as_str(), &Transform3D::from_translation_rotation(p.centre_cad, rotation))?;
        }
        Ok(())
    }
}

fn stl_files(dir: &Path) -> anyhow::Result<Vec<PathBuf>> {
    let mut files: Vec<PathBuf> = std::fs::read_dir(dir)?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("stl")))
        .collect();
    anyhow::ensure!(!files.is_empty(), "no .stl files in {}", dir.display());
    files.sort();
    Ok(files)
}

/// Propeller meshes are named `P<digit>...` in the CAD export (e.g. `P1_CCW`).
fn is_prop(name: &str) -> bool {
    let mut chars = name.chars();
    chars.next() == Some('P') && chars.next().is_some_and(|c| c.is_ascii_digit())
}

fn distance_xy(a: &Vector3<f64>, b: [f64; 3]) -> f64 {
    (a.x - b[0]).hypot(a.y - b[1])
}

/// Rough part colours so the model reads well.
fn part_color(name: &str) -> rerun::Rgba32 {
    let (r, g, b) = match name {
        n if n.contains("Plate") || n.contains("Posts") || n.contains("Feet") => (45, 45, 50),
        n if is_prop(n) => (230, 230, 235),
        n if n.starts_with('M') && n.contains("bell") => (190, 40, 40),
        n if n.starts_with("Batt") => (40, 110, 200),
        n if n.starts_with("Ant") => (240, 200, 0),
        _ => (160, 160, 160),
    };
    rerun::Rgba32::from_rgb(r, g, b)
}
