//! Static scene pieces and per-frame vehicle overlays: ground, airframe sketch, thrust, downwash.

use std::f64::consts::TAU;

use drone_physics::rotor::RotorLoads;
use drone_physics::{RotorMount, VehicleModel};
use nalgebra::Vector3;
use rerun::{Arrows3D, Color, LineStrips3D, RecordingStream};

const GROUND_HALF_SIZE_M: i32 = 20;
const CW_RGB: (u8, u8, u8) = (255, 140, 0);
const CCW_RGB: (u8, u8, u8) = (40, 140, 255);
/// Thrust arrow length per newton.
const THRUST_ARROW_M_PER_N: f64 = 0.02;
/// Downwash arrow length per m/s of induced velocity.
const DOWNWASH_ARROW_M_PER_MPS: f64 = 0.04;
/// Downwash arrows per rotor: hub plus four at this fraction of the radius.
const DOWNWASH_RING_FRACTION: f64 = 0.6;
/// Cheeseman-Bennett factor at which the thrust colour is fully "in ground effect".
const GROUND_EFFECT_FULL_COLOUR: f64 = 1.33;

#[allow(clippy::cast_possible_truncation)] // f64 -> f32 for display only
pub fn f32x3(v: Vector3<f64>) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

/// 1 m grid on the ground plane (z = 0).
pub fn ground_grid() -> LineStrips3D {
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

/// Arms from the CoG to each hub, and a disc outline per rotor coloured by spin direction.
pub fn log_airframe(rec: &RecordingStream, model: &VehicleModel) -> anyhow::Result<()> {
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

/// Thrust per rotor, coloured green (free air) to magenta (strong ground effect).
pub fn thrust_arrows(rotors: &[RotorMount], loads: &[RotorLoads]) -> Arrows3D {
    let vectors = loads.iter().map(|l| f32x3(Vector3::new(0.0, 0.0, -l.thrust_n * THRUST_ARROW_M_PER_N)));
    let colors = loads.iter().map(|l| {
        let t = ((l.ground_effect_factor - 1.0) / (GROUND_EFFECT_FULL_COLOUR - 1.0)).clamp(0.0, 1.0);
        lerp_rgb((80, 220, 80), (230, 60, 200), t)
    });
    Arrows3D::from_vectors(vectors).with_origins(rotors.iter().map(|r| f32x3(r.position_body_m))).with_colors(colors)
}

/// Air pushed through each disc: arrows along body +z with length from the induced velocity.
pub fn downwash_arrows(rotors: &[RotorMount], loads: &[RotorLoads], radius_m: f64) -> Arrows3D {
    let ring = DOWNWASH_RING_FRACTION * radius_m;
    let offsets =
        [Vector3::zeros(), Vector3::x() * ring, -Vector3::x() * ring, Vector3::y() * ring, -Vector3::y() * ring];
    let (origins, vectors): (Vec<_>, Vec<_>) = rotors
        .iter()
        .zip(loads)
        .flat_map(|(r, l)| {
            let v = Vector3::new(0.0, 0.0, l.induced_velocity_mps * DOWNWASH_ARROW_M_PER_MPS);
            offsets.iter().map(move |o| (f32x3(r.position_body_m + o), f32x3(v)))
        })
        .unzip();
    Arrows3D::from_vectors(vectors)
        .with_origins(origins)
        .with_colors([Color::from_unmultiplied_rgba(120, 200, 255, 170)])
}

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // channels stay in 0..=255
pub fn lerp_rgb(a: (u8, u8, u8), b: (u8, u8, u8), t: f64) -> Color {
    let mix = |x: u8, y: u8| (f64::from(x) + (f64::from(y) - f64::from(x)) * t).round() as u8;
    Color::from_rgb(mix(a.0, b.0), mix(a.1, b.1), mix(a.2, b.2))
}
