//! Wind arrows on a grid around the drone, shown only where the wind is not negligible.
//!
//! Draws the spatially defined wind: mean profile (stronger with height) plus gusts.
//! Dryden turbulence is simulated only at the drone, so it appears only in the arrow at the drone,
//! never on the grid.

use drone_wind::WindField;
use nalgebra::Vector3;
use rerun::{Arrows3D, Clear, RecordingStream};

use super::scene::{f32x3, lerp_rgb};

pub const ENTITY: &str = "world/wind_field";
/// Arrows below this speed are hidden.
const NEGLIGIBLE_MPS: f64 = 0.3;
const GRID_STEP_M: f64 = 4.0;
/// Grid points on each side of the drone, horizontally.
const GRID_HALF_COUNT: i32 = 3;
const HEIGHTS_M: [f64; 6] = [0.5, 1.0, 2.0, 5.0, 10.0, 20.0];
const ARROW_M_PER_MPS: f64 = 0.3;
/// Speed at which the arrow colour is fully red.
const COLOUR_FULL_MPS: f64 = 10.0;

/// Log the field around `centre_ned` (grid snapped to world coordinates so arrows don't slide).
pub fn log(rec: &RecordingStream, wind: &WindField, time_s: f64, centre_ned: Vector3<f64>) -> anyhow::Result<()> {
    let snap = |x: f64| (x / GRID_STEP_M).round() * GRID_STEP_M;
    let (cn, ce) = (snap(centre_ned.x), snap(centre_ned.y));
    let mut origins = Vec::new();
    let mut vectors = Vec::new();
    let mut colors = Vec::new();
    for h in HEIGHTS_M {
        for i in -GRID_HALF_COUNT..=GRID_HALF_COUNT {
            for j in -GRID_HALF_COUNT..=GRID_HALF_COUNT {
                let p = Vector3::new(cn + f64::from(i) * GRID_STEP_M, ce + f64::from(j) * GRID_STEP_M, -h);
                let v = wind.steady_at(time_s, p);
                if v.norm() < NEGLIGIBLE_MPS {
                    continue;
                }
                origins.push(f32x3(p));
                vectors.push(f32x3(v * ARROW_M_PER_MPS));
                colors.push(lerp_rgb((60, 160, 255), (255, 60, 60), (v.norm() / COLOUR_FULL_MPS).min(1.0)));
            }
        }
    }
    if origins.is_empty() {
        rec.log(ENTITY, &Clear::flat())?;
    } else {
        rec.log(ENTITY, &Arrows3D::from_vectors(vectors).with_origins(origins).with_colors(colors))?;
    }
    Ok(())
}
