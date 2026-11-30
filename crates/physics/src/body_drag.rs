//! Parasitic drag of the airframe (everything except the rotors).
//!
//! Quadratic drag per body axis: `F_i = -0.5 * rho * |v| * CdA_i * v_i`, with `v` the body's
//! velocity relative to the air. Rotor drag (H-force) is handled in the rotor model.

use crate::frames::Vec3;

#[derive(Debug, Clone, Copy)]
pub struct BodyDrag {
    /// Drag area Cd*A along body x, y, z.
    pub drag_area_m2: Vec3,
}

impl BodyDrag {
    pub fn force_body(&self, v_air_body: Vec3, rho: f64) -> Vec3 {
        -0.5 * rho * v_air_body.norm() * self.drag_area_m2.component_mul(&v_air_body)
    }
}
