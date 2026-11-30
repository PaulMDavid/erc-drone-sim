//! Mass and inertia of the whole vehicle about its centre of gravity.

use crate::frames::{Mat3, Vec3};

#[derive(Debug, Clone, Copy)]
pub struct MassProperties {
    pub mass_kg: f64,
    pub inertia_kgm2: Mat3,
    pub inertia_inv: Mat3,
}

impl MassProperties {
    /// Products of inertia use the positive-integral convention `Ixy = integral(x*y dm)`,
    /// so the tensor holds `-Ixy` off the diagonal. Returns `None` if the tensor is singular.
    pub fn new(mass_kg: f64, diag: Vec3, products_xy_xz_yz: Vec3) -> Option<Self> {
        let [ixy, ixz, iyz] = [products_xy_xz_yz.x, products_xy_xz_yz.y, products_xy_xz_yz.z];
        let inertia = Mat3::new(diag.x, -ixy, -ixz, -ixy, diag.y, -iyz, -ixz, -iyz, diag.z);
        let inertia_inv = inertia.try_inverse()?;
        Some(Self { mass_kg, inertia_kgm2: inertia, inertia_inv })
    }
}
