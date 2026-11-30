//! Stand-in when built without the `viewer` feature: asking for the viewer is an error.

use drone_physics::{Vehicle, VehicleModel};
use drone_wind::WindField;
use std::path::PathBuf;

use nalgebra::Vector3;

#[expect(dead_code, reason = "only the real viewer reads the meshes")]
pub struct CadMeshes {
    pub dir: PathBuf,
    pub prop_plane_mm: f64,
}

pub enum Viewer {}

impl Viewer {
    pub fn spawn(_model: &VehicleModel, _cad: Option<&CadMeshes>) -> anyhow::Result<Self> {
        anyhow::bail!("built without the viewer: rebuild with `--features viewer`")
    }

    pub fn log(&mut self, _vehicle: &Vehicle, _wind_at_drone: Vector3<f64>, _wind: &WindField) -> anyhow::Result<()> {
        match *self {}
    }
}
