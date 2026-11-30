//! Configuration for the drone simulator.
//!
//! The rule of this crate: a physical value is either **known with a source** or an explicit
//! **TODO**. Nothing is defaulted silently. [`Resolver`] reads parameters and reports every
//! open TODO at once.

mod param;
mod scenario;
mod vehicle;

use std::path::Path;

pub use param::{Entry, MissingParams, Param, Resolver, Status};
pub use scenario::{GustConfig, MeanWindConfig, RunConfig, ScenarioConfig, TurbulenceConfig, WindConfig};
pub use vehicle::{
    AirframeConfig, BatteryConfig, EnvironmentConfig, GroundEffectConfig, GroundEffectModel, MotorConfig,
    PropellerConfig, RotorConfig, Spin, VehicleConfig,
};

#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    #[error("cannot read {path}: {source}")]
    Io { path: String, source: std::io::Error },
    #[error("cannot parse {path}: {source}")]
    Parse { path: String, source: toml::de::Error },
}

pub fn load_vehicle(path: &Path) -> Result<VehicleConfig, LoadError> {
    load(path)
}

pub fn load_scenario(path: &Path) -> Result<ScenarioConfig, LoadError> {
    load(path)
}

fn load<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T, LoadError> {
    let shown = path.display().to_string();
    let text = std::fs::read_to_string(path).map_err(|source| LoadError::Io { path: shown.clone(), source })?;
    toml::from_str(&text).map_err(|source| LoadError::Parse { path: shown, source })
}
