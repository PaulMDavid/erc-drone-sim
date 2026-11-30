//! Scenario: the conditions a flight is simulated in (wind, run settings).
//!
//! These are choices of the person running the sim, not properties of the drone,
//! so they are plain values without a source.

use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScenarioConfig {
    pub name: String,
    #[serde(default)]
    pub run: RunConfig,
    #[serde(default)]
    pub wind: WindConfig,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunConfig {
    /// Largest physics step; each ArduPilot frame is split into sub-steps no longer than this.
    pub max_step_s: f64,
}

impl Default for RunConfig {
    fn default() -> Self {
        Self { max_step_s: 0.001 }
    }
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WindConfig {
    pub mean: Option<MeanWindConfig>,
    pub turbulence: Option<TurbulenceConfig>,
    #[serde(default)]
    pub gusts: Vec<GustConfig>,
}

/// Steady wind with a logarithmic boundary-layer profile.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MeanWindConfig {
    /// Speed at `reference_height_m`.
    pub speed_mps: f64,
    /// Meteorological convention: direction the wind blows FROM, degrees clockwise from north.
    pub from_direction_deg: f64,
    pub reference_height_m: f64,
    /// Aerodynamic roughness length z0 (e.g. 0.03 m open flat land, 0.1 m farmland, 0.5+ m suburbs).
    pub roughness_length_m: f64,
}

/// Dryden turbulence, MIL-F-8785C low-altitude form. Intensity follows from the mean wind at 20 ft.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurbulenceConfig {
    pub seed: u64,
    /// Numerical guard: advection speed used when the drone hovers in calm air (Taylor's frozen
    /// turbulence needs a non-zero speed).
    #[serde(default = "default_min_advection")]
    pub min_advection_speed_mps: f64,
}

fn default_min_advection() -> f64 {
    0.5
}

/// Discrete "1 - cosine" gust.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GustConfig {
    pub start_s: f64,
    pub duration_s: f64,
    /// Peak gust velocity, NED.
    pub peak_ned_mps: [f64; 3],
}
