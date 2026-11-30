//! Vehicle description as written in `config/<vehicle>.toml`.
//!
//! Frames: body is FRD (x forward, y right, z down). Positions are given from a fixed
//! **datum** on the airframe (centre of the four motor axes, in the propeller plane) so that
//! measuring the centre of gravity later does not change the rotor entries.

use serde::Deserialize;

use crate::Param;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleConfig {
    pub name: String,
    pub environment: EnvironmentConfig,
    pub airframe: AirframeConfig,
    pub propeller: PropellerConfig,
    pub motor: MotorConfig,
    pub battery: BatteryConfig,
    pub ground_effect: GroundEffectConfig,
    pub rotors: Vec<RotorConfig>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnvironmentConfig {
    pub gravity_mps2: Param<f64>,
    pub air_density_kgpm3: Param<f64>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AirframeConfig {
    /// Ready-to-fly mass including battery and payload.
    pub mass_kg: Param<f64>,
    /// Centre of gravity relative to the datum, FRD.
    pub cog_from_datum_m: Param<[f64; 3]>,
    /// Principal moments of inertia about the CoG, body axes: [Ixx, Iyy, Izz].
    pub inertia_diag_kgm2: Param<[f64; 3]>,
    /// Products of inertia about the CoG: [Ixy, Ixz, Iyz].
    pub inertia_products_kgm2: Param<[f64; 3]>,
    /// Drag area Cd*A per body axis [x, y, z], props excluded.
    pub drag_area_m2: Param<[f64; 3]>,
    /// Height of the datum above flat ground when the drone stands on its feet.
    pub datum_height_on_ground_m: Param<f64>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PropellerConfig {
    pub diameter_m: Param<f64>,
    /// Geometric pitch (advance per revolution) at 75 % radius.
    pub pitch_m: Param<f64>,
    pub blade_count: Param<u32>,
    /// Mean blade chord (chord at 75 % radius is a good proxy).
    pub chord_m: Param<f64>,
    /// Blade section lift-curve slope.
    pub lift_slope_per_rad: Param<f64>,
    /// Blade section profile drag coefficient.
    pub profile_drag_coeff: Param<f64>,
    /// Inertia of everything that spins: prop + motor bell + shaft + nut.
    pub spinning_inertia_kgm2: Param<f64>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotorConfig {
    pub kv_rpm_per_volt: Param<f64>,
    /// Resistance in the DC-equivalent model V = I*R + w/Kv: line-to-line winding resistance
    /// (measured across any two motor wires) plus ESC on-resistance if known.
    pub resistance_ohm: Param<f64>,
    pub no_load_current_a: Param<f64>,
    /// Current limit the ESC enforces per motor.
    pub current_limit_a: Param<f64>,
    /// Damped light / active braking enabled in the ESC firmware (allows negative current).
    pub active_braking: Param<bool>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BatteryConfig {
    pub cells_in_series: Param<u32>,
    pub capacity_ah: Param<f64>,
    /// DC internal resistance of one cell (series pack: multiplied by cell count).
    pub cell_resistance_ohm: Param<f64>,
    /// Open-circuit voltage of one cell versus state of charge, as `[[soc, volts], ...]`, soc 0..1 ascending.
    pub cell_ocv_curve: Param<Vec<[f64; 2]>>,
    /// Pack wiring + connector resistance.
    pub wiring_resistance_ohm: Param<f64>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroundEffectConfig {
    pub model: Param<GroundEffectModel>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GroundEffectModel {
    #[default]
    None,
    CheesemanBennett,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotorConfig {
    /// Human label, e.g. "front-right".
    pub label: String,
    /// ArduPilot servo output (1-based) driving this motor.
    pub ardupilot_output: usize,
    /// Rotor hub (in the propeller plane) relative to the datum, FRD.
    pub position_from_datum_m: Param<[f64; 3]>,
    /// Rotation seen from above.
    pub spin: Param<Spin>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Spin {
    /// Clockwise seen from above: angular velocity along body +z (down).
    #[default]
    Cw,
    /// Counter-clockwise seen from above: angular velocity along body -z.
    Ccw,
}

impl Spin {
    /// +1 for CW (spin vector along +z body), -1 for CCW.
    pub fn sign(self) -> f64 {
        match self {
            Spin::Cw => 1.0,
            Spin::Ccw => -1.0,
        }
    }
}
