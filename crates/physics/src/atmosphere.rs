//! Air and gravity.

/// Constant over the flight volume (a drone flight spans a few tens of metres of altitude).
#[derive(Debug, Clone, Copy)]
pub struct Atmosphere {
    pub air_density_kgpm3: f64,
    pub gravity_mps2: f64,
}
