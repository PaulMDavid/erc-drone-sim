//! Wind at the vehicle = mean wind (log-law) + Dryden turbulence + discrete gusts.
//!
//! The field is sampled at one point (the CoG). Spatial variation across the rotors and
//! rotor-wash interaction with the ground are not modelled.

pub mod dryden;
pub mod gust;
pub mod mean;

use drone_params::WindConfig;

pub use dryden::Dryden;
pub use gust::Gust;
pub use mean::MeanWind;

pub type Vec3 = nalgebra::Vector3<f64>;

#[derive(Debug, Clone)]
pub struct WindField {
    mean: Option<MeanWind>,
    turbulence: Option<Dryden>,
    gusts: Vec<Gust>,
}

impl WindField {
    pub fn calm() -> Self {
        Self { mean: None, turbulence: None, gusts: Vec::new() }
    }

    pub fn new(cfg: &WindConfig) -> Self {
        Self {
            mean: cfg.mean.as_ref().map(MeanWind::new),
            turbulence: cfg.turbulence.as_ref().map(|t| Dryden::new(t.seed, t.min_advection_speed_mps)),
            gusts: cfg.gusts.iter().map(Gust::new).collect(),
        }
    }

    /// The spatially defined part of the wind (mean profile + gusts) at any point, NED.
    /// Turbulence is excluded: it is only simulated at the vehicle.
    pub fn steady_at(&self, time_s: f64, position_ned_m: Vec3) -> Vec3 {
        let mean = self.mean.map_or_else(Vec3::zeros, |m| m.velocity_ned(-position_ned_m.z));
        mean + self.gusts.iter().map(|g| g.velocity_ned(time_s)).sum::<Vec3>()
    }

    /// Advance by `dt` and return the air velocity at the vehicle, NED.
    pub fn step(&mut self, dt: f64, time_s: f64, position_ned_m: Vec3, vehicle_velocity_ned_mps: Vec3) -> Vec3 {
        let height = -position_ned_m.z;
        let mean = self.mean.map_or_else(Vec3::zeros, |m| m.velocity_ned(height));

        let turbulence = match (&mut self.turbulence, &self.mean) {
            (Some(dryden), Some(m)) => dryden.step(
                dt,
                height,
                m.speed_at(dryden::w20_height_m()),
                m.downwind_ned(),
                (vehicle_velocity_ned_mps - mean).norm(),
            ),
            _ => Vec3::zeros(), // Dryden intensity scales with the mean wind: none without it.
        };

        let gusts: Vec3 = self.gusts.iter().map(|g| g.velocity_ned(time_s)).sum();
        mean + turbulence + gusts
    }
}
