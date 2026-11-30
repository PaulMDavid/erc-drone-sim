//! Steady wind with a logarithmic atmospheric boundary-layer profile:
//! `u(h) = u_ref * ln(h / z0) / ln(h_ref / z0)` for `h > z0`, zero below.

use drone_params::MeanWindConfig;

use crate::Vec3;

#[derive(Debug, Clone, Copy)]
pub struct MeanWind {
    speed_at_reference_mps: f64,
    reference_height_m: f64,
    roughness_length_m: f64,
    /// Unit vector the wind blows towards, NED.
    downwind_ned: Vec3,
}

impl MeanWind {
    pub fn new(cfg: &MeanWindConfig) -> Self {
        let from = cfg.from_direction_deg.to_radians();
        Self {
            speed_at_reference_mps: cfg.speed_mps,
            reference_height_m: cfg.reference_height_m,
            roughness_length_m: cfg.roughness_length_m,
            downwind_ned: -Vec3::new(from.cos(), from.sin(), 0.0),
        }
    }

    pub fn speed_at(&self, height_m: f64) -> f64 {
        let z0 = self.roughness_length_m;
        if height_m <= z0 {
            return 0.0;
        }
        self.speed_at_reference_mps * (height_m / z0).ln() / (self.reference_height_m / z0).ln()
    }

    pub fn velocity_ned(&self, height_m: f64) -> Vec3 {
        self.speed_at(height_m) * self.downwind_ned
    }

    pub fn downwind_ned(&self) -> Vec3 {
        self.downwind_ned
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wind() -> MeanWind {
        MeanWind::new(&MeanWindConfig {
            speed_mps: 5.0,
            from_direction_deg: 270.0,
            reference_height_m: 10.0,
            roughness_length_m: 0.03,
        })
    }

    #[test]
    fn west_wind_blows_east() {
        let v = wind().velocity_ned(10.0);
        assert!((v.y - 5.0).abs() < 1e-9 && v.x.abs() < 1e-9);
    }

    #[test]
    fn weaker_near_ground() {
        assert!(wind().speed_at(1.0) < wind().speed_at(10.0));
        assert!(wind().speed_at(0.01).abs() < f64::EPSILON);
    }
}
