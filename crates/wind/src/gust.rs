//! Discrete "1 - cosine" gust: `v(t) = peak/2 * (1 - cos(2 pi (t - t0) / d))` for `t0 <= t <= t0 + d`.

use std::f64::consts::PI;

use drone_params::GustConfig;

use crate::Vec3;

#[derive(Debug, Clone, Copy)]
pub struct Gust {
    start_s: f64,
    duration_s: f64,
    peak_ned_mps: Vec3,
}

impl Gust {
    pub fn new(cfg: &GustConfig) -> Self {
        let [n, e, d] = cfg.peak_ned_mps;
        Self { start_s: cfg.start_s, duration_s: cfg.duration_s, peak_ned_mps: Vec3::new(n, e, d) }
    }

    pub fn velocity_ned(&self, time_s: f64) -> Vec3 {
        let t = time_s - self.start_s;
        if !(0.0..=self.duration_s).contains(&t) {
            return Vec3::zeros();
        }
        0.5 * (1.0 - (2.0 * PI * t / self.duration_s).cos()) * self.peak_ned_mps
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peaks_mid_gust_and_vanishes_outside() {
        let g = Gust::new(&GustConfig { start_s: 1.0, duration_s: 2.0, peak_ned_mps: [0.0, 4.0, 0.0] });
        assert!((g.velocity_ned(2.0).y - 4.0).abs() < 1e-12);
        assert!(g.velocity_ned(0.5).norm() < f64::EPSILON);
        assert!(g.velocity_ned(3.5).norm() < f64::EPSILON);
    }
}
