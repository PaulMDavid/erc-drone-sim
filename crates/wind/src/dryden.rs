//! Dryden turbulence, low-altitude model of MIL-F-8785C (h < 1000 ft).
//!
//! Scales (h in feet, W20 = mean wind speed at 20 ft):
//! - `L_w = h`, `L_u = L_v = h / (0.177 + 0.000823 h)^1.2`
//! - `sigma_w = 0.1 W20`, `sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4`
//!
//! Shaping filters, with `tau = L / V` and V the speed of the vehicle through the air mass
//! (Taylor's frozen turbulence):
//! - u: `H(s) = K / (1 + tau s)` (first-order Gauss-Markov)
//! - v, w: `H(s) = K (1 + sqrt(3) tau s) / (1 + tau s)^2`
//!
//! `K` is chosen so each component has variance `sigma^2` for unit-intensity white noise input.
//! Components are in wind axes (u along the mean wind, v to its right, w down) and rotated to NED.

use rand::SeedableRng;
use rand::rngs::StdRng;
use rand_distr::{Distribution, StandardNormal};

use crate::Vec3;

const FT: f64 = 0.3048;
/// The low-altitude model is specified from 10 ft up.
const MIN_HEIGHT_FT: f64 = 10.0;
const MAX_HEIGHT_FT: f64 = 1000.0;
const W20_HEIGHT_M: f64 = 20.0 * FT;

/// Turbulence intensities and length scales at one height.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Scales {
    pub sigma_uvw_mps: [f64; 3],
    pub length_uvw_m: [f64; 3],
}

pub fn scales(height_m: f64, w20_mps: f64) -> Scales {
    let h = (height_m / FT).clamp(MIN_HEIGHT_FT, MAX_HEIGHT_FT);
    let k = 0.177 + 0.000_823 * h;
    let sigma_w = 0.1 * w20_mps;
    let sigma_uv = sigma_w / k.powf(0.4);
    let l_uv = h / k.powf(1.2) * FT;
    Scales { sigma_uvw_mps: [sigma_uv, sigma_uv, sigma_w], length_uvw_m: [l_uv, l_uv, h * FT] }
}

pub fn w20_height_m() -> f64 {
    W20_HEIGHT_M
}

/// `K / (1 + tau s)`, integrated exactly over a step.
#[derive(Debug, Clone, Copy, Default)]
struct FirstOrder {
    y: f64,
}

impl FirstOrder {
    fn step(&mut self, sigma: f64, tau: f64, dt: f64, noise: f64) -> f64 {
        let a = (-dt / tau).exp();
        self.y = a * self.y + sigma * (1.0 - a * a).sqrt() * noise;
        self.y
    }
}

/// `K (1 + sqrt(3) tau s) / (1 + tau s)^2` in controllable canonical form, semi-implicit Euler.
#[derive(Debug, Clone, Copy, Default)]
struct SecondOrder {
    x1: f64,
    x2: f64,
}

impl SecondOrder {
    fn step(&mut self, sigma: f64, tau: f64, dt: f64, noise: f64) -> f64 {
        let gain = sigma * tau.sqrt();
        self.x2 += dt * (-self.x1 / (tau * tau) - 2.0 * self.x2 / tau) + dt.sqrt() * noise;
        self.x1 += dt * self.x2;
        gain * (self.x1 / (tau * tau) + 3.0_f64.sqrt() * self.x2 / tau)
    }
}

#[derive(Debug, Clone)]
pub struct Dryden {
    rng: StdRng,
    u: FirstOrder,
    v: SecondOrder,
    w: SecondOrder,
    min_advection_speed_mps: f64,
}

impl Dryden {
    pub fn new(seed: u64, min_advection_speed_mps: f64) -> Self {
        Self {
            rng: StdRng::seed_from_u64(seed),
            u: FirstOrder::default(),
            v: SecondOrder::default(),
            w: SecondOrder::default(),
            min_advection_speed_mps,
        }
    }

    /// Advance by `dt` and return the turbulence velocity, NED.
    ///
    /// `downwind_ned` is the unit mean-wind direction (any horizontal unit vector in calm air),
    /// `airspeed_mps` the vehicle's speed relative to the mean air mass.
    pub fn step(&mut self, dt: f64, height_m: f64, w20_mps: f64, downwind_ned: Vec3, airspeed_mps: f64) -> Vec3 {
        let s = scales(height_m, w20_mps);
        let speed = airspeed_mps.max(self.min_advection_speed_mps);
        let tau = s.length_uvw_m.map(|l| l / speed);
        let mut noise = || -> f64 { StandardNormal.sample(&mut self.rng) };
        let (nu, nv, nw) = (noise(), noise(), noise());

        let u = self.u.step(s.sigma_uvw_mps[0], tau[0], dt, nu);
        let v = self.v.step(s.sigma_uvw_mps[1], tau[1], dt, nv);
        let w = self.w.step(s.sigma_uvw_mps[2], tau[2], dt, nw);

        let right = Vec3::z().cross(&downwind_ned);
        u * downwind_ned + v * right + w * Vec3::z()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scales_at_20_ft() {
        let s = scales(20.0 * FT, 10.0);
        assert!((s.sigma_uvw_mps[2] - 1.0).abs() < 1e-12);
        assert!((s.length_uvw_m[2] - 20.0 * FT).abs() < 1e-12);
        assert!(s.sigma_uvw_mps[0] > s.sigma_uvw_mps[2]);
    }

    fn stationary_std(mut f: impl FnMut(f64) -> f64, n: usize) -> f64 {
        let mut rng = StdRng::seed_from_u64(7);
        let samples: Vec<f64> = (0..n).map(|_| f(StandardNormal.sample(&mut rng))).skip(n / 10).collect();
        let mean = samples.iter().sum::<f64>() / samples.len() as f64;
        (samples.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / samples.len() as f64).sqrt()
    }

    #[test]
    fn first_order_has_requested_std() {
        let mut f = FirstOrder::default();
        let std = stationary_std(|n| f.step(2.0, 0.5, 0.001, n), 2_000_000);
        assert!((std - 2.0).abs() < 0.1, "{std}");
    }

    #[test]
    fn second_order_has_requested_std() {
        let mut f = SecondOrder::default();
        let std = stationary_std(|n| f.step(2.0, 0.5, 0.001, n), 2_000_000);
        assert!((std - 2.0).abs() < 0.1, "{std}");
    }
}
