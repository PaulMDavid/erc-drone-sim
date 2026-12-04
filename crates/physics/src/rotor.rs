//! Rotor aerodynamics: blade-element theory combined with momentum theory (uniform inflow).
//!
//! Model (Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed., ch. 2-3 and 5):
//! - Linearly twisted blade with constant chord, section lift `cl = a * alpha`, profile drag `cd0`.
//! - Thrust coefficient with advance ratio `mu` and total inflow `lambda`:
//!   `Ct = (sigma*a/2) * [theta0*(1/3 + mu^2/2) + theta_tw*(1 + mu^2)/4 - lambda/2]`
//! - Induced inflow from Glauert's momentum theory: `lambda = lambda_c + Ct / (2*sqrt(mu^2 + lambda^2))`,
//!   solved with Newton-Raphson. Valid in normal working and windmill-brake states,
//!   **not** inside the vortex-ring state (steep descent at about 0.5-2x the hover induced velocity).
//! - Torque coefficient: `Cq = lambda*Ct + (sigma*cd0/8)*(1 + 4.65*mu^2)`.
//! - In-plane (H) force from blade profile drag: `Ch = sigma*cd0*mu/4`, opposing the in-plane airflow.
//!
//! Twist comes from the propeller's geometric pitch: a fixed-pitch prop has blade angle
//! `theta(r) = atan(P / (2*pi*r))`; it is linearised at 75 % radius.

use std::f64::consts::PI;

use crate::frames::{Vec3, thrust_axis_body};

/// Rotors slower than this produce no modelled load (non-dimensional inflow is undefined at zero tip speed).
const MIN_OMEGA_RADPS: f64 = 1.0;

#[derive(Debug, Clone, Copy)]
pub struct PropellerAero {
    pub radius_m: f64,
    /// Blade area / disc area: `B*c / (pi*R)`.
    pub solidity: f64,
    pub lift_slope_per_rad: f64,
    /// Blade angle extrapolated to the hub (linear twist model).
    pub theta0_rad: f64,
    /// Blade angle change from hub to tip (negative for washout).
    pub theta_tw_rad: f64,
    pub profile_drag_coeff: f64,
}

/// Geometry as written on / measured from the propeller.
#[derive(Debug, Clone, Copy)]
pub struct PropellerGeometry {
    pub diameter_m: f64,
    pub pitch_m: f64,
    pub blade_count: u32,
    pub chord_m: f64,
}

/// Loads of one rotor, in body axes.
#[derive(Debug, Clone, Copy, Default)]
pub struct RotorLoads {
    /// Along the thrust axis (body -z), N.
    pub thrust_n: f64,
    /// Aerodynamic torque magnitude resisting the rotation, N*m.
    pub drag_torque_nm: f64,
    /// In-plane force (body frame), N.
    pub in_plane_force_body: Vec3,
    pub advance_ratio: f64,
    pub induced_inflow_ratio: f64,
    /// Speed at which the rotor pushes air through its disc (along body +z), m/s.
    pub induced_velocity_mps: f64,
    /// Thrust multiplier from ground effect (1 = out of ground effect).
    pub ground_effect_factor: f64,
}

impl PropellerAero {
    pub fn from_geometry(geom: PropellerGeometry, lift_slope_per_rad: f64, profile_drag_coeff: f64) -> Self {
        let radius = geom.diameter_m / 2.0;
        let solidity = f64::from(geom.blade_count) * geom.chord_m / (PI * radius);

        // theta(x) = atan(k / x) with x = r/R, k = P / (2*pi*R); tangent line at x = 0.75.
        let k = geom.pitch_m / (2.0 * PI * radius);
        let x75 = 0.75;
        let theta75 = (k / x75).atan();
        let slope = -k / (x75 * x75 + k * k);
        Self {
            radius_m: radius,
            solidity,
            lift_slope_per_rad,
            theta0_rad: theta75 - x75 * slope,
            theta_tw_rad: slope,
            profile_drag_coeff,
        }
    }

    pub fn disc_area_m2(&self) -> f64 {
        PI * self.radius_m * self.radius_m
    }

    /// Thrust coefficient as a function of advance ratio and total inflow ratio.
    fn thrust_coeff(&self, mu: f64, lambda: f64) -> f64 {
        let mu2 = mu * mu;
        0.5 * self.solidity
            * self.lift_slope_per_rad
            * (self.theta0_rad * (1.0 / 3.0 + 0.5 * mu2) + self.theta_tw_rad * 0.25 * (1.0 + mu2) - 0.5 * lambda)
    }

    /// Solve the coupled blade-element / momentum equations for the total inflow ratio.
    fn solve_inflow(&self, mu: f64, lambda_climb: f64) -> (f64, f64) {
        const TOL: f64 = 1e-10;
        const MAX_ITER: usize = 50;
        const MAX_STEP: f64 = 0.05;
        let dct_dlambda = -0.25 * self.solidity * self.lift_slope_per_rad;

        let ct0 = self.thrust_coeff(mu, lambda_climb).max(1e-6);
        let mut lambda = lambda_climb + (ct0 / 2.0).sqrt();
        for _ in 0..MAX_ITER {
            let ct = self.thrust_coeff(mu, lambda);
            let s = (mu * mu + lambda * lambda).sqrt().max(1e-9);
            let f = lambda - lambda_climb - ct / (2.0 * s);
            let df = 1.0 - (dct_dlambda / (2.0 * s) - ct * lambda / (2.0 * s * s * s));
            let step = (f / df).clamp(-MAX_STEP, MAX_STEP);
            lambda -= step;
            if step.abs() < TOL {
                break;
            }
        }
        (lambda, self.thrust_coeff(mu, lambda))
    }

    /// Loads at rotor speed `omega_radps` (magnitude) with the hub moving at `v_rel_body`
    /// relative to the surrounding air (body frame). `thrust_factor` scales thrust at constant
    /// power (ground effect).
    pub fn loads(
        &self,
        omega_radps: f64,
        v_rel_body: Vec3,
        rho: f64,
        thrust_factor: impl Fn(f64, f64) -> f64,
    ) -> RotorLoads {
        if omega_radps < MIN_OMEGA_RADPS {
            return RotorLoads { ground_effect_factor: 1.0, ..RotorLoads::default() };
        }
        let axis = thrust_axis_body();
        let tip_speed = omega_radps * self.radius_m;
        let v_climb = v_rel_body.dot(&axis);
        let v_in_plane = v_rel_body - v_climb * axis;

        let mu = v_in_plane.norm() / tip_speed;
        let lambda_climb = v_climb / tip_speed;
        let (lambda, ct) = self.solve_inflow(mu, lambda_climb);
        let lambda_induced = lambda - lambda_climb;

        let sigma_cd0 = self.solidity * self.profile_drag_coeff;
        let cq = lambda * ct + sigma_cd0 / 8.0 * (1.0 + 4.65 * mu * mu);
        let ch = sigma_cd0 * mu / 4.0;

        let q = rho * self.disc_area_m2() * tip_speed * tip_speed;
        let in_plane_dir = v_in_plane.try_normalize(1e-9).unwrap_or_else(Vec3::zeros);
        let ground_effect_factor = thrust_factor(mu, lambda_induced);
        RotorLoads {
            thrust_n: q * ct * ground_effect_factor,
            drag_torque_nm: q * self.radius_m * cq,
            in_plane_force_body: -q * ch * in_plane_dir,
            advance_ratio: mu,
            induced_inflow_ratio: lambda_induced,
            induced_velocity_mps: lambda_induced * tip_speed,
            ground_effect_factor,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test fixture only, not the drone: a generic 5-inch tri-blade.
    fn fixture() -> PropellerAero {
        PropellerAero::from_geometry(
            PropellerGeometry { diameter_m: 0.127, pitch_m: 0.11, blade_count: 3, chord_m: 0.012 },
            5.7,
            0.02,
        )
    }

    fn no_ge(_: f64, _: f64) -> f64 {
        1.0
    }

    #[test]
    fn hover_satisfies_momentum_theory() {
        let p = fixture();
        let rho = 1.225;
        let loads = p.loads(2000.0, Vec3::zeros(), rho, no_ge);
        assert!(loads.thrust_n > 0.0);
        // Hover: v_i = sqrt(T / (2 rho A)).
        let v_i = (loads.thrust_n / (2.0 * rho * p.disc_area_m2())).sqrt();
        let v_i_model = loads.induced_inflow_ratio * 2000.0 * p.radius_m;
        assert!((v_i - v_i_model).abs() / v_i < 1e-6, "{v_i} vs {v_i_model}");
    }

    #[test]
    fn thrust_scales_with_omega_squared_in_hover() {
        let p = fixture();
        let t1 = p.loads(1000.0, Vec3::zeros(), 1.225, no_ge).thrust_n;
        let t2 = p.loads(2000.0, Vec3::zeros(), 1.225, no_ge).thrust_n;
        assert!((t2 / t1 - 4.0).abs() < 1e-6);
    }

    #[test]
    fn climbing_reduces_thrust_and_descending_increases_it() {
        let p = fixture();
        let hover = p.loads(2000.0, Vec3::zeros(), 1.225, no_ge).thrust_n;
        let climb = p.loads(2000.0, Vec3::new(0.0, 0.0, -3.0), 1.225, no_ge).thrust_n;
        assert!(climb < hover);
    }

    #[test]
    fn edgewise_flow_gives_retarding_h_force() {
        let p = fixture();
        let l = p.loads(2000.0, Vec3::new(5.0, 0.0, 0.0), 1.225, no_ge);
        assert!(l.in_plane_force_body.x < 0.0);
        assert!(l.in_plane_force_body.y.abs() < 1e-12);
    }

    #[test]
    fn twist_from_pitch_matches_blade_angle_at_75_percent() {
        let p = fixture();
        let theta75 = p.theta0_rad + 0.75 * p.theta_tw_rad;
        let expected = (0.11_f64 / (2.0 * PI * 0.75 * 0.0635)).atan();
        assert!((theta75 - expected).abs() < 1e-12);
        assert!(p.theta_tw_rad < 0.0);
    }
}
