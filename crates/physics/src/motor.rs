//! Brushless motor + ESC, DC-equivalent model.
//!
//! - ESC applies `duty * V_bus` to the motor (ideal switching, ESC losses not modelled).
//! - `V = I*R + w/Kv`, torque `Q = Kt*(I - I0)`, with `Kt = 1/Kv` in SI units (N*m/A = V*s/rad).
//! - Winding inductance is neglected (electrical time constant << mechanical one).
//! - Without active braking the ESC freewheels: motor current cannot go negative.

use std::f64::consts::PI;

/// Speed scale for smoothing the no-load friction sign around zero rotor speed.
const FRICTION_SMOOTHING_RADPS: f64 = 1.0;

#[derive(Debug, Clone, Copy)]
pub struct Motor {
    /// Speed constant, rad/s per volt.
    pub kv_radps_per_v: f64,
    pub resistance_ohm: f64,
    pub no_load_current_a: f64,
    pub current_limit_a: f64,
    pub active_braking: bool,
}

impl Motor {
    pub fn from_kv_rpm(
        kv_rpm_per_v: f64,
        resistance_ohm: f64,
        no_load_current_a: f64,
        current_limit_a: f64,
        active_braking: bool,
    ) -> Self {
        Self {
            kv_radps_per_v: kv_rpm_per_v * 2.0 * PI / 60.0,
            resistance_ohm,
            no_load_current_a,
            current_limit_a,
            active_braking,
        }
    }

    /// Torque constant, N*m/A.
    pub fn torque_constant(&self) -> f64 {
        1.0 / self.kv_radps_per_v
    }

    pub fn back_emf_v(&self, omega_radps: f64) -> f64 {
        omega_radps / self.kv_radps_per_v
    }

    /// Unclamped current for a given applied motor voltage.
    pub fn free_current_a(&self, applied_v: f64, omega_radps: f64) -> f64 {
        (applied_v - self.back_emf_v(omega_radps)) / self.resistance_ohm
    }

    /// Apply the ESC's limits to a motor current.
    pub fn limit_current(&self, current_a: f64) -> f64 {
        let floor = if self.active_braking { -self.current_limit_a } else { 0.0 };
        current_a.clamp(floor, self.current_limit_a)
    }

    /// Shaft torque delivered to the propeller, N*m.
    pub fn shaft_torque_nm(&self, current_a: f64, omega_radps: f64) -> f64 {
        let friction_sign = omega_radps / (omega_radps.abs() + FRICTION_SMOOTHING_RADPS);
        self.torque_constant() * (current_a - self.no_load_current_a * friction_sign)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn torque_constant_from_kv() {
        let m = Motor::from_kv_rpm(1000.0, 0.05, 1.0, 40.0, false);
        // 1000 rpm/V -> Kt = 60 / (2 pi 1000) = 9.549e-3 N*m/A.
        assert!((m.torque_constant() - 60.0 / (2.0 * PI * 1000.0)).abs() < 1e-12);
    }

    #[test]
    fn freewheeling_esc_never_brakes() {
        let m = Motor::from_kv_rpm(1000.0, 0.05, 1.0, 40.0, false);
        assert!(m.limit_current(-10.0).abs() < f64::EPSILON);
        let braking = Motor { active_braking: true, ..m };
        assert!((braking.limit_current(-10.0) + 10.0).abs() < f64::EPSILON);
    }
}
