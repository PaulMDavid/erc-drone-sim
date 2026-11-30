//! Continuous state of the vehicle and its time derivative.

use nalgebra::Quaternion;

use crate::frames::{Quat, Vec3};

#[derive(Debug, Clone)]
pub struct State {
    pub position_ned_m: Vec3,
    pub velocity_ned_mps: Vec3,
    /// Rotation body -> world.
    pub attitude: Quat,
    pub angular_velocity_body_radps: Vec3,
    /// Rotor speed magnitudes, rad/s (spin direction is a property of the rotor mount).
    pub rotor_speeds_radps: Vec<f64>,
    /// Charge drawn from the battery so far.
    pub charge_used_ah: f64,
}

impl State {
    /// At rest on the ground at `cog_height_m`, heading `yaw_rad`, rotors stopped, battery full.
    pub fn resting(rotor_count: usize, cog_height_m: f64, yaw_rad: f64) -> Self {
        Self {
            position_ned_m: Vec3::new(0.0, 0.0, -cog_height_m),
            velocity_ned_mps: Vec3::zeros(),
            attitude: Quat::from_euler_angles(0.0, 0.0, yaw_rad),
            angular_velocity_body_radps: Vec3::zeros(),
            rotor_speeds_radps: vec![0.0; rotor_count],
            charge_used_ah: 0.0,
        }
    }

    /// `self + h * d`, with the attitude renormalised and rotor speeds kept non-negative.
    #[must_use]
    pub fn advanced(&self, d: &Derivative, h: f64) -> Self {
        let q = self.attitude.into_inner() + d.attitude * h;
        Self {
            position_ned_m: self.position_ned_m + d.position * h,
            velocity_ned_mps: self.velocity_ned_mps + d.velocity * h,
            attitude: Quat::new_normalize(q),
            angular_velocity_body_radps: self.angular_velocity_body_radps + d.angular_velocity * h,
            rotor_speeds_radps: self
                .rotor_speeds_radps
                .iter()
                .zip(&d.rotor_speeds)
                .map(|(w, dw)| (w + dw * h).max(0.0))
                .collect(),
            charge_used_ah: self.charge_used_ah,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Derivative {
    pub position: Vec3,
    pub velocity: Vec3,
    pub attitude: Quaternion<f64>,
    pub angular_velocity: Vec3,
    pub rotor_speeds: Vec<f64>,
}

impl Derivative {
    /// Classic Runge-Kutta 4 weighting `(k1 + 2 k2 + 2 k3 + k4) / 6`.
    pub fn rk4(k: [&Derivative; 4]) -> Self {
        let w = [1.0 / 6.0, 2.0 / 6.0, 2.0 / 6.0, 1.0 / 6.0];
        let sum_v = |f: fn(&Derivative) -> Vec3| k.iter().zip(w).map(|(d, w)| f(d) * w).sum::<Vec3>();
        Self {
            position: sum_v(|d| d.position),
            velocity: sum_v(|d| d.velocity),
            attitude: k.iter().zip(w).fold(Quaternion::new(0.0, 0.0, 0.0, 0.0), |acc, (d, w)| acc + d.attitude * w),
            angular_velocity: sum_v(|d| d.angular_velocity),
            rotor_speeds: (0..k[0].rotor_speeds.len())
                .map(|i| k.iter().zip(w).map(|(d, w)| d.rotor_speeds[i] * w).sum())
                .collect(),
        }
    }
}
