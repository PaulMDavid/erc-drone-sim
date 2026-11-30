//! One simulated flight: vehicle + wind, advanced frame by frame from ArduPilot's motor outputs.

use ardupilot_json::{Battery, Imu, SensorFrame, ServoPacket};
use drone_params::{RunConfig, WindConfig};
use drone_physics::{Inputs, Vehicle, VehicleModel};
use drone_wind::WindField;
use nalgebra::Vector3;

/// SITL motor outputs: 1000 us = stopped, 2000 us = full throttle (MOT_PWM_MIN / MOT_PWM_MAX).
const PWM_MIN_US: f64 = 1000.0;
const PWM_MAX_US: f64 = 2000.0;

pub struct Session {
    vehicle: Vehicle,
    wind: WindField,
    max_step_s: f64,
    duties: Vec<f64>,
    wind_ned: Vector3<f64>,
}

impl Session {
    pub fn new(model: VehicleModel, wind: &WindConfig, run: &RunConfig) -> Self {
        let rotors = model.rotors.len();
        Self {
            vehicle: Vehicle::new(model, 0.0),
            wind: WindField::new(wind),
            max_step_s: run.max_step_s,
            duties: vec![0.0; rotors],
            wind_ned: Vector3::zeros(),
        }
    }

    pub fn vehicle(&self) -> &Vehicle {
        &self.vehicle
    }

    pub fn wind_field(&self) -> &WindField {
        &self.wind
    }

    /// Air velocity at the vehicle during the last physics step, NED.
    pub fn wind_ned(&self) -> Vector3<f64> {
        self.wind_ned
    }

    /// Apply the motor commands and advance physics by one SITL frame.
    pub fn advance(&mut self, packet: &ServoPacket) {
        for (duty, mount) in self.duties.iter_mut().zip(&self.vehicle.model.rotors) {
            let pwm = packet.output(mount.ardupilot_output).map_or(PWM_MIN_US, f64::from);
            *duty = ((pwm - PWM_MIN_US) / (PWM_MAX_US - PWM_MIN_US)).clamp(0.0, 1.0);
        }

        let frame_s = 1.0 / f64::from(packet.frame_rate_hz.max(1));
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // ceil of a small positive ratio
        let substeps = (frame_s / self.max_step_s).ceil().max(1.0) as u32;
        let dt = frame_s / f64::from(substeps);
        for _ in 0..substeps {
            let s = &self.vehicle.state;
            self.wind_ned = self.wind.step(dt, self.vehicle.time_s, s.position_ned_m, s.velocity_ned_mps);
            self.vehicle.step(dt, &Inputs { duties: &self.duties, wind_ned_mps: self.wind_ned });
        }
    }

    /// What ArduPilot's simulated sensors see.
    pub fn sensor_frame(&self) -> SensorFrame {
        let v = &self.vehicle;
        let s = &v.state;
        let q = s.attitude.quaternion();
        SensorFrame {
            timestamp: v.time_s,
            imu: Imu { gyro: s.angular_velocity_body_radps.into(), accel_body: v.specific_force_body().into() },
            position: s.position_ned_m.into(),
            velocity: s.velocity_ned_mps.into(),
            quaternion: [q.w, q.i, q.j, q.k],
            velocity_wind: None,
            battery: Some(Battery { voltage: v.last.power.bus_voltage_v, current: v.last.power.battery_current_a }),
            rng_1: None,
        }
    }
}
