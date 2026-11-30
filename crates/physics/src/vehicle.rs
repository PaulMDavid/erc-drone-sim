//! The assembled multirotor: equations of motion, integration and ground contact.
//!
//! Rigid body + spinning rotors (Newton-Euler for the whole system):
//! - `m * a = R * F_body + m * g`
//! - `I * w_dot = M - w x (I*w + sum h_i) - sum h_dot_i`, with rotor angular momentum
//!   `h_i = J_r * Omega_i * s_i * z_body` (gyroscopic coupling and yaw reaction come out of this)
//! - `J_r * Omega_dot_i = Q_motor_i - Q_aero_i`
//!
//! Integrated with fixed-step RK4. Inputs (ESC duty, wind) are held over a step.

use crate::atmosphere::Atmosphere;
use crate::battery::Battery;
use crate::body_drag::BodyDrag;
use crate::frames::{Quat, Vec3, thrust_axis_body};
use crate::ground_effect::GroundEffect;
use crate::mass::MassProperties;
use crate::motor::Motor;
use crate::powertrain::{self, PowerState};
use crate::rotor::{PropellerAero, RotorLoads};
use crate::state::{Derivative, State};

#[derive(Debug, Clone)]
pub struct RotorMount {
    pub label: String,
    /// ArduPilot servo output (1-based).
    pub ardupilot_output: usize,
    /// Hub position relative to the centre of gravity, body frame.
    pub position_body_m: Vec3,
    /// +1 clockwise seen from above, -1 counter-clockwise.
    pub spin_sign: f64,
}

/// Everything that is fixed about the vehicle.
#[derive(Debug, Clone)]
pub struct VehicleModel {
    pub atmosphere: Atmosphere,
    pub mass: MassProperties,
    pub body_drag: BodyDrag,
    pub propeller: PropellerAero,
    pub spinning_inertia_kgm2: f64,
    pub motor: Motor,
    pub battery: Battery,
    pub ground_effect: GroundEffect,
    pub rotors: Vec<RotorMount>,
    /// Height of the centre of gravity above flat ground when standing on the feet.
    pub cog_height_on_ground_m: f64,
}

/// What the vehicle sees from outside during a step.
#[derive(Debug, Clone, Copy)]
pub struct Inputs<'a> {
    /// ESC duty per rotor, 0..=1, same order as `VehicleModel::rotors`.
    pub duties: &'a [f64],
    /// Air velocity at the vehicle, NED.
    pub wind_ned_mps: Vec3,
}

/// Quantities computed alongside the derivative, useful for sensors and logging.
#[derive(Debug, Clone, Default)]
pub struct Evaluation {
    /// Total non-gravitational force, body frame.
    pub force_body_n: Vec3,
    pub power: PowerState,
    pub rotor_loads: Vec<RotorLoads>,
}

impl VehicleModel {
    /// Time derivative of the state, plus the forces that produced it.
    pub fn evaluate(&self, s: &State, input: &Inputs) -> (Derivative, Evaluation) {
        let rho = self.atmosphere.air_density_kgpm3;
        let r = s.attitude;
        let w = s.angular_velocity_body_radps;
        let z_body = Vec3::z();
        let j_r = self.spinning_inertia_kgm2;

        let v_air_body = r.inverse_transform_vector(&(s.velocity_ned_mps - input.wind_ned_mps));
        let power = powertrain::solve(
            &self.motor,
            self.battery.open_circuit_voltage(s.charge_used_ah),
            self.battery.internal_resistance_ohm(),
            input.duties,
            &s.rotor_speeds_radps,
        );

        let mut force = self.body_drag.force_body(v_air_body, rho);
        let mut moment = Vec3::zeros();
        let mut rotor_momentum = Vec3::zeros();
        let mut rotor_momentum_rate = Vec3::zeros();
        let mut rotor_accels = Vec::with_capacity(self.rotors.len());
        let mut rotor_loads = Vec::with_capacity(self.rotors.len());

        for (i, mount) in self.rotors.iter().enumerate() {
            let omega = s.rotor_speeds_radps[i];
            let v_hub = v_air_body + w.cross(&mount.position_body_m);
            let height = -(s.position_ned_m + r * mount.position_body_m).z;
            let loads = self.propeller.loads(omega, v_hub, rho, |mu, lambda_i| {
                self.ground_effect.thrust_factor(self.propeller.radius_m, height, mu, lambda_i)
            });

            let f = loads.thrust_n * thrust_axis_body() + loads.in_plane_force_body;
            force += f;
            moment += mount.position_body_m.cross(&f);
            // Aerodynamic drag torque acts on the rotor against its spin.
            moment -= loads.drag_torque_nm * mount.spin_sign * z_body;

            let q_motor = self.motor.shaft_torque_nm(power.motor_currents_a[i], omega);
            let omega_dot = (q_motor - loads.drag_torque_nm) / j_r;
            rotor_momentum += j_r * omega * mount.spin_sign * z_body;
            rotor_momentum_rate += j_r * omega_dot * mount.spin_sign * z_body;
            rotor_accels.push(omega_dot);
            rotor_loads.push(loads);
        }

        let inertia = self.mass.inertia_kgm2;
        let angular_accel =
            self.mass.inertia_inv * (moment - w.cross(&(inertia * w + rotor_momentum)) - rotor_momentum_rate);
        let accel_ned = r * force / self.mass.mass_kg + Vec3::new(0.0, 0.0, self.atmosphere.gravity_mps2);
        let attitude_rate = r.into_inner() * nalgebra::Quaternion::from_imag(w) * 0.5;

        let derivative = Derivative {
            position: s.velocity_ned_mps,
            velocity: accel_ned,
            attitude: attitude_rate,
            angular_velocity: angular_accel,
            rotor_speeds: rotor_accels,
        };
        (derivative, Evaluation { force_body_n: force, power, rotor_loads })
    }
}

/// A vehicle in motion: model + state + clock.
#[derive(Debug, Clone)]
pub struct Vehicle {
    pub model: VehicleModel,
    pub state: State,
    pub time_s: f64,
    /// Evaluation at the start of the last step.
    pub last: Evaluation,
    pub on_ground: bool,
}

impl Vehicle {
    pub fn new(model: VehicleModel, yaw_rad: f64) -> Self {
        let state = State::resting(model.rotors.len(), model.cog_height_on_ground_m, yaw_rad);
        Self { model, state, time_s: 0.0, last: Evaluation::default(), on_ground: true }
    }

    pub fn step(&mut self, dt: f64, input: &Inputs) {
        let m = &self.model;
        let (k1, eval) = m.evaluate(&self.state, input);
        let (k2, _) = m.evaluate(&self.state.advanced(&k1, dt / 2.0), input);
        let (k3, _) = m.evaluate(&self.state.advanced(&k2, dt / 2.0), input);
        let (k4, _) = m.evaluate(&self.state.advanced(&k3, dt), input);

        let mut next = self.state.advanced(&Derivative::rk4([&k1, &k2, &k3, &k4]), dt);
        next.charge_used_ah += eval.power.battery_current_a * dt / 3600.0;

        self.on_ground = self.apply_ground_contact(&mut next, &eval);
        self.state = next;
        self.last = eval;
        self.time_s += dt;
    }

    /// Specific force an accelerometer at the CoG measures, body frame.
    pub fn specific_force_body(&self) -> Vec3 {
        if self.on_ground {
            // Supported by the ground: the accelerometer reads the reaction to gravity.
            let g_ned = Vec3::new(0.0, 0.0, self.model.atmosphere.gravity_mps2);
            self.state.attitude.inverse_transform_vector(&(-g_ned))
        } else {
            self.last.force_body_n / self.model.mass.mass_kg
        }
    }

    /// Kinematic contact with flat ground at z = 0 (feet geometry not modelled yet).
    /// Returns whether the vehicle rests on the ground.
    fn apply_ground_contact(&self, next: &mut State, eval: &Evaluation) -> bool {
        let rest_z = -self.model.cog_height_on_ground_m;
        if next.position_ned_m.z < rest_z {
            return false;
        }
        next.position_ned_m.z = rest_z;
        next.velocity_ned_mps.z = next.velocity_ned_mps.z.min(0.0);

        let lift_n = -(self.state.attitude * eval.force_body_n).z;
        let weight_n = self.model.mass.mass_kg * self.model.atmosphere.gravity_mps2;
        if lift_n >= weight_n {
            return false; // lifting off
        }
        let (_, _, yaw) = next.attitude.euler_angles();
        next.attitude = Quat::from_euler_angles(0.0, 0.0, yaw);
        next.velocity_ned_mps = Vec3::zeros();
        next.angular_velocity_body_radps = Vec3::zeros();
        true
    }
}
