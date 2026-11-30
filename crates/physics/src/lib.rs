//! Multirotor flight physics.
//!
//! | module | what it models |
//! |---|---|
//! | [`frames`] | NED world / FRD body conventions, math types |
//! | [`rotor`] | blade-element + momentum-theory rotor: thrust, torque, H-force |
//! | [`ground_effect`] | thrust gain near the ground |
//! | [`motor`] | BLDC motor + ESC, DC-equivalent |
//! | [`battery`], [`powertrain`] | pack voltage sag shared by all motors |
//! | [`body_drag`] | airframe parasitic drag |
//! | [`vehicle`] | Newton-Euler with spinning rotors, RK4, ground contact |
//! | [`config`] | build a model from the vehicle TOML (refuses TODOs) |

pub mod atmosphere;
pub mod battery;
pub mod body_drag;
pub mod config;
pub mod frames;
pub mod ground_effect;
pub mod mass;
pub mod motor;
pub mod powertrain;
pub mod rotor;
pub mod state;
pub mod vehicle;

pub use config::{BuildError, build, parameter_report};
pub use vehicle::{Evaluation, Inputs, RotorMount, Vehicle, VehicleModel};
