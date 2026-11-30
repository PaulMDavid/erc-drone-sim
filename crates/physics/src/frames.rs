//! Coordinate frames and shared math types.
//!
//! - **World**: NED (north, east, down), origin at the home point on the ground.
//! - **Body**: FRD (forward, right, down), origin at the centre of gravity.
//!
//! Attitude is the rotation body -> world, so `v_world = attitude * v_body`.
//! ArduPilot's JSON interface uses the same conventions.

pub type Vec3 = nalgebra::Vector3<f64>;
pub type Mat3 = nalgebra::Matrix3<f64>;
pub type Quat = nalgebra::UnitQuaternion<f64>;

/// Rotor thrust acts along body -z (up).
pub fn thrust_axis_body() -> Vec3 {
    -Vec3::z()
}
