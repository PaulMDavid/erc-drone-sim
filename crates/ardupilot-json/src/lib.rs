//! ArduPilot SITL "JSON" physics backend protocol.
//!
//! Start SITL with `--model JSON:<ip of this machine>`; it sends [`ServoPacket`]s to UDP 9002
//! and expects one [`SensorFrame`] line per packet (lockstep).

mod link;
mod sensors;
mod servo;

pub use link::{DEFAULT_PORT, Link, LinkError};
pub use sensors::{Battery, Imu, SensorFrame};
pub use servo::{MAGIC_16, MAGIC_32, ParseError, ServoPacket};
