//! JSON line the physics backend sends back to SITL (libraries/SITL/examples/JSON/readme.md).
//!
//! Frames: position/velocity NED (m, m/s), gyro and accel in body FRD. `accel_body` is the
//! specific force an IMU measures (about `[0, 0, -9.81]` at rest). `quaternion` is
//! `[w, x, y, z]`, body -> NED. `timestamp` is the absolute physics time in seconds.
//! Each line is preceded and terminated by `\n`.

use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct SensorFrame {
    pub timestamp: f64,
    pub imu: Imu,
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub quaternion: [f64; 4],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub velocity_wind: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub battery: Option<Battery>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rng_1: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Imu {
    pub gyro: [f64; 3],
    pub accel_body: [f64; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct Battery {
    pub voltage: f64,
    pub current: f64,
}

impl SensorFrame {
    pub fn to_line(&self) -> String {
        let json = serde_json::to_string(self).expect("sensor frame contains only numbers");
        format!("\n{json}\n")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_has_required_keys_and_newlines() {
        let f = SensorFrame {
            timestamp: 1.5,
            imu: Imu { gyro: [0.0; 3], accel_body: [0.0, 0.0, -9.81] },
            position: [0.0; 3],
            velocity: [0.0; 3],
            quaternion: [1.0, 0.0, 0.0, 0.0],
            velocity_wind: None,
            battery: Some(Battery { voltage: 24.0, current: 1.0 }),
            rng_1: None,
        };
        let line = f.to_line();
        assert!(line.starts_with('\n') && line.ends_with('\n'));
        for key in ["\"timestamp\"", "\"gyro\"", "\"accel_body\"", "\"quaternion\"", "\"velocity\"", "\"battery\""] {
            assert!(line.contains(key), "{key} missing in {line}");
        }
        assert!(!line.contains("rng_1"));
    }
}
