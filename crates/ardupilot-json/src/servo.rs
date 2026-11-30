//! Servo packet ArduPilot SITL sends to the physics backend (libraries/SITL/SIM_JSON.h).
//!
//! ```text
//! u16 magic        18458 (16 channels) | 29569 (32 channels)
//! u16 frame_rate   SITL rate, Hz
//! u32 frame_count  increments per completed frame; resends repeat it; 0 after a SITL restart
//! u16 pwm[16|32]   microseconds
//! ```
//! The struct is sent raw in host byte order; SITL runs on little-endian hosts (x86-64, ARM64).

pub const MAGIC_16: u16 = 18458;
pub const MAGIC_32: u16 = 29569;
const HEADER_LEN: usize = 8;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ServoPacket {
    pub frame_rate_hz: u16,
    pub frame_count: u32,
    pub pwm_us: Vec<u16>,
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum ParseError {
    #[error("packet too short: {0} bytes")]
    TooShort(usize),
    #[error("unknown magic {0}")]
    BadMagic(u16),
    #[error("packet with magic {magic} must be {expected} bytes, got {got}")]
    BadLength { magic: u16, expected: usize, got: usize },
}

impl ServoPacket {
    pub fn parse(bytes: &[u8]) -> Result<Self, ParseError> {
        let u16_at = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
        if bytes.len() < HEADER_LEN {
            return Err(ParseError::TooShort(bytes.len()));
        }
        let magic = u16_at(0);
        let channels = match magic {
            MAGIC_16 => 16,
            MAGIC_32 => 32,
            other => return Err(ParseError::BadMagic(other)),
        };
        let expected = HEADER_LEN + 2 * channels;
        if bytes.len() != expected {
            return Err(ParseError::BadLength { magic, expected, got: bytes.len() });
        }
        Ok(Self {
            frame_rate_hz: u16_at(2),
            frame_count: u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
            pwm_us: (0..channels).map(|c| u16_at(HEADER_LEN + 2 * c)).collect(),
        })
    }

    /// PWM of a 1-based servo output, if present.
    pub fn output(&self, output: usize) -> Option<u16> {
        output.checked_sub(1).and_then(|i| self.pwm_us.get(i)).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packet(magic: u16, channels: usize) -> Vec<u8> {
        let mut b = Vec::new();
        b.extend(magic.to_le_bytes());
        b.extend(400u16.to_le_bytes());
        b.extend(1234u32.to_le_bytes());
        for c in 0..channels {
            b.extend((1000 + u16::try_from(c).unwrap()).to_le_bytes());
        }
        b
    }

    #[test]
    fn parses_16_channel_packet() {
        let p = ServoPacket::parse(&packet(MAGIC_16, 16)).unwrap();
        assert_eq!((p.frame_rate_hz, p.frame_count), (400, 1234));
        assert_eq!(p.output(1), Some(1000));
        assert_eq!(p.output(16), Some(1015));
        assert_eq!(p.output(17), None);
        assert_eq!(p.output(0), None);
    }

    #[test]
    fn parses_32_channel_packet() {
        assert_eq!(ServoPacket::parse(&packet(MAGIC_32, 32)).unwrap().pwm_us.len(), 32);
    }

    #[test]
    fn rejects_garbage() {
        assert_eq!(ServoPacket::parse(&[1, 2]), Err(ParseError::TooShort(2)));
        assert_eq!(ServoPacket::parse(&packet(1, 16)), Err(ParseError::BadMagic(1)));
        assert!(matches!(ServoPacket::parse(&packet(MAGIC_16, 15)), Err(ParseError::BadLength { .. })));
    }
}
