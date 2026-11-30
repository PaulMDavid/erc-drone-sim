//! UDP link: the physics backend listens on port 9002 and replies to whoever sent the packet.

use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::time::Duration;

use crate::sensors::SensorFrame;
use crate::servo::{ParseError, ServoPacket};

pub const DEFAULT_PORT: u16 = 9002;

pub struct Link {
    socket: UdpSocket,
    peer: Option<SocketAddr>,
    buf: [u8; 512],
}

#[derive(Debug, thiserror::Error)]
pub enum LinkError {
    #[error(transparent)]
    Io(#[from] io::Error),
    #[error("bad servo packet from {from}: {source}")]
    Parse { from: SocketAddr, source: ParseError },
    #[error("no reply address yet: nothing received from SITL")]
    NoPeer,
}

impl Link {
    pub fn bind(addr: SocketAddr, read_timeout: Duration) -> Result<Self, LinkError> {
        let socket = UdpSocket::bind(addr)?;
        socket.set_read_timeout(Some(read_timeout))?;
        Ok(Self { socket, peer: None, buf: [0; 512] })
    }

    /// Wait for the next servo packet. `Ok(None)` on timeout.
    pub fn receive(&mut self) -> Result<Option<ServoPacket>, LinkError> {
        match self.socket.recv_from(&mut self.buf) {
            Ok((n, from)) => {
                self.peer = Some(from);
                ServoPacket::parse(&self.buf[..n]).map(Some).map_err(|source| LinkError::Parse { from, source })
            }
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => Ok(None),
            Err(e) => Err(e.into()),
        }
    }

    pub fn send(&self, frame: &SensorFrame) -> Result<(), LinkError> {
        let peer = self.peer.ok_or(LinkError::NoPeer)?;
        self.socket.send_to(frame.to_line().as_bytes(), peer)?;
        Ok(())
    }
}
