//! Transport to the drone: direct UDP (PC on the drone's WiFi) or through the ESP32 USB bridge.

use crate::protocol::*;
use anyhow::{Context, Result};
use std::net::{SocketAddr, UdpSocket};
use std::time::Duration;

pub trait Link: Send + Sync + 'static {
    /// Called every control period while armed. `failsafe` is what the link should send by
    /// itself if the PC stops talking (only the ESP32 bridge can honour it).
    fn send_control(&self, frame: &[u8], period_ms: u8, failsafe: &[u8]);
    /// Datagram from the video socket (local 7070) to the drone (video start/stop, camera, ACKs...).
    fn send_video_port(&self, data: &[u8]) -> Result<()>;
    /// Next datagram received from the drone (video packets, 5A CC replies), or None on timeout.
    fn recv(&self, timeout: Duration) -> Option<Vec<u8>>;
    fn describe(&self) -> String;
}

pub struct UdpLink {
    /// `None` when the protocol uses a single socket (control goes out of `video`).
    ctrl: Option<UdpSocket>,
    video: UdpSocket,
    addr: SocketAddr,
}

impl UdpLink {
    pub fn open(ip: &str, ports: Ports) -> Result<Self> {
        let addr: SocketAddr = format!("{ip}:{}", ports.drone).parse().context("bad drone ip")?;
        let ctrl = if ports.single_socket {
            None
        } else {
            Some(UdpSocket::bind(("0.0.0.0", ports.local_control)).with_context(|| {
                format!("bind control port {} (is the official app / another instance running?)", ports.local_control)
            })?)
        };
        let video = UdpSocket::bind(("0.0.0.0", ports.local_video))
            .with_context(|| format!("bind video port {} (is another instance running?)", ports.local_video))?;
        Ok(UdpLink { ctrl, video, addr })
    }
}

impl Link for UdpLink {
    fn send_control(&self, frame: &[u8], _period_ms: u8, _failsafe: &[u8]) {
        let _ = self.ctrl.as_ref().unwrap_or(&self.video).send_to(frame, self.addr);
    }
    fn send_video_port(&self, data: &[u8]) -> Result<()> {
        self.video.send_to(data, self.addr)?;
        Ok(())
    }
    fn recv(&self, timeout: Duration) -> Option<Vec<u8>> {
        let _ = self.video.set_read_timeout(Some(timeout));
        let mut buf = [0u8; 2048]; // KY UFO fragments are <= 0x438 bytes
        self.video.recv_from(&mut buf).ok().map(|(n, _)| buf[..n].to_vec())
    }
    fn describe(&self) -> String {
        format!("udp {}", self.addr)
    }
}
