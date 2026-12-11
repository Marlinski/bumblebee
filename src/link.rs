//! Transport to the drone: direct UDP (PC on the drone's WiFi) or through the ESP32 USB bridge.

use crate::protocol::*;
use anyhow::{Context, Result};
use std::net::{SocketAddr, UdpSocket};
use std::time::Duration;

pub trait Link: Send + Sync + 'static {
    /// Called every control period while armed. `failsafe` is what the link should send by
    /// itself if the PC stops talking (only the ESP32 bridge can honour it).
    fn send_control(&self, frame: &[u8], period_ms: u8, failsafe: &[u8]);
    /// One-shot datagram from the video port (7070) to the drone (video start/stop, camera...).
    fn send_video_port(&self, data: &[u8]) -> Result<()>;
    /// Next datagram received from the drone (video packets, 5A CC replies), or None on timeout.
    fn recv(&self, timeout: Duration) -> Option<Vec<u8>>;
    fn describe(&self) -> String;
}

pub struct UdpLink {
    ctrl: UdpSocket,
    video: UdpSocket,
    addr: SocketAddr,
}

impl UdpLink {
    pub fn open(ip: &str) -> Result<Self> {
        let addr: SocketAddr = format!("{ip}:{DRONE_PORT}").parse().context("bad drone ip")?;
        let ctrl = UdpSocket::bind(("0.0.0.0", LOCAL_CONTROL_PORT))
            .context("bind control port 7060 (is the official app / another instance running?)")?;
        let video = UdpSocket::bind(("0.0.0.0", LOCAL_VIDEO_PORT)).context("bind video port 7070")?;
        Ok(UdpLink { ctrl, video, addr })
    }
}

impl Link for UdpLink {
    fn send_control(&self, frame: &[u8], _period_ms: u8, _failsafe: &[u8]) {
        let _ = self.ctrl.send_to(frame, self.addr);
    }
    fn send_video_port(&self, data: &[u8]) -> Result<()> {
        self.video.send_to(data, self.addr)?;
        Ok(())
    }
    fn recv(&self, timeout: Duration) -> Option<Vec<u8>> {
        let _ = self.video.set_read_timeout(Some(timeout));
        let mut buf = [0u8; 2048];
        self.video.recv_from(&mut buf).ok().map(|(n, _)| buf[..n].to_vec())
    }
    fn describe(&self) -> String {
        format!("udp {}", self.addr)
    }
}
