//! KY UFO "legacy" family (e.g. Kavoid SHX K55, SSID `FLOW_WIFI-xxxx`): drone at 192.168.1.1,
//! video = RTSP (TCP 7070, `/webcam`) with RTP/JPEG over UDP to our port 7070, control = UDP 7099.
//!
//! This state machine handles the UDP side: heartbeat `01 01` every second (the drone answers
//! `[device code, ...]`), RTP/JPEG reassembly, and fly frames `03` + GL 20-byte frame.
//! The RTSP session itself (TCP) runs beside it: see [`crate::rtsp::spawn_session`].

use super::kyufo::{gl_frame, lw};
use super::*;
use crate::rtsp::RtpJpeg;

pub const DEFAULT_DRONE_IP: &str = lw::DRONE_IP;
/// Control frames from 7060 (repeated by the ESP32 bridge, with failsafe); heartbeat, camera
/// commands and RTP on 7070.
pub const PORTS: Ports = Ports { drone: lw::CONTROL_PORT, local_control: 7060, local_video: 7070, single_socket: false };
const FLY_PERIOD: Duration = Duration::from_millis(50);

pub struct KyufoRtspProtocol {
    rtp: RtpJpeg,
    last_hb: Option<Instant>,
    fid: u8,
    telemetry: Telemetry,
    cam_second: bool,
    pending: Vec<Vec<u8>>,
    was_armed: bool,
    // GL takeoff/land share one toggle bit (see kyufo.rs)
    airborne: bool,
    prev_cmds: Commands,
    suppressed: Option<bool>,
    toggle_ok: bool,
    last_reply: Vec<u8>,
}

impl KyufoRtspProtocol {
    pub fn new() -> Self {
        KyufoRtspProtocol {
            rtp: RtpJpeg::default(),
            last_hb: None,
            fid: 0,
            telemetry: Telemetry::default(),
            cam_second: false,
            pending: Vec::new(),
            was_armed: false,
            airborne: false,
            prev_cmds: Commands::default(),
            suppressed: None,
            toggle_ok: true,
            last_reply: Vec::new(),
        }
    }
}

impl Default for KyufoRtspProtocol {
    fn default() -> Self {
        Self::new()
    }
}

/// Device codes 85, 90..=101, 103.. are optical-flow (GL) models (`WifiIdUtils`).
fn is_flow(code: u8) -> bool {
    code == 85 || (90..=101).contains(&code) || code >= 103
}

impl DroneProtocol for KyufoRtspProtocol {
    fn kind(&self) -> DroneKind {
        DroneKind::KyufoRtsp
    }

    fn poll(&mut self, now: Instant) -> Vec<Vec<u8>> {
        let mut out = std::mem::take(&mut self.pending);
        if self.last_hb.is_none_or(|t| now.duration_since(t) >= Duration::from_secs(1)) {
            self.last_hb = Some(now);
            out.push(lw::HEARTBEAT.to_vec());
        }
        out
    }

    fn poll_interval(&self) -> Duration {
        Duration::from_millis(50)
    }

    fn on_packet(&mut self, pkt: &[u8], _now: Instant) -> Vec<Event> {
        if pkt.len() >= 16 && pkt[0] >> 6 == 2 {
            if let Some(jpeg) = self.rtp.push(pkt) {
                self.fid = self.fid.wrapping_add(1);
                return vec![Event::Frame(VideoFrame { frame_id: self.fid, flags: VideoFlags::default(), jpeg })];
            }
            return Vec::new();
        }
        // control-channel reply: [device code, camera-reset mode, screen state, ...]
        self.telemetry.mcu_messages += 1;
        if let Some(&code) = pkt.first() {
            self.telemetry.device_code = Some(code);
        }
        // log every change (physical remote buttons, camera state... show up here)
        if pkt != self.last_reply.as_slice() {
            self.last_reply = pkt.to_vec();
            return vec![Event::Log(format!("[kyufo-rtsp] drone reply {:02x?} (device code {})", pkt, pkt.first().copied().unwrap_or(0)))];
        }
        Vec::new()
    }

    fn control(&mut self, input: ControlIn) -> Option<ControlOut> {
        if !input.armed {
            if self.was_armed {
                self.was_armed = false;
                self.pending.push(lw::CONTROL_OFF.to_vec());
            }
            return None;
        }
        self.was_armed = true;
        let mut c = input.cmds;
        let p = self.prev_cmds;
        if c.emergency_stop && !p.emergency_stop {
            self.airborne = false;
            self.suppressed = None;
        }
        for (now, before, is_land) in [(c.takeoff, p.takeoff, false), (c.land, p.land, true)] {
            if now && !before {
                let consistent = self.airborne == is_land;
                let forced = self.suppressed == Some(is_land);
                self.toggle_ok = consistent || forced;
                if self.toggle_ok {
                    self.airborne = !is_land;
                    self.suppressed = None;
                } else {
                    let what = if is_land { "land" } else { "takeoff" };
                    eprintln!("[kyufo-rtsp] {what} ignored: takeoff/land is one toggle and the drone is believed to be {}. Repeat to force.", if is_land { "on the ground" } else { "flying" });
                    self.suppressed = Some(is_land);
                }
            }
        }
        self.prev_cmds = input.cmds;
        if !self.toggle_ok {
            c.takeoff = false;
            c.land = false;
        }
        let frame = lw::wrap(&gl_frame(input.sticks, c, true));
        let failsafe = lw::wrap(&gl_frame(input.neutral, Commands::default(), true));
        Some(ControlOut { frame, failsafe, period_ms: FLY_PERIOD.as_millis() as u8 })
    }

    fn control_period(&self) -> Duration {
        FLY_PERIOD
    }

    fn camera_switch(&mut self) -> Option<Vec<u8>> {
        self.cam_second = !self.cam_second;
        Some(lw::camera(self.cam_second).to_vec())
    }

    fn video_stop(&self) -> Option<Vec<u8>> {
        None // TEARDOWN is sent by the RTSP session
    }

    fn status(&self) -> ProtoStatus {
        let code = self.telemetry.device_code.unwrap_or(0);
        ProtoStatus {
            variant: "kyufo-rtsp",
            opflow: is_flow(code),
            model_code: code,
            frames_ok: self.rtp.frames,
            frames_dropped: self.rtp.broken,
            remote_photo_presses: 0,
            remote_record_state: false,
            telemetry: self.telemetry,
        }
    }

    fn pulses(&self) -> PulseDurations {
        PulseDurations { command: Duration::from_millis(1000), calibrate: Duration::from_millis(2000), flip: Duration::from_millis(600) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heartbeat_and_fly_frame() {
        let mut p = KyufoRtspProtocol::new();
        let t = Instant::now();
        assert_eq!(p.poll(t), vec![vec![1, 1]]);
        assert!(p.poll(t + Duration::from_millis(500)).is_empty());
        assert_eq!(p.poll(t + Duration::from_millis(1000)), vec![vec![1, 1]]);
        assert!(p.control(ControlIn::default()).is_none());
        let out = p.control(ControlIn { armed: true, ..Default::default() }).unwrap();
        assert_eq!(out.frame.len(), 21);
        assert_eq!(&out.frame[..3], &[3, 0x66, 0x14]);
        p.on_packet(&[0x65, 2, 0x37], t);
        assert!(p.status().opflow);
    }
}
