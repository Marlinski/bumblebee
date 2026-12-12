//! Wire protocol of the RCFPVPro "Decode"/"New" drone family (WiFi 192.168.28.x / .25.x / .24.x).
//!
//! Reverse engineered from RCFPVPro 1.0.86 (com.lg.rcfpvpro):
//!   - control:  r2/h.java (UDP client), MainActivityDecode.x() (checksums)
//!   - video:    r2/i.java, bugly/proguard/l0.java case 4, s2/l.java a() (decrypt + reassembly)
//!
//! Everything goes to the drone at UDP port 7080.
//!   - control frames are sent from local port 7060, every 40 ms (20 ms on some models)
//!   - video is requested from local port 7070; the drone streams MJPEG back to that port

use super::{
    Commands, ControlIn, ControlOut, DroneKind, DroneProtocol, Event, Ports, ProtoStatus, PulseDurations, Sticks,
    VideoFlags, VideoFrame,
};
use std::time::{Duration, Instant};

pub const DRONE_PORT: u16 = 7080;
pub const LOCAL_CONTROL_PORT: u16 = 7060;
pub const LOCAL_VIDEO_PORT: u16 = 7070;

pub const PORTS: Ports =
    Ports { drone: DRONE_PORT, local_control: LOCAL_CONTROL_PORT, local_video: LOCAL_VIDEO_PORT, single_socket: false };

/// Default drone address for the main family.
pub const DEFAULT_DRONE_IP: &str = "192.168.28.1";

pub const VIDEO_START: [u8; 7] = [0xCC, 0x5A, 0x01, 0x82, 0x02, 0x36, 0xB7];
pub const VIDEO_STOP: [u8; 7] = [0xCC, 0x5A, 0x01, 0x82, 0x02, 0x37, 0xB6];
/// Switch camera (front / bottom) on dual-camera models.
pub const CAMERA_SWITCH: [u8; 7] = [0xCC, 0x5A, 0x01, 0x82, 0x02, 0x38, 0xB9];

fn xor(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |a, b| a ^ b)
}

/// Standard 14-byte control frame:
/// `CC 5A 01 83 09 | 66 roll pitch thr yaw flags xor(6..=10) 99 | xor(2..=12)`
pub fn standard_frame(s: Sticks, c: Commands) -> [u8; 14] {
    let mut flags = 0u8;
    if c.takeoff { flags |= 0x01; }
    if c.land { flags |= 0x02; }
    if c.emergency_stop { flags |= 0x04; }
    if c.flip { flags |= 0x08; }
    if c.headless { flags |= 0x10; }
    if c.calibrate_gyro { flags |= 0x80; }
    let mut f = [0xCC, 0x5A, 0x01, 0x83, 0x09, 0x66, s.roll, s.pitch, s.throttle, s.yaw, flags, 0, 0x99, 0];
    f[11] = xor(&f[6..=10]);
    f[13] = xor(&f[2..=12]);
    f
}

/// Optical-flow 26-byte control frame (used when the video header reports the opflow bit):
/// `CC 5A 01 83 15 | 66 14 roll pitch thr yaw flags mode 0*10 xor(7..=22) 99 | xor(2..=24)`
///
/// `mode_base` is 10 for model codes 2/7/9/11/14 and 0 otherwise (see [`opflow_mode_base`]).
pub fn opflow_frame(s: Sticks, c: Commands, mode_base: u8) -> [u8; 26] {
    let mut flags = 0u8;
    // takeoff and land share the same toggle bit in this frame
    if c.takeoff || c.land { flags |= 0x01; }
    if c.emergency_stop { flags |= 0x02; }
    if c.calibrate_gyro { flags |= 0x04; }
    if c.flip { flags |= 0x08; }
    let mut mode = mode_base;
    if c.headless { mode |= 0x01; }
    let mut f = [0u8; 26];
    f[..7].copy_from_slice(&[0xCC, 0x5A, 0x01, 0x83, 0x15, 0x66, 0x14]);
    f[7] = s.roll;
    f[8] = s.pitch;
    f[9] = s.throttle;
    f[10] = s.yaw;
    f[11] = flags;
    f[12] = mode;
    f[23] = xor(&f[7..=22]);
    f[24] = 0x99;
    f[25] = xor(&f[2..=24]);
    f
}

/// Model codes for which the app uses mode byte 10 and a 20 ms send period in opflow mode.
pub fn is_fast_model(model_code: u8) -> bool {
    matches!(model_code, 2 | 7 | 9 | 11 | 14)
}

pub fn opflow_mode_base(model_code: u8) -> u8 {
    if is_fast_model(model_code) { 10 } else { 0 }
}

/// The video "encryption": one byte per packet is inverted.
/// Symmetric, so it also encrypts (used by the simulator).
pub fn video_xor_in_place(pkt: &mut [u8]) {
    let len = pkt.len();
    if len <= 8 {
        return;
    }
    let idx = ((pkt[0] as u64 * pkt[2] as u64 + 10) * 6666) % (len as u64 - 8) + 6;
    pkt[idx as usize] ^= 0xFF;
}

/// Reassembles video packets: `[frame_id, is_last, seq (1-based), flags, payload...]`.
#[derive(Default)]
pub struct VideoAssembler {
    buf: Vec<u8>,
    in_frame: bool,
    last_seq: u8,
    dropping: Option<u8>,
    pub frames_ok: u64,
    pub frames_dropped: u64,
}

impl VideoAssembler {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed one raw UDP packet (still encrypted). Returns a frame when one completes.
    pub fn push(&mut self, raw: &[u8]) -> Option<VideoFrame> {
        if raw.len() < 5 {
            return None;
        }
        let mut pkt = raw.to_vec();
        video_xor_in_place(&mut pkt);
        let (frame_id, is_last, seq, flags) = (pkt[0], pkt[1] == 1, pkt[2], VideoFlags::from_byte(pkt[3]));

        // Packet lost: discard the rest of this frame (same logic as the app).
        if seq != 1 && seq != self.last_seq.wrapping_add(1) {
            if self.dropping != Some(frame_id) {
                self.frames_dropped += 1;
            }
            self.dropping = Some(frame_id);
        }
        self.last_seq = seq;
        if self.dropping == Some(frame_id) {
            self.buf.clear();
            self.in_frame = false;
            return None;
        }
        self.dropping = None;

        if seq == 1 {
            self.buf.clear();
            self.in_frame = true;
        }
        if !self.in_frame {
            return None;
        }
        self.buf.extend_from_slice(&pkt[4..]);
        if !is_last {
            return None;
        }
        self.in_frame = false;
        let jpeg = std::mem::take(&mut self.buf);
        let n = jpeg.len();
        if n >= 1024 && jpeg[..2] == [0xFF, 0xD8] && jpeg[n - 2..] == [0xFF, 0xD9] {
            self.frames_ok += 1;
            Some(VideoFrame { frame_id, flags, jpeg })
        } else {
            self.frames_dropped += 1;
            None
        }
    }
}

/// Split a JPEG into encrypted video packets (simulator side).
pub fn packetize(frame_id: u8, flags: u8, jpeg: &[u8], chunk: usize) -> Vec<Vec<u8>> {
    let chunks: Vec<&[u8]> = jpeg.chunks(chunk).collect();
    let n = chunks.len();
    chunks
        .into_iter()
        .enumerate()
        .map(|(i, c)| {
            let mut p = vec![frame_id, (i + 1 == n) as u8, (i + 1) as u8, flags];
            p.extend_from_slice(c);
            video_xor_in_place(&mut p);
            p
        })
        .collect()
}

/// Validate and decode a control frame (simulator / sniffer side).
pub fn parse_control(f: &[u8]) -> Option<(Sticks, u8)> {
    match f.len() {
        14 if f[..6] == [0xCC, 0x5A, 0x01, 0x83, 0x09, 0x66]
            && f[11] == xor(&f[6..=10])
            && f[13] == xor(&f[2..=12]) =>
        {
            Some((Sticks { roll: f[6], pitch: f[7], throttle: f[8], yaw: f[9] }, f[10]))
        }
        26 if f[..7] == [0xCC, 0x5A, 0x01, 0x83, 0x15, 0x66, 0x14]
            && f[23] == xor(&f[7..=22])
            && f[25] == xor(&f[2..=24]) =>
        {
            Some((Sticks { roll: f[7], pitch: f[8], throttle: f[9], yaw: f[10] }, f[11]))
        }
        _ => None,
    }
}

/// [`DroneProtocol`] for the RCFPV family: what MainActivityDecode does.
#[derive(Default)]
pub struct RcfpvProtocol {
    asm: VideoAssembler,
    last_frame: Option<Instant>,
    last_start: Option<Instant>,
    opflow: bool,
    model_code: u8,
    prev_photo: bool,
    photo_presses: u64,
    record_state: bool,
}

impl RcfpvProtocol {
    fn fast(&self) -> bool {
        self.opflow && is_fast_model(self.model_code)
    }
}

impl DroneProtocol for RcfpvProtocol {
    fn kind(&self) -> DroneKind {
        DroneKind::Rcfpv
    }

    fn poll(&mut self, now: Instant) -> Vec<Vec<u8>> {
        // (Re)request the stream until frames flow.
        let stale = |t: Option<Instant>| t.is_none_or(|t| now.duration_since(t) > Duration::from_secs(1));
        if stale(self.last_frame) && stale(self.last_start) {
            self.last_start = Some(now);
            return vec![VIDEO_START.to_vec()];
        }
        Vec::new()
    }

    fn poll_interval(&self) -> Duration {
        Duration::from_millis(200)
    }

    fn on_packet(&mut self, pkt: &[u8], now: Instant) -> Vec<Event> {
        // Replies from the command port start with 5A CC (optical-flow settings readback).
        if pkt.len() >= 2 && pkt[0] == 0x5A && pkt[1] == 0xCC {
            return vec![Event::Log(format!("settings reply: {:02X?}", pkt))];
        }
        let Some(frame) = self.asm.push(pkt) else { return Vec::new() };
        self.last_frame = Some(now);
        self.opflow = frame.flags.opflow;
        self.model_code = frame.flags.model_code;
        if frame.flags.photo_button && !self.prev_photo {
            self.photo_presses += 1;
        }
        self.prev_photo = frame.flags.photo_button;
        self.record_state = frame.flags.record_button;
        vec![Event::Frame(frame)]
    }

    fn control(&mut self, input: ControlIn) -> Option<ControlOut> {
        if !input.armed {
            return None;
        }
        let (s, c) = (input.sticks, input.cmds);
        // Failsafe = what the ESP32 bridge sends by itself if this program dies.
        // Standard frame: neutral sticks + LAND. Opflow frame: land is a *toggle*
        // (it would take off if already landed), so only neutral sticks = hover in
        // place; after 3 s the bridge stops sending and the drone's own link-loss
        // behaviour applies.
        let (frame, failsafe) = if self.opflow {
            let mb = opflow_mode_base(self.model_code);
            let keep = Commands { headless: c.headless, ..Default::default() };
            (opflow_frame(s, c, mb).to_vec(), opflow_frame(input.neutral, keep, mb).to_vec())
        } else {
            let land = Commands { land: true, headless: c.headless, ..Default::default() };
            (standard_frame(s, c).to_vec(), standard_frame(input.neutral, land).to_vec())
        };
        Some(ControlOut { frame, failsafe, period_ms: if self.fast() { 20 } else { 40 } })
    }

    fn control_period(&self) -> Duration {
        Duration::from_millis(if self.fast() { 20 } else { 40 })
    }

    fn camera_switch(&mut self) -> Option<Vec<u8>> {
        Some(CAMERA_SWITCH.to_vec())
    }

    fn video_stop(&self) -> Option<Vec<u8>> {
        Some(VIDEO_STOP.to_vec())
    }

    fn status(&self) -> ProtoStatus {
        ProtoStatus {
            variant: "rcfpv",
            opflow: self.opflow,
            model_code: self.model_code,
            frames_ok: self.asm.frames_ok,
            frames_dropped: self.asm.frames_dropped,
            remote_photo_presses: self.photo_presses,
            remote_record_state: self.record_state,
            telemetry: Default::default(),
        }
    }

    fn pulses(&self) -> PulseDurations {
        PulseDurations {
            command: Duration::from_millis(1000),
            calibrate: Duration::from_millis(1000),
            flip: Duration::from_millis(600),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idle_frame_matches_app() {
        // MainActivityDecode init: CC 5A 01 83 09 66 80 80 80 80 00 00 99 (0 ^ 116)
        let f = standard_frame(Sticks::default(), Commands::default());
        assert_eq!(f, [0xCC, 0x5A, 0x01, 0x83, 0x09, 0x66, 0x80, 0x80, 0x80, 0x80, 0x00, 0x00, 0x99, 0x74]);
        // also the default buffer in r2/h.java (without checksum filled) shares the same header
    }

    #[test]
    fn takeoff_frame_checksums() {
        let c = Commands { takeoff: true, ..Default::default() };
        let f = standard_frame(Sticks::default(), c);
        assert_eq!(f[10], 0x01);
        assert_eq!(f[11], 0x01);
        assert!(parse_control(&f).is_some());
    }

    #[test]
    fn opflow_frame_roundtrip() {
        let s = Sticks::from_offsets(10, -20, 30, -40);
        let f = opflow_frame(s, Commands { flip: true, headless: true, ..Default::default() }, 10);
        assert_eq!(f[24], 0x99);
        assert_eq!(f[12], 11);
        let (s2, flags) = parse_control(&f).unwrap();
        assert_eq!(s2, s);
        assert_eq!(flags, 0x08);
    }

    #[test]
    fn video_roundtrip() {
        let mut jpeg = vec![0xFF, 0xD8];
        jpeg.extend((0..5000u32).map(|i| (i * 7) as u8));
        jpeg.extend([0xFF, 0xD9]);
        let flags = (3 << 4) | 0x08;
        let mut asm = VideoAssembler::new();
        let mut out = None;
        for p in packetize(42, flags, &jpeg, 1400) {
            out = asm.push(&p).or(out);
        }
        let f = out.expect("frame");
        assert_eq!(f.jpeg, jpeg);
        assert_eq!(f.frame_id, 42);
        assert!(f.flags.opflow);
        assert_eq!(f.flags.model_code, 3);
    }

    #[test]
    fn video_packet_loss_drops_frame() {
        let mut jpeg = vec![0xFF, 0xD8];
        jpeg.extend(std::iter::repeat_n(0x11, 4000));
        jpeg.extend([0xFF, 0xD9]);
        let pkts = packetize(1, 0, &jpeg, 1000);
        let mut asm = VideoAssembler::new();
        for (i, p) in pkts.iter().enumerate() {
            if i == 2 {
                continue;
            }
            assert!(asm.push(p).is_none());
        }
        assert_eq!(asm.frames_dropped, 1);
        // next frame still works
        let ok = packetize(2, 0, &jpeg, 1000).iter().filter_map(|p| asm.push(p)).count();
        assert_eq!(ok, 1);
    }
}
