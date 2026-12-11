//! Wire protocol of the RCFPVPro "Decode"/"New" drone family (WiFi 192.168.28.x / .25.x / .24.x).
//!
//! Reverse engineered from RCFPVPro 1.0.86 (com.lg.rcfpvpro):
//!   - control:  r2/h.java (UDP client), MainActivityDecode.x() (checksums)
//!   - video:    r2/i.java, bugly/proguard/l0.java case 4, s2/l.java a() (decrypt + reassembly)
//!
//! Everything goes to the drone at UDP port 7080.
//!   - control frames are sent from local port 7060, every 40 ms (20 ms on some models)
//!   - video is requested from local port 7070; the drone streams MJPEG back to that port

pub const DRONE_PORT: u16 = 7080;
pub const LOCAL_CONTROL_PORT: u16 = 7060;
pub const LOCAL_VIDEO_PORT: u16 = 7070;

/// Default drone address for the main family.
pub const DEFAULT_DRONE_IP: &str = "192.168.28.1";

/// Sticks are centred at 0x80. Throttle at 0x80 = hold altitude (the drone has altitude hold).
pub const CENTER: u8 = 0x80;

pub const VIDEO_START: [u8; 7] = [0xCC, 0x5A, 0x01, 0x82, 0x02, 0x36, 0xB7];
pub const VIDEO_STOP: [u8; 7] = [0xCC, 0x5A, 0x01, 0x82, 0x02, 0x37, 0xB6];
/// Switch camera (front / bottom) on dual-camera models.
pub const CAMERA_SWITCH: [u8; 7] = [0xCC, 0x5A, 0x01, 0x82, 0x02, 0x38, 0xB9];

/// Command bits. They are encoded differently in the standard and optical-flow frames,
/// so we keep a logical representation and map it when building a frame.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Commands {
    pub takeoff: bool,
    pub land: bool,
    pub emergency_stop: bool,
    pub flip: bool,
    pub calibrate_gyro: bool,
    pub headless: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sticks {
    /// Right stick X: >0x80 = right.
    pub roll: u8,
    /// Right stick Y: >0x80 = forward.
    pub pitch: u8,
    /// Left stick Y: >0x80 = up.
    pub throttle: u8,
    /// Left stick X: rotation.
    pub yaw: u8,
}

impl Default for Sticks {
    fn default() -> Self {
        Sticks { roll: CENTER, pitch: CENTER, throttle: CENTER, yaw: CENTER }
    }
}

impl Sticks {
    /// Build from signed offsets in [-127, 127] around the centre.
    pub fn from_offsets(roll: i32, pitch: i32, throttle: i32, yaw: i32) -> Self {
        let f = |v: i32| (CENTER as i32 + v).clamp(0, 255) as u8;
        Sticks { roll: f(roll), pitch: f(pitch), throttle: f(throttle), yaw: f(yaw) }
    }
}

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

/// Decoded content of the 4th byte of each video packet.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VideoFlags {
    /// Photo button pressed on the physical remote.
    pub photo_button: bool,
    /// Record button state on the physical remote (toggles).
    pub record_button: bool,
    /// Unknown, the app stores it (W0) — probably a dual camera / camera state bit.
    pub bit2: bool,
    /// The drone has an optical flow sensor; it expects 26-byte control frames.
    pub opflow: bool,
    /// "user_code": drone model identifier (high nibble).
    pub model_code: u8,
}

impl VideoFlags {
    pub fn from_byte(b: u8) -> Self {
        VideoFlags {
            photo_button: b & 1 != 0,
            record_button: b & 2 != 0,
            bit2: b & 4 != 0,
            opflow: b & 8 != 0,
            model_code: b >> 4,
        }
    }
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

/// A complete JPEG frame from the drone.
#[derive(Debug, Clone)]
pub struct VideoFrame {
    pub frame_id: u8,
    pub flags: VideoFlags,
    pub jpeg: Vec<u8>,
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
