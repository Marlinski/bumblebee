//! Wire protocol of the drones flown with the "KY UFO" app (cooingdv, com.cooingdv.kyufo).
//!
//! Reverse engineered from KY UFO 1.8.0 (versionCode 60). The app supports two transports
//! and uses whichever answers (see PROTOCOL-KYUFO.md):
//!
//! 1. **BL60x** (implemented here, default): Bouffalo Lab WiFi SoC, drone at 192.168.169.1,
//!    everything over one UDP socket to port 8800. Native code: `libuav_gl.so` (optical-flow
//!    "GL" models) and `libuav_tc.so` ("TC" models), Java glue `com.cooingdv.bl60xmjpeg.UAV`.
//!    Video is MJPEG with the JPEG header stripped, cut in 1 KiB fragments, and the app
//!    acknowledges fragments every ~25 ms. The flight command rides inside those ACKs.
//! 2. **Legacy RTSP family** (192.168.1.1, RTSP 7070 + UDP 7099): frame builders in [`lw`].
//!
//! Layout notes below cite the native functions (Ghidra names) they come from.

use super::jpeg;
use super::{
    Commands, ControlIn, ControlOut, DroneKind, DroneProtocol, Event, Ports, ProtoStatus, PulseDurations, Sticks,
    Telemetry, VideoFlags, VideoFrame,
};
use std::time::{Duration, Instant};

/// `GLJni.nativeStart` / `TCJni.stringFromJNI`: `create_instance(.., "192.168.169.1", "8800")`.
pub const DEFAULT_DRONE_IP: &str = "192.168.169.1";
pub const DRONE_PORT: u16 = 8800;
/// The app binds an ephemeral port; the drone answers to whatever port talked to it.
/// We use a fixed one so the ESP32 bridge can relay it.
pub const LOCAL_PORT: u16 = 7070;

pub const PORTS: Ports = Ports { drone: DRONE_PORT, local_control: LOCAL_PORT, local_video: LOCAL_PORT, single_socket: true };

/// First byte of every app -> drone datagram.
pub const MAGIC_TX: u8 = 0xEF;
/// First byte of every drone -> app datagram (`0x93`, checked as `-0x6d` in the recv thread).
pub const MAGIC_RX: u8 = 0x93;

// Message types (second byte). Bytes 2..4 are always the datagram length (u16 LE).
/// app -> drone: "send me video" (`EF 00 04 00`, every 100 ms until the first fragment).
pub const T_START: u8 = 0x00;
/// drone -> app: one JPEG fragment.
pub const T_FRAG: u8 = 0x01;
/// app -> drone: fragment ACK + flight command. drone -> app (TC): command ACK.
pub const T_ACK: u8 = 0x02;
/// drone -> app: message from the flight MCU. app -> drone: settings write.
pub const T_CTL: u8 = 0x04;
/// app -> drone (TC): ACK of an MCU message. drone -> app (TC): query-info response.
pub const T_CTL_ACK: u8 = 0x08;

pub const START: [u8; 4] = [MAGIC_TX, T_START, 0x04, 0x00];

/// Fragment header size; the JPEG payload follows.
pub const FRAG_HEADER_LEN: usize = 0x38;
/// Payload bytes per fragment (`FUN_0010544c`: fragment i lands at offset i << 10).
pub const FRAG_PAYLOAD: usize = 1024;
/// Max fragments per frame (bitmap of 32 words).
pub const MAX_FRAGS: u32 = 1024;

/// One-byte commands sent through the command channel (`UAV.java`).
pub const CMD_VIDEO_ACTIVE: u8 = 100; // first frame received
pub const CMD_CODE_RECEIVED: u8 = 99; // device code (resolution number) received
pub const CMD_CONTROL_OFF: u8 = 101; // FlyController.setController(false)

const START_PERIOD: Duration = Duration::from_millis(100);
/// build_send_ack is called when more than 24 ms passed since the previous one.
const ACK_PERIOD: Duration = Duration::from_millis(25);
/// The fragment currently being received is not acked if it arrived less than 20 ms ago.
const CURRENT_FRAME_GRACE: Duration = Duration::from_millis(20);
/// No fragment for 3 s: everything is reset and the start request is sent again.
const RESET_AFTER: Duration = Duration::from_secs(3);
/// FlyController.SEND_COMMAND_INTERVAL
const FLY_PERIOD: Duration = Duration::from_millis(50);

/// The two native libraries: same video transport, different ACK layout and fly frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// `libuav_gl.so`, device type 2: optical-flow models, 20-byte fly frame.
    Gl,
    /// `libuav_tc.so`, device type 10: 8-byte fly frame (same layout as the RCFPV standard frame payload).
    Tc,
}

impl Variant {
    /// `handle_mcu_msg_frag` (GL): a fragment whose bytes 0x34/0x35 are not both 1 comes from a
    /// TC device (the GL library reports device type 10 and the app switches libraries).
    pub fn from_cam_status(cam: [u8; 2]) -> Self {
        if cam == [1, 1] { Variant::Gl } else { Variant::Tc }
    }
}

fn le16(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn le32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
fn le64(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}

/// Checks magic + length field; returns the message type.
pub fn rx_type(pkt: &[u8]) -> Option<u8> {
    (pkt.len() >= 4 && pkt[0] == MAGIC_RX && le16(pkt, 2) as usize == pkt.len()).then_some(pkt[1])
}

/// Fragment header (`handle_mcu_msg_frag`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FragHeader {
    /// +0x08: frame sequence number, starts at 1.
    pub seq: u64,
    /// +0x18: drone's base sequence (frames <= base are not acked any more).
    pub base: u64,
    /// +0x20: fragment index (0-based).
    pub index: u32,
    /// +0x24: number of fragments.
    pub count: u32,
    /// +0x28: JPEG body length (entropy-coded data, without header and EOI).
    pub body_len: u32,
    /// +0x2c / +0x2e
    pub width: u16,
    pub height: u16,
    /// +0x30: JPEG quality (5, 10, 25, 50, 75 or 100) -> selects the stripped header.
    pub quality: u8,
    /// +0x34 / +0x35: camera status bytes; both 1 on GL devices.
    pub cam: [u8; 2],
}

pub fn parse_frag(pkt: &[u8]) -> Option<(FragHeader, &[u8])> {
    if rx_type(pkt)? != T_FRAG || pkt.len() < FRAG_HEADER_LEN {
        return None;
    }
    let h = FragHeader {
        seq: le64(pkt, 0x08),
        base: le64(pkt, 0x18),
        index: le32(pkt, 0x20),
        count: le32(pkt, 0x24),
        body_len: le32(pkt, 0x28),
        width: le16(pkt, 0x2c),
        height: le16(pkt, 0x2e),
        quality: pkt[0x30],
        cam: [pkt[0x34], pkt[0x35]],
    };
    Some((h, &pkt[FRAG_HEADER_LEN..]))
}

/// Drone side (simulator).
pub fn build_frag(h: &FragHeader, payload: &[u8]) -> Vec<u8> {
    let mut p = vec![0u8; FRAG_HEADER_LEN];
    p[0] = MAGIC_RX;
    p[1] = T_FRAG;
    p[0x08..0x10].copy_from_slice(&h.seq.to_le_bytes());
    p[0x18..0x20].copy_from_slice(&h.base.to_le_bytes());
    p[0x20..0x24].copy_from_slice(&h.index.to_le_bytes());
    p[0x24..0x28].copy_from_slice(&h.count.to_le_bytes());
    p[0x28..0x2c].copy_from_slice(&h.body_len.to_le_bytes());
    p[0x2c..0x2e].copy_from_slice(&h.width.to_le_bytes());
    p[0x2e..0x30].copy_from_slice(&h.height.to_le_bytes());
    p[0x30] = h.quality;
    p[0x34] = h.cam[0];
    p[0x35] = h.cam[1];
    p.extend_from_slice(payload);
    let n = p.len() as u16;
    p[2..4].copy_from_slice(&n.to_le_bytes());
    p
}

/// MCU control message (`handle_mcu_msg_ctlmsg`): `93 04 len | seq u32 | plen u16 | ? u16 | payload`.
pub fn parse_ctl(pkt: &[u8]) -> Option<(u32, &[u8])> {
    if rx_type(pkt)? != T_CTL || pkt.len() < 12 {
        return None;
    }
    let n = (le16(pkt, 8) as usize).min(pkt.len() - 12);
    Some((le32(pkt, 4), &pkt[12..12 + n]))
}

/// Drone side (simulator).
pub fn build_ctl(seq: u32, payload: &[u8]) -> Vec<u8> {
    let mut p = vec![MAGIC_RX, T_CTL, 0, 0];
    p.extend_from_slice(&seq.to_le_bytes());
    p.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    p.extend_from_slice(&[0, 0]);
    p.extend_from_slice(payload);
    let n = p.len() as u16;
    p[2..4].copy_from_slice(&n.to_le_bytes());
    p
}

/// TC only: the app acknowledges each MCU message with `EF 08 08 00 seq(u32)`.
pub fn ctl_ack(seq: u32) -> [u8; 8] {
    let s = seq.to_le_bytes();
    [MAGIC_TX, T_CTL_ACK, 8, 0, s[0], s[1], s[2], s[3]]
}

// ---------------------------------------------------------------------------------------
// Flight command frames (FlyController.FlyControlTask)

fn xor(b: &[u8]) -> u8 {
    b.iter().fold(0, |a, x| a ^ x)
}

/// The app clamps roll/pitch/yaw to 1..=255 and maps throttle 1 to 0.
fn app_clamp(s: Sticks) -> Sticks {
    Sticks { roll: s.roll.max(1), pitch: s.pitch.max(1), throttle: if s.throttle == 1 { 0 } else { s.throttle }, yaw: s.yaw.max(1) }
}

/// GL (device type != 10) 20-byte frame:
/// `66 14 roll pitch thr yaw F1 F2 00*10 xor(2..=7) 99`.
/// F1: 0x01 takeoff/land (toggle), 0x02 emergency stop, 0x04 gyro calibration, 0x08 flip, 0x10 light.
/// F2: 0x01 headless, 0x02 altitude hold ("fixed height", always on in the app).
pub fn gl_frame(s: Sticks, c: Commands, altitude_hold: bool) -> [u8; 20] {
    let s = app_clamp(s);
    let mut f1 = 0u8;
    if c.takeoff || c.land { f1 |= 0x01; }
    if c.emergency_stop { f1 |= 0x02; }
    if c.calibrate_gyro { f1 |= 0x04; }
    if c.flip { f1 |= 0x08; }
    let mut f2 = 0u8;
    if c.headless { f2 |= 0x01; }
    if altitude_hold { f2 |= 0x02; }
    let mut f = [0u8; 20];
    f[..8].copy_from_slice(&[0x66, 0x14, s.roll, s.pitch, s.throttle, s.yaw, f1, f2]);
    f[18] = xor(&f[2..8]);
    f[19] = 0x99;
    f
}

/// TC (device type 10) 8-byte frame: `66 roll pitch thr yaw F xor(1..=5) 99`.
/// F: 0x01 takeoff, 0x02 land, 0x04 emergency stop, 0x08 flip, 0x10 headless,
/// 0x20 one-key return / unlock, 0x40 light, 0x80 gyro calibration.
pub fn tc_frame(s: Sticks, c: Commands) -> [u8; 8] {
    let s = app_clamp(s);
    let mut f = 0u8;
    if c.takeoff { f |= 0x01; }
    if c.land { f |= 0x02; }
    if c.emergency_stop { f |= 0x04; }
    if c.flip { f |= 0x08; }
    if c.headless { f |= 0x10; }
    if c.calibrate_gyro { f |= 0x80; }
    let mut b = [0x66, s.roll, s.pitch, s.throttle, s.yaw, f, 0, 0x99];
    b[6] = xor(&b[1..6]);
    b
}

/// Decode a fly frame (simulator side). Returns sticks and the flag byte(s) (F1 | F2 << 8 for GL).
pub fn parse_fly(cmd: &[u8]) -> Option<(Sticks, u16)> {
    match cmd.len() {
        20 if cmd[0] == 0x66 && cmd[1] == 0x14 && cmd[19] == 0x99 && cmd[18] == xor(&cmd[2..8]) => {
            Some((Sticks { roll: cmd[2], pitch: cmd[3], throttle: cmd[4], yaw: cmd[5] }, cmd[6] as u16 | (cmd[7] as u16) << 8))
        }
        8 if cmd[0] == 0x66 && cmd[7] == 0x99 && cmd[6] == xor(&cmd[1..6]) => {
            Some((Sticks { roll: cmd[1], pitch: cmd[2], throttle: cmd[3], yaw: cmd[4] }, cmd[5] as u16))
        }
        _ => None,
    }
}

// ---------------------------------------------------------------------------------------
// ACK (build_send_ack)

/// Status of one frame in an ACK entry.
pub const ACK_RECEIVING: u32 = 0;
pub const ACK_COMPLETE: u32 = 1;
pub const ACK_LOST: u32 = 3;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AckEntry {
    pub seq: u64,
    pub status: u32,
    /// Received-fragment bitmap (bit i of word i/32 = fragment i). Empty for LOST entries.
    pub bitmap: Vec<u32>,
}

impl AckEntry {
    fn lost(seq: u64) -> Self {
        AckEntry { seq, status: ACK_LOST, bitmap: Vec::new() }
    }
    fn encode(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.seq.to_le_bytes());
        out.extend_from_slice(&self.status.to_le_bytes());
        out.extend_from_slice(&(16 + 4 * self.bitmap.len() as u32).to_le_bytes());
        for w in &self.bitmap {
            out.extend_from_slice(&w.to_le_bytes());
        }
    }
}

/// Offsets of the ACK fields that differ between the two libraries.
struct AckLayout {
    cmd_seq: usize,
    cmd_len: Option<usize>,
    cmd_data: usize,
    cmd_max: usize,
    qpara: usize,
    entries: usize,
    trailing: usize,
}

const GL_ACK: AckLayout = AckLayout { cmd_seq: 0x0c, cmd_len: Some(0x10), cmd_data: 0x12, cmd_max: 64, qpara: 0x52, entries: 0x58, trailing: 0 };
// libuav_tc computes the length from 8 bytes before the buffer: 8 extra zero bytes are sent.
const TC_ACK: AckLayout = AckLayout { cmd_seq: 0x0c, cmd_len: None, cmd_data: 0x10, cmd_max: 8, qpara: 0x18, entries: 0x20, trailing: 8 };

fn layout(v: Variant) -> &'static AckLayout {
    match v {
        Variant::Gl => &GL_ACK,
        Variant::Tc => &TC_ACK,
    }
}

/// `EF 02 len | 02 02 00 01 | n_entries | .. | cmd_seq u32 | [cmd_len u16] cmd | qpara[4] cam | entries`
/// `cmd` = (sequence, bytes); it is repeated in every ACK until a new command replaces it.
pub fn build_ack(v: Variant, entries: &[AckEntry], cmd: Option<(u32, &[u8])>, qpara: [u8; 4], cam: u8) -> Vec<u8> {
    let l = layout(v);
    let mut b = vec![0u8; l.entries];
    b[0] = MAGIC_TX;
    b[1] = T_ACK;
    b[4..8].copy_from_slice(&[2, 2, 0, 1]);
    b[8] = entries.len() as u8;
    if let Some((seq, data)) = cmd {
        let n = data.len().min(l.cmd_max);
        b[l.cmd_seq..l.cmd_seq + 4].copy_from_slice(&seq.to_le_bytes());
        if let Some(o) = l.cmd_len {
            b[o..o + 2].copy_from_slice(&(n as u16).to_le_bytes());
        }
        b[l.cmd_data..l.cmd_data + n].copy_from_slice(&data[..n]);
    }
    b[l.qpara..l.qpara + 4].copy_from_slice(&qpara);
    b[l.qpara + 4] = cam;
    for e in entries {
        e.encode(&mut b);
    }
    b.resize(b.len() + l.trailing, 0);
    let n = b.len() as u16;
    b[2..4].copy_from_slice(&n.to_le_bytes());
    b
}

/// Decoded ACK (simulator side).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ack {
    pub entries: Vec<AckEntry>,
    pub cmd_seq: u32,
    pub cmd: Vec<u8>,
    pub qpara: [u8; 4],
    pub cam: u8,
}

pub fn parse_ack(v: Variant, pkt: &[u8]) -> Option<Ack> {
    let l = layout(v);
    if pkt.len() < l.entries || pkt[0] != MAGIC_TX || pkt[1] != T_ACK || le16(pkt, 2) as usize != pkt.len() {
        return None;
    }
    let n = pkt[8] as usize;
    let cmd_seq = le32(pkt, l.cmd_seq);
    let cmd_len = match l.cmd_len {
        Some(o) => (le16(pkt, o) as usize).min(l.cmd_max),
        None => l.cmd_max,
    };
    let cmd = if cmd_seq != 0 { pkt[l.cmd_data..l.cmd_data + cmd_len].to_vec() } else { Vec::new() };
    let mut entries = Vec::with_capacity(n);
    let mut o = l.entries;
    for _ in 0..n {
        if o + 16 > pkt.len() {
            return None;
        }
        let (seq, status, len) = (le64(pkt, o), le32(pkt, o + 8), le32(pkt, o + 12) as usize);
        if len < 16 || o + len > pkt.len() {
            return None;
        }
        let bitmap = (o + 16..o + len).step_by(4).map(|i| le32(pkt, i)).collect();
        entries.push(AckEntry { seq, status, bitmap });
        o += len;
    }
    let q = l.qpara;
    Some(Ack { entries, cmd_seq, cmd, qpara: [pkt[q], pkt[q + 1], pkt[q + 2], pkt[q + 3]], cam: pkt[q + 4] })
}

// ---------------------------------------------------------------------------------------
// Frame reassembly (handle_mcu_msg_frag + build_send_ack state), 4 slots indexed by (seq-1) & 3.

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum SlotState {
    #[default]
    Empty,
    Receiving,
    /// All fragments received, waiting for in-order delivery.
    Complete,
    Delivered,
}

#[derive(Default)]
struct Slot {
    state: SlotState,
    seq: u64,
    count: u32,
    body_len: u32,
    width: u16,
    height: u16,
    quality: u8,
    bits: [u32; 32],
    body: Vec<u8>,
}

impl Slot {
    fn words(&self) -> usize {
        self.count.div_ceil(32) as usize
    }
    fn complete(&self) -> bool {
        (0..self.count).all(|i| self.bits[i as usize / 32] >> (i % 32) & 1 == 1)
    }
}

/// A reassembled frame (JPEG header rebuilt).
#[derive(Debug, Clone)]
pub struct Assembled {
    pub seq: u64,
    pub quality: u8,
    pub width: u16,
    pub height: u16,
    pub jpeg: Vec<u8>,
}

pub struct FrameAssembler {
    slots: [Slot; 4],
    /// Last `base` announced by the drone.
    drone_base: u64,
    max_seq: u64,
    next_deliver: u64,
    last_slot: usize,
}

impl Default for FrameAssembler {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameAssembler {
    pub fn new() -> Self {
        FrameAssembler { slots: Default::default(), drone_base: 0, max_seq: 0, next_deliver: 1, last_slot: 0 }
    }

    /// Highest frame sequence seen.
    pub fn max_seq(&self) -> u64 {
        self.max_seq
    }

    /// Slot of the most recent fragment.
    pub fn last_slot(&self) -> usize {
        self.last_slot
    }

    pub fn push(&mut self, h: &FragHeader, payload: &[u8]) -> Vec<Assembled> {
        if h.count == 0 || h.count > MAX_FRAGS || h.index >= h.count || h.seq == 0 {
            return Vec::new();
        }
        self.drone_base = h.base;
        self.max_seq = self.max_seq.max(h.seq);
        let si = ((h.seq - 1) & 3) as usize;
        self.last_slot = si;
        let slot = &mut self.slots[si];
        match slot.state {
            SlotState::Empty | SlotState::Delivered => {
                // A new frame may only replace the one 4 sequence numbers earlier.
                if !(slot.seq == h.seq.wrapping_sub(4) || (slot.seq == 0 && h.seq <= 4)) {
                    return Vec::new();
                }
                *slot = Slot {
                    state: SlotState::Receiving,
                    seq: h.seq,
                    count: h.count,
                    body_len: h.body_len,
                    width: h.width,
                    height: h.height,
                    quality: h.quality,
                    bits: [u32::MAX; 32],
                    body: vec![0; h.count as usize * FRAG_PAYLOAD],
                };
                // bits of fragments that exist start cleared; the rest of the last word stays 1
                for i in 0..h.count {
                    slot.bits[i as usize / 32] &= !(1 << (i % 32));
                }
            }
            SlotState::Receiving if slot.seq == h.seq => {}
            _ => return Vec::new(),
        }
        slot.bits[h.index as usize / 32] |= 1 << (h.index % 32);
        let n = if h.index + 1 == slot.count {
            match slot.body_len as usize & (FRAG_PAYLOAD - 1) {
                0 => FRAG_PAYLOAD,
                r => r,
            }
        } else {
            FRAG_PAYLOAD
        }
        .min(payload.len());
        let off = h.index as usize * FRAG_PAYLOAD;
        slot.body[off..off + n].copy_from_slice(&payload[..n]);
        if !slot.complete() {
            return Vec::new();
        }
        slot.state = SlotState::Complete;
        self.deliver()
    }

    /// In-order delivery of complete frames.
    fn deliver(&mut self) -> Vec<Assembled> {
        let mut out = Vec::new();
        loop {
            let si = ((self.next_deliver - 1) & 3) as usize;
            let s = &mut self.slots[si];
            if s.state != SlotState::Complete || s.seq != self.next_deliver {
                return out;
            }
            s.state = SlotState::Delivered;
            let body_len = (s.body_len as usize).min(s.body.len());
            let mut jpeg = jpeg::header(s.quality, s.width, s.height);
            jpeg.extend_from_slice(&s.body[..body_len]);
            jpeg.extend_from_slice(&[0xFF, 0xD9]);
            out.push(Assembled { seq: s.seq, quality: s.quality, width: s.width, height: s.height, jpeg });
            self.next_deliver += 1;
        }
    }

    /// ACK entries, as `build_send_ack` computes them. `current` = slot still receiving
    /// fragments right now (not acked yet); `None` = idle, which may add a "special" entry
    /// asking again for the next frame to deliver.
    pub fn ack_entries(&self, current: Option<usize>) -> Vec<AckEntry> {
        let mut out = Vec::new();
        for (i, s) in self.slots.iter().enumerate() {
            if Some(i) == current {
                continue;
            }
            let i = i as u64;
            if self.max_seq.wrapping_sub(s.seq) > 4 || (s.state == SlotState::Empty && i + 1 < self.max_seq) {
                // the frame that should be in this slot never arrived
                out.push(AckEntry::lost(if s.seq != 0 { s.seq + 4 } else { i + 1 }));
            } else if self.drone_base < s.seq {
                let status = match s.state {
                    SlotState::Empty => continue,
                    SlotState::Receiving => ACK_RECEIVING,
                    SlotState::Complete | SlotState::Delivered => ACK_COMPLETE,
                };
                out.push(AckEntry { seq: s.seq, status, bitmap: s.bits[..s.words()].to_vec() });
            }
        }
        if current.is_none() && out.iter().all(|e| matches!(e.status, 1 | 2)) {
            out.push(AckEntry::lost(self.next_deliver));
        }
        out
    }
}

// ---------------------------------------------------------------------------------------
// MCU messages

/// What an MCU message means (`UAV.picMessage`, `DeviceGLFragment` / `DeviceBLFragment` `onReceiver`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum McuMsg {
    /// "Resolution number" / model code (e.g. 90..106 = optical-flow models, WifiIdUtils).
    DeviceCode(u8),
    /// Photo button on the physical remote.
    RemotePhoto,
    /// Record button on the physical remote.
    RemoteRecord,
    /// Remote state message without a button event.
    RemoteIdle,
    Unknown,
}

/// Codes `WifiIdUtils.isSupport` accepts.
pub fn is_known_device_code(c: u8) -> bool {
    matches!(c, 3 | 5 | 9 | 11 | 12 | 19 | 20 | 21 | 23 | 24 | 31 | 45 | 51 | 63..=67 | 72 | 85 | 90..=101 | 103..=106)
}

/// Optical-flow models (`WifiIdUtils.isGL`).
pub fn is_flow_code(c: u8) -> bool {
    c == 85 || (90..=101).contains(&c) || c == 103
}

pub fn decode_mcu(v: Variant, p: &[u8]) -> McuMsg {
    match v {
        Variant::Tc => match p.first() {
            Some(77) => McuMsg::RemotePhoto,
            Some(88) => McuMsg::RemoteRecord,
            Some(&c) => McuMsg::DeviceCode(c),
            None => McuMsg::Unknown,
        },
        Variant::Gl => {
            if p.len() < 2 {
                return McuMsg::Unknown;
            }
            if p[1] != 0x66 {
                return if is_known_device_code(p[1]) { McuMsg::DeviceCode(p[1]) } else { McuMsg::Unknown };
            }
            if p.len() < 6 {
                return McuMsg::Unknown;
            }
            let (a, b) = match p[2] {
                0 if p.len() >= 11 => ((p[3], p[10]) == (1, 1), (p[3], p[10]) == (2, 2)),
                42 => (p[3] == 1, p[3] == 2),
                _ if p.len() == 11 || p.len() == 16 => (p[5] == 2, p[5] == 4),
                _ => return McuMsg::Unknown,
            };
            if a {
                McuMsg::RemotePhoto
            } else if b {
                McuMsg::RemoteRecord
            } else {
                McuMsg::RemoteIdle
            }
        }
    }
}

// ---------------------------------------------------------------------------------------
// The protocol state machine (what UAV + GLJni/TCJni + FlyController do together)

pub struct KyufoProtocol {
    asm: FrameAssembler,
    variant: Option<Variant>,
    /// First fragment received (`instance+0x174`): ACKs flow, commands are accepted.
    streaming: bool,
    last_start: Option<Instant>,
    last_ack: Option<Instant>,
    last_frag: Option<Instant>,
    cmd_seq: u32,
    cmd: Option<Vec<u8>>,
    sent_active: bool,
    oneshot_acks_left: u8,
    code_sent: bool,
    qpara: [u8; 4],
    qpara_set: bool,
    cam: u8,
    was_armed: bool,
    prev_cmds: Commands,
    /// Our belief: the drone is flying (GL toggle guard).
    airborne: bool,
    /// The current takeoff/land pulse may be sent.
    toggle_ok: bool,
    /// A takeoff (false) / land (true) was just suppressed: the next identical press is sent.
    suppressed: Option<bool>,
    pending_ctl_acks: Vec<u32>,
    frames_ok: u64,
    lost_reported: u64,
    last_lost: u64,
    photo_down: bool,
    photo_presses: u64,
    record_state: bool,
    telemetry: Telemetry,
    last_mcu: Vec<u8>,
}

impl Default for KyufoProtocol {
    fn default() -> Self {
        Self::new()
    }
}

/// `create_instance`: QPara default 0x4b233219 (GL; TC starts at 0).
const QPARA_DEFAULT_GL: [u8; 4] = [25, 50, 35, 75];
/// `MjpegThread`: `UAV.setQPara(50, 50, 25, 50)` once a 640-wide GL frame is shown.
const QPARA_640_GL: [u8; 4] = [50, 50, 25, 50];
/// ACKs that carry a one-byte app command before fly frames take over again.
const ONESHOT_ACKS: u8 = 3;

impl KyufoProtocol {
    pub fn new() -> Self {
        KyufoProtocol {
            asm: FrameAssembler::new(),
            variant: None,
            streaming: false,
            last_start: None,
            last_ack: None,
            last_frag: None,
            cmd_seq: 0,
            cmd: None,
            sent_active: false,
            oneshot_acks_left: 0,
            code_sent: false,
            qpara: QPARA_DEFAULT_GL,
            qpara_set: false,
            cam: 0,
            was_armed: false,
            prev_cmds: Commands::default(),
            airborne: false,
            toggle_ok: true,
            suppressed: None,
            pending_ctl_acks: Vec::new(),
            frames_ok: 0,
            lost_reported: 0,
            last_lost: 0,
            photo_down: false,
            photo_presses: 0,
            record_state: false,
            telemetry: Telemetry::default(),
            last_mcu: Vec::new(),
        }
    }

    pub fn variant(&self) -> Option<Variant> {
        self.variant
    }

    /// `mjpeg_ndk_command_send`: refused until the stream runs.
    fn send_command(&mut self, data: &[u8]) -> bool {
        if !self.streaming {
            return false;
        }
        self.cmd_seq = self.cmd_seq.wrapping_add(1);
        self.cmd = Some(data.to_vec());
        // one-byte app commands (100/99/101) ride in a few ACKs before a fly frame may replace them
        self.oneshot_acks_left = if data.len() == 1 { ONESHOT_ACKS } else { 0 };
        true
    }

    fn reset(&mut self) {
        let (cam, frames_ok, lost, photos, rec, tel) =
            (self.cam, self.frames_ok, self.lost_reported, self.photo_presses, self.record_state, self.telemetry);
        let (was_armed, prev_cmds, airborne, toggle_ok, suppressed, variant) =
            (self.was_armed, self.prev_cmds, self.airborne, self.toggle_ok, self.suppressed, self.variant);
        *self = KyufoProtocol::new();
        self.was_armed = was_armed;
        self.prev_cmds = prev_cmds;
        self.airborne = airborne;
        self.toggle_ok = toggle_ok;
        self.suppressed = suppressed;
        self.variant = variant;
        self.cam = cam;
        self.frames_ok = frames_ok;
        self.lost_reported = lost;
        self.photo_presses = photos;
        self.record_state = rec;
        self.telemetry = tel;
    }

    fn ack(&mut self, now: Instant) -> Vec<u8> {
        let v = self.variant.unwrap_or(Variant::Gl);
        let current = self.last_frag.filter(|t| now.duration_since(*t) < CURRENT_FRAME_GRACE).map(|_| self.asm.last_slot());
        let entries = self.asm.ack_entries(current);
        for e in &entries {
            // count frames the drone sent but we never got (not the idle "send next" entry)
            if e.status == ACK_LOST && e.seq > self.last_lost && e.seq <= self.asm.max_seq() {
                self.last_lost = e.seq;
                self.lost_reported += 1;
            }
        }
        self.oneshot_acks_left = self.oneshot_acks_left.saturating_sub(1);
        let cmd = self.cmd.as_deref().map(|c| (self.cmd_seq, c));
        build_ack(v, &entries, cmd, self.qpara, self.cam)
    }
}

impl DroneProtocol for KyufoProtocol {
    fn kind(&self) -> DroneKind {
        DroneKind::Kyufo
    }

    fn poll(&mut self, now: Instant) -> Vec<Vec<u8>> {
        let mut out: Vec<Vec<u8>> = self.pending_ctl_acks.drain(..).map(|s| ctl_ack(s).to_vec()).collect();
        if self.streaming && self.last_frag.is_some_and(|t| now.duration_since(t) > RESET_AFTER) {
            self.reset();
        }
        if !self.streaming {
            if self.last_start.is_none_or(|t| now.duration_since(t) >= START_PERIOD) {
                self.last_start = Some(now);
                out.push(START.to_vec());
            }
        } else if self.last_ack.is_none_or(|t| now.duration_since(t) >= ACK_PERIOD) {
            self.last_ack = Some(now);
            out.push(self.ack(now));
        }
        out
    }

    fn poll_interval(&self) -> Duration {
        Duration::from_millis(5)
    }

    fn on_packet(&mut self, pkt: &[u8], now: Instant) -> Vec<Event> {
        match rx_type(pkt) {
            Some(T_FRAG) => {
                let Some((h, payload)) = parse_frag(pkt) else { return Vec::new() };
                let v = *self.variant.get_or_insert(Variant::from_cam_status(h.cam));
                self.streaming = true;
                self.last_frag = Some(now);
                let frames = self.asm.push(&h, payload);
                let mut ev = Vec::new();
                for f in frames {
                    self.frames_ok += 1;
                    if !self.sent_active {
                        self.sent_active = true;
                        self.send_command(&[CMD_VIDEO_ACTIVE]);
                    }
                    if v == Variant::Gl && f.width == 640 && !self.qpara_set {
                        self.qpara_set = true;
                        self.qpara = QPARA_640_GL;
                    }
                    let flags = VideoFlags { opflow: v == Variant::Gl, ..Default::default() };
                    ev.push(Event::Frame(VideoFrame { frame_id: f.seq as u8, flags, jpeg: f.jpeg }));
                }
                if v == Variant::Tc && !self.qpara_set {
                    self.qpara = [0; 4];
                }
                ev
            }
            Some(T_CTL) => {
                let Some((seq, p)) = parse_ctl(pkt) else { return Vec::new() };
                let v = self.variant.unwrap_or(Variant::Gl);
                if v == Variant::Tc {
                    self.pending_ctl_acks.push(seq);
                }
                self.telemetry.mcu_messages += 1;
                let mut ev = Vec::new();
                if p != self.last_mcu.as_slice() {
                    ev.push(Event::Log(format!("MCU message: {:02X?}", p)));
                    self.last_mcu = p.to_vec();
                }
                match decode_mcu(v, p) {
                    McuMsg::DeviceCode(c) => {
                        if self.telemetry.device_code != Some(c) || !self.code_sent {
                            self.telemetry.device_code = Some(c);
                            // refused before the first fragment: retried on the next message
                            self.code_sent = self.send_command(&[CMD_CODE_RECEIVED]);
                        }
                        self.photo_down = false;
                    }
                    McuMsg::RemotePhoto => {
                        if !self.photo_down {
                            self.photo_presses += 1;
                        }
                        self.photo_down = true;
                    }
                    McuMsg::RemoteRecord => {
                        self.record_state = !self.record_state;
                        self.photo_down = false;
                    }
                    McuMsg::RemoteIdle | McuMsg::Unknown => self.photo_down = false,
                }
                ev
            }
            Some(T_ACK) => Vec::new(), // TC: drone acknowledges our command
            Some(t) => vec![Event::Log(format!("unknown message type {t:#04x}: {:02X?}", &pkt[..pkt.len().min(32)]))],
            None => vec![Event::Log(format!("unexpected datagram ({} bytes): {:02X?}", pkt.len(), &pkt[..pkt.len().min(16)]))],
        }
    }

    fn control(&mut self, input: ControlIn) -> Option<ControlOut> {
        if input.armed {
            self.was_armed = true;
            let mut c = input.cmds;
            let gl = self.variant.unwrap_or(Variant::Gl) == Variant::Gl;
            // GL: takeoff and land are the same *toggle* bit. Track whether we believe the
            // drone is flying and drop a toggle that would do the opposite of what was asked
            // (e.g. `land` on the ground = takeoff). Our belief can be wrong (physical remote),
            // so pressing the same command again right after a suppressed one forces it.
            // Emergency stop always goes through.
            let p = self.prev_cmds;
            if c.emergency_stop && !p.emergency_stop {
                self.airborne = false;
                self.suppressed = None;
            }
            for (now, before, is_land) in [(c.takeoff, p.takeoff, false), (c.land, p.land, true)] {
                if now && !before {
                    let consistent = self.airborne == is_land;
                    let forced = self.suppressed == Some(is_land);
                    self.toggle_ok = !gl || consistent || forced;
                    if self.toggle_ok {
                        self.airborne = !is_land;
                        self.suppressed = None;
                    } else {
                        let what = if is_land { "land" } else { "takeoff" };
                        eprintln!("[kyufo] {what} ignored: the drone is believed to be {} and takeoff/land is a toggle on this model. Repeat to force.", if is_land { "on the ground" } else { "flying" });
                        self.suppressed = Some(is_land);
                    }
                }
            }
            self.prev_cmds = input.cmds;
            if !self.toggle_ok {
                c.takeoff = false;
                c.land = false;
            }
            let frame = match self.variant.unwrap_or(Variant::Gl) {
                Variant::Gl => gl_frame(input.sticks, c, true).to_vec(),
                Variant::Tc => tc_frame(input.sticks, c).to_vec(),
            };
            if self.oneshot_acks_left == 0 {
                self.send_command(&frame);
            }
        } else if self.was_armed {
            self.was_armed = false;
            self.send_command(&[CMD_CONTROL_OFF]);
        }
        // The command rides in the next ACK (see `poll`); nothing to send on its own.
        None
    }

    fn control_period(&self) -> Duration {
        FLY_PERIOD
    }

    fn camera_switch(&mut self) -> Option<Vec<u8>> {
        // mjpeg_ndk_set_active_camera_index: the index is a field of every ACK
        self.cam ^= 1;
        None
    }

    fn video_stop(&self) -> Option<Vec<u8>> {
        None // the app simply stops acknowledging
    }

    fn status(&self) -> ProtoStatus {
        ProtoStatus {
            variant: match self.variant {
                None => "kyufo",
                Some(Variant::Gl) => "kyufo-gl",
                Some(Variant::Tc) => "kyufo-tc",
            },
            opflow: self.variant == Some(Variant::Gl) || self.telemetry.device_code.is_some_and(is_flow_code),
            model_code: self.telemetry.device_code.unwrap_or(0),
            frames_ok: self.frames_ok,
            frames_dropped: self.lost_reported,
            remote_photo_presses: self.photo_presses,
            remote_record_state: self.record_state,
            telemetry: self.telemetry,
        }
    }

    fn pulses(&self) -> PulseDurations {
        PulseDurations {
            command: Duration::from_millis(1000),
            // FlyController.setGyroCorrection: 2 s
            calibrate: Duration::from_millis(2000),
            // setCircleTurnEnd: SEND_COMMAND_INTERVAL * 12
            flip: Duration::from_millis(600),
        }
    }
}

// ---------------------------------------------------------------------------------------

/// Legacy family of the same app (Wi-Fi camera modules at 192.168.1.1, SSIDs
/// `HD-720P-*`, `HD-FPV-*`, `HD720-*`, `FHD-*`): video over RTSP, commands over UDP 7099
/// (`UdpClient`, `SocketClient`, `Config`). Frame builders only; not wired to a transport.
pub mod lw {

    pub const DRONE_IP: &str = "192.168.1.1";
    pub const CONTROL_PORT: u16 = 7099;
    /// `Config.PREVIEW_ADDRESS`
    pub const RTSP_URL: &str = "rtsp://192.168.1.1:7070/webcam";
    /// Sent every second (`HeartBeatTask`); the drone answers `[device code, camera reset mode, screen]`.
    pub const HEARTBEAT: [u8; 2] = [1, 1];
    /// `FlyController.setController(false)`
    pub const CONTROL_OFF: [u8; 2] = [8, 1];
    /// `SocketClient.switchCamera`: `[6, 2]` = second camera, `[6, 1]` = first.
    pub fn camera(second: bool) -> [u8; 2] {
        [6, if second { 2 } else { 1 }]
    }
    /// Fly frame wrapped for UDP 7099: `03` + GL 20-byte frame or TC 8-byte frame.
    pub fn wrap(frame: &[u8]) -> Vec<u8> {
        let mut v = vec![3];
        v.extend_from_slice(frame);
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idle_fly_frames_match_app() {
        // FlyController init: all sticks 128, no flags, GL fixed-height bit set by initFixHeight.
        let gl = gl_frame(Sticks::default(), Commands::default(), true);
        assert_eq!(gl, [0x66, 0x14, 0x80, 0x80, 0x80, 0x80, 0x00, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02, 0x99]);
        let tc = tc_frame(Sticks::default(), Commands::default());
        assert_eq!(tc, [0x66, 0x80, 0x80, 0x80, 0x80, 0x00, 0x00, 0x99]);
        assert_eq!(lw::wrap(&tc)[..2], [3, 0x66]);
        let c = Commands { takeoff: true, calibrate_gyro: true, ..Default::default() };
        assert_eq!(tc_frame(Sticks::default(), c)[5..7], [0x81, 0x81]);
        let (s, f) = parse_fly(&gl_frame(Sticks::from_offsets(10, -20, 0, 5), Commands { flip: true, headless: true, ..Default::default() }, true)).unwrap();
        assert_eq!((s.roll, s.pitch, f), (138, 108, 0x08 | 0x0300));
        // app clamping: 0 -> 1 on roll/pitch/yaw, throttle 1 -> 0
        let s = Sticks { roll: 0, pitch: 0, throttle: 1, yaw: 0 };
        assert_eq!(tc_frame(s, Commands::default())[1..5], [1, 1, 0, 1]);
    }

    #[test]
    fn start_and_ctl_ack_bytes() {
        // TCJni/GLJni timer thread: `auStack_80[0] = 0x400ef; sendto(.., 4, ..)`
        assert_eq!(START, [0xEF, 0x00, 0x04, 0x00]);
        // libuav_tc handle_mcu_msg_ctlmsg: local_40 = 0x808ef | seq << 32
        assert_eq!(ctl_ack(0x01020304), [0xEF, 0x08, 0x08, 0x00, 0x04, 0x03, 0x02, 0x01]);
    }

    #[test]
    fn ack_layouts() {
        let e = [AckEntry { seq: 7, status: ACK_RECEIVING, bitmap: vec![0xFFFF_FFF5] }, AckEntry::lost(5)];
        let gl = build_ack(Variant::Gl, &e, Some((3, &[100])), QPARA_DEFAULT_GL, 1);
        assert_eq!(&gl[..9], &[0xEF, 0x02, 0x58 + 20 + 16, 0, 2, 2, 0, 1, 2]);
        assert_eq!(&gl[0x0c..0x13], &[3, 0, 0, 0, 1, 0, 100]);
        assert_eq!(&gl[0x52..0x57], &[0x19, 0x32, 0x23, 0x4b, 1]);
        assert_eq!(&gl[0x58..0x58 + 16], &[7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 20, 0, 0, 0]);
        assert_eq!(&gl[0x58 + 20 + 8..0x58 + 20 + 16], &[3, 0, 0, 0, 16, 0, 0, 0]);
        let a = parse_ack(Variant::Gl, &gl).unwrap();
        assert_eq!((a.entries.as_slice(), a.cmd.as_slice(), a.cam), (&e[..], &[100u8][..], 1));

        let fly = tc_frame(Sticks::default(), Commands::default());
        let tc = build_ack(Variant::Tc, &e[1..], Some((9, &fly)), [0; 4], 0);
        // 0x20 header + 16 entry + 8 trailing zero bytes (length computed from sp+0x28)
        assert_eq!(tc.len(), 0x20 + 16 + 8);
        assert_eq!(le16(&tc, 2) as usize, tc.len());
        assert_eq!(&tc[0x10..0x18], &fly);
        let a = parse_ack(Variant::Tc, &tc).unwrap();
        assert_eq!((a.cmd_seq, a.cmd.as_slice(), a.entries.len()), (9, &fly[..], 1));
    }

    fn frags(seq: u64, base: u64, body: &[u8], quality: u8) -> Vec<Vec<u8>> {
        let count = body.len().div_ceil(FRAG_PAYLOAD) as u32;
        body.chunks(FRAG_PAYLOAD)
            .enumerate()
            .map(|(i, c)| {
                let h = FragHeader { seq, base, index: i as u32, count, body_len: body.len() as u32, width: TW, height: TH, quality, cam: [1, 1] };
                build_frag(&h, c)
            })
            .collect()
    }

    const TW: u16 = 128;
    const TH: u16 = 64;

    /// Noisy image: its scan spans several 1 KiB fragments.
    fn test_jpeg() -> Vec<u8> {
        let mut x = 12345u32;
        let rgb: Vec<u8> = (0..TW as usize * TH as usize * 3)
            .map(|_| {
                x = x.wrapping_mul(1103515245).wrapping_add(12345);
                (x >> 16) as u8
            })
            .collect();
        jpeg::encode_444(&rgb, TW, TH, 50)
    }

    #[test]
    fn reassembly_out_of_order_and_ack_bitmap() {
        let jpeg = test_jpeg();
        let body = &jpeg[jpeg::HEADER_LEN..jpeg.len() - 2];
        let mut asm = FrameAssembler::new();
        let mut pk = frags(1, 0, body, 50);
        assert!(pk.len() >= 2, "test body must span several fragments");
        let last = pk.pop().unwrap();
        for p in pk.iter().rev() {
            let (h, d) = parse_frag(p).unwrap();
            assert!(asm.push(&h, d).is_empty());
        }
        // missing the last fragment: entry is RECEIVING with that bit clear
        let e = asm.ack_entries(None);
        assert_eq!(e[0].seq, 1);
        assert_eq!(e[0].status, ACK_RECEIVING);
        let n = pk.len() as u32 + 1;
        assert_eq!(e[0].bitmap[0] >> (n - 1) & 1, 0);
        assert_eq!(e[0].bitmap[0] >> n & 1, 1, "bits past the last fragment stay set");
        let (h, d) = parse_frag(&last).unwrap();
        let out = asm.push(&h, d);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].jpeg, jpeg);
        // duplicate fragment of a delivered frame is ignored
        assert!(asm.push(&h, d).is_empty());
        // idle: frame 1 complete + special entry asking for frame 2
        let e = asm.ack_entries(None);
        assert_eq!(e, vec![AckEntry { seq: 1, status: ACK_COMPLETE, bitmap: e[0].bitmap.clone() }, AckEntry::lost(2)]);
    }

    #[test]
    fn in_order_delivery_and_lost_frames() {
        let jpeg = test_jpeg();
        let body = &jpeg[jpeg::HEADER_LEN..jpeg.len() - 2];
        let mut asm = FrameAssembler::new();
        let push_all = |asm: &mut FrameAssembler, seq: u64, base: u64| -> Vec<u64> {
            frags(seq, base, body, 50).iter().flat_map(|p| {
                let (h, d) = parse_frag(p).unwrap();
                asm.push(&h, d)
            }).map(|a| a.seq).collect()
        };
        // frame 2 arrives before frame 1: held back
        assert!(push_all(&mut asm, 2, 0).is_empty());
        // frame 3 complete too; frame 1 is reported lost (empty slot 0, max seq 3)
        assert!(push_all(&mut asm, 3, 0).is_empty());
        let e = asm.ack_entries(None);
        assert!(e.contains(&AckEntry::lost(1)), "{e:?}");
        // retransmitted frame 1 releases 1, 2, 3 in order
        assert_eq!(push_all(&mut asm, 1, 0), vec![1, 2, 3]);
        // frames <= drone base are no longer acked
        assert_eq!(push_all(&mut asm, 4, 3), vec![4]);
        let e = asm.ack_entries(None);
        assert_eq!(e.iter().filter(|e| e.status == ACK_COMPLETE).map(|e| e.seq).collect::<Vec<_>>(), vec![4]);
        // a fragment for seq 9 cannot replace seq 1 (not seq-4): ignored
        assert!(push_all(&mut asm, 9, 4).is_empty());
    }

    #[test]
    fn protocol_flow() {
        let t0 = Instant::now();
        let mut p = KyufoProtocol::new();
        assert_eq!(p.poll(t0), vec![START.to_vec()]);
        assert!(p.poll(t0 + Duration::from_millis(50)).is_empty());
        assert_eq!(p.poll(t0 + Duration::from_millis(100)), vec![START.to_vec()]);
        // commands are refused before the stream runs
        let armed = ControlIn { armed: true, ..Default::default() };
        assert!(p.control(armed).is_none());
        assert!(p.cmd.is_none());
        let jpeg = test_jpeg();
        let body = &jpeg[jpeg::HEADER_LEN..jpeg.len() - 2];
        let t1 = t0 + Duration::from_millis(200);
        let mut got = 0;
        for f in frags(1, 0, body, 50) {
            for e in p.on_packet(&f, t1) {
                if let Event::Frame(fr) = e {
                    assert_eq!(fr.jpeg, jpeg);
                    got += 1;
                }
            }
        }
        assert_eq!(got, 1);
        assert_eq!(p.status().variant, "kyufo-gl");
        // first frame -> command 100 ("video active")
        let ack = p.poll(t1 + Duration::from_millis(30));
        assert_eq!(ack.len(), 1);
        let a = parse_ack(Variant::Gl, &ack[0]).unwrap();
        assert_eq!((a.cmd_seq, a.cmd.as_slice()), (1, &[CMD_VIDEO_ACTIVE][..]));
        // armed: the fly frame waits until 100 rode in 3 ACKs, then replaces it
        let fwd = ControlIn { armed: true, sticks: Sticks::from_offsets(0, 40, 0, 0), ..Default::default() };
        p.control(fwd);
        assert_eq!(parse_ack(Variant::Gl, &p.poll(t1 + Duration::from_millis(60))[0]).unwrap().cmd_seq, 1);
        assert_eq!(p.poll(t1 + Duration::from_millis(90)).len(), 1); // 3rd ACK with 100
        p.control(fwd);
        let a = parse_ack(Variant::Gl, &p.poll(t1 + Duration::from_millis(120))[0]).unwrap();
        assert_eq!(a.cmd_seq, 2);
        assert_eq!(parse_fly(&a.cmd).unwrap().0.pitch, 0x80 + 40);
        // disarm -> 101
        p.control(ControlIn::default());
        let a = parse_ack(Variant::Gl, &p.poll(t1 + Duration::from_millis(150))[0]).unwrap();
        assert_eq!(a.cmd, vec![CMD_CONTROL_OFF]);
        // device code message -> 99
        p.on_packet(&build_ctl(1, &[1, 90]), t1 + Duration::from_millis(155));
        assert_eq!(p.status().telemetry.device_code, Some(90));
        let a = parse_ack(Variant::Gl, &p.poll(t1 + Duration::from_millis(180))[0]).unwrap();
        assert_eq!(a.cmd, vec![CMD_CODE_RECEIVED]);
        // 3 s without fragments: back to start requests
        assert_eq!(p.poll(t1 + Duration::from_secs(4)), vec![START.to_vec()]);
    }

    #[test]
    fn gl_land_on_ground_is_not_sent() {
        let mut p = KyufoProtocol::new();
        p.streaming = true;
        let fly = |p: &mut KyufoProtocol, c: Commands| {
            p.control(ControlIn { armed: true, cmds: c, ..Default::default() });
            parse_fly(p.cmd.as_ref().unwrap()).unwrap().1 & 0xff
        };
        let land = Commands { land: true, ..Default::default() };
        let takeoff = Commands { takeoff: true, ..Default::default() };
        // land while (believed) on the ground: the toggle would take off -> suppressed
        assert_eq!(fly(&mut p, land), 0);
        assert_eq!(fly(&mut p, Commands::default()), 0);
        assert_eq!(fly(&mut p, takeoff), 0x01);
        assert_eq!(fly(&mut p, takeoff), 0x01, "held pulse keeps the bit");
        assert_eq!(fly(&mut p, Commands::default()), 0);
        // second takeoff while flying would land -> suppressed
        assert_eq!(fly(&mut p, takeoff), 0);
        assert_eq!(fly(&mut p, Commands::default()), 0);
        assert_eq!(fly(&mut p, land), 0x01);
        let stop = Commands { emergency_stop: true, ..Default::default() };
        assert_eq!(fly(&mut p, stop), 0x02);
        // believed landed but actually flying (physical remote): a second land press forces it
        assert_eq!(fly(&mut p, Commands::default()), 0);
        assert_eq!(fly(&mut p, land), 0);
        assert_eq!(fly(&mut p, Commands::default()), 0);
        assert_eq!(fly(&mut p, land), 0x01);
        // TC has separate bits: no guard
        p.variant = Some(Variant::Tc);
        assert_eq!(fly(&mut p, Commands::default()), 0);
        assert_eq!(fly(&mut p, land), 0x02);
    }

    #[test]
    fn mcu_messages() {
        assert_eq!(decode_mcu(Variant::Tc, &[77]), McuMsg::RemotePhoto);
        assert_eq!(decode_mcu(Variant::Tc, &[9]), McuMsg::DeviceCode(9));
        assert_eq!(decode_mcu(Variant::Gl, &[1, 93]), McuMsg::DeviceCode(93));
        assert_eq!(decode_mcu(Variant::Gl, &[0, 0x66, 42, 1, 0, 0]), McuMsg::RemotePhoto);
        assert_eq!(decode_mcu(Variant::Gl, &[0, 0x66, 0, 2, 0, 0, 0, 0, 0, 0, 2]), McuMsg::RemoteRecord);
        assert!(is_flow_code(93) && !is_flow_code(9));
        // TC acks MCU messages
        let mut p = KyufoProtocol::new();
        p.variant = Some(Variant::Tc);
        p.on_packet(&build_ctl(5, &[9]), Instant::now());
        assert_eq!(p.poll(Instant::now())[0], ctl_ack(5).to_vec());
    }
}
