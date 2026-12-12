//! Drone wire protocols.
//!
//! Each supported drone family implements [`DroneProtocol`]: a pure state machine (no I/O)
//! that turns stick/command state into datagrams and incoming datagrams into JPEG frames.
//! The driver ([`crate::drone::Drone`]) owns the threads and the transport ([`crate::link`]).
//!
//! - [`rcfpv`]: RCFPVPro app (Broadream foldable & co.), UDP 7080, see PROTOCOL.md
//! - [`kyufo`]: KY UFO app by cooingdv (Bouffalo BL60x drones, UDP 8800), see PROTOCOL-KYUFO.md

pub mod jpeg;
pub mod kyufo;
pub mod kyufo_rtsp;
pub mod rcfpv;

// Backwards compatibility: `crate::protocol::X` used to be the RCFPV module.
pub use rcfpv::*;

use std::time::{Duration, Instant};

/// Sticks are centred at 0x80 for every supported drone.
pub const CENTER: u8 = 0x80;

/// Command bits. They are encoded differently by each frame format,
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

/// Per-frame metadata. RCFPV packs it in the 4th byte of each video packet; other
/// protocols fill what they know (e.g. `opflow`) and leave the rest at default.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VideoFlags {
    /// Photo button pressed on the physical remote.
    pub photo_button: bool,
    /// Record button state on the physical remote (toggles).
    pub record_button: bool,
    /// Unknown, the RCFPV app stores it (W0) — probably a dual camera / camera state bit.
    pub bit2: bool,
    /// The drone has an optical flow sensor.
    pub opflow: bool,
    /// "user_code": drone model identifier (high nibble of the RCFPV flags byte).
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

/// A complete JPEG frame from the drone.
#[derive(Debug, Clone)]
pub struct VideoFrame {
    pub frame_id: u8,
    pub flags: VideoFlags,
    pub jpeg: Vec<u8>,
}

/// Which drone family to talk to (`--drone`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, clap::ValueEnum)]
pub enum DroneKind {
    /// RCFPVPro app: Broadream foldable & co. (192.168.28.1, UDP 7080).
    #[default]
    Rcfpv,
    /// KY UFO app (cooingdv), Bouffalo BL60x WiFi drones (192.168.169.1, UDP 8800).
    Kyufo,
    /// KY UFO app, legacy family (e.g. Kavoid K55, `FLOW_WIFI-*`): 192.168.1.1, RTSP video, UDP 7099 control.
    KyufoRtsp,
}

impl DroneKind {
    pub fn name(self) -> &'static str {
        match self {
            DroneKind::Rcfpv => "rcfpv",
            DroneKind::Kyufo => "kyufo",
            DroneKind::KyufoRtsp => "kyufo-rtsp",
        }
    }
    pub fn default_ip(self) -> &'static str {
        match self {
            DroneKind::Rcfpv => rcfpv::DEFAULT_DRONE_IP,
            DroneKind::Kyufo => kyufo::DEFAULT_DRONE_IP,
            DroneKind::KyufoRtsp => kyufo_rtsp::DEFAULT_DRONE_IP,
        }
    }
    pub fn ports(self) -> Ports {
        match self {
            DroneKind::Rcfpv => rcfpv::PORTS,
            DroneKind::Kyufo => kyufo::PORTS,
            DroneKind::KyufoRtsp => kyufo_rtsp::PORTS,
        }
    }
    pub fn new_protocol(self) -> Box<dyn DroneProtocol> {
        match self {
            DroneKind::Rcfpv => Box::new(rcfpv::RcfpvProtocol::default()),
            DroneKind::Kyufo => Box::new(kyufo::KyufoProtocol::new()),
            DroneKind::KyufoRtsp => Box::new(kyufo_rtsp::KyufoRtspProtocol::new()),
        }
    }
}

/// UDP ports used by a protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ports {
    /// Port on the drone everything is sent to.
    pub drone: u16,
    /// Local port control frames are sent from.
    pub local_control: u16,
    /// Local port video requests are sent from and video arrives on.
    pub local_video: u16,
    /// Control frames go out of the video socket (the drone talks to a single port).
    pub single_socket: bool,
}

/// What the control loop should send this period.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlOut {
    pub frame: Vec<u8>,
    /// What a link that can repeat frames by itself (ESP32 bridge) sends if the PC goes silent.
    pub failsafe: Vec<u8>,
    pub period_ms: u8,
}

/// Input of [`DroneProtocol::control`].
#[derive(Debug, Clone, Copy, Default)]
pub struct ControlIn {
    /// The user started flying (first takeoff / calibrate). Before that, apps send no flight frames.
    pub armed: bool,
    pub sticks: Sticks,
    /// Neutral sticks with trims applied (for failsafe frames).
    pub neutral: Sticks,
    pub cmds: Commands,
}

/// Something decoded from a drone datagram.
#[derive(Debug)]
pub enum Event {
    Frame(VideoFrame),
    /// Human-readable diagnostic (unknown message, settings reply...).
    Log(String),
}

/// Data the drone reports besides video. Neither supported family sends battery, altitude,
/// attitude, IMU, optical-flow or obstacle-sensor readings (see PROTOCOL*.md): what exists is
/// listed here.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Telemetry {
    /// KY UFO: "resolution number" / model code sent by the flight MCU (e.g. 90..106 = optical-flow models).
    pub device_code: Option<u8>,
    /// KY UFO: number of control messages received from the flight MCU.
    pub mcu_messages: u64,
}

/// Protocol-level state exposed to the driver.
#[derive(Debug, Clone, Copy, Default)]
pub struct ProtoStatus {
    /// Protocol variant detected (e.g. "rcfpv", "kyufo-gl").
    pub variant: &'static str,
    pub opflow: bool,
    pub model_code: u8,
    pub frames_ok: u64,
    pub frames_dropped: u64,
    /// Presses of the physical remote's photo button seen in the stream.
    pub remote_photo_presses: u64,
    pub remote_record_state: bool,
    pub telemetry: Telemetry,
}

/// How long one-shot commands stay set (like each app does).
#[derive(Debug, Clone, Copy)]
pub struct PulseDurations {
    pub command: Duration,
    pub calibrate: Duration,
    pub flip: Duration,
}

/// One drone family. Pure state machine: no sockets, no threads, no clocks of its own.
pub trait DroneProtocol: Send {
    fn kind(&self) -> DroneKind;
    /// Datagrams to send now from the video socket (stream requests, heartbeats, acks...).
    fn poll(&mut self, now: Instant) -> Vec<Vec<u8>>;
    /// Maximum time the receive loop may block between two `poll` calls.
    fn poll_interval(&self) -> Duration;
    /// A datagram received from the drone.
    fn on_packet(&mut self, pkt: &[u8], now: Instant) -> Vec<Event>;
    /// Called every control period. `None` = nothing to send on the control path
    /// (the protocol may still carry the command in what `poll` sends).
    fn control(&mut self, input: ControlIn) -> Option<ControlOut>;
    fn control_period(&self) -> Duration;
    /// Switch between front / bottom camera. Returns a datagram to send, if the protocol needs one.
    fn camera_switch(&mut self) -> Option<Vec<u8>>;
    /// Datagram that stops the video stream, if the protocol has one.
    fn video_stop(&self) -> Option<Vec<u8>>;
    fn status(&self) -> ProtoStatus;
    fn pulses(&self) -> PulseDurations;
}
