//! Fake drone speaking the same UDP protocol, to test the client without hardware.
//! Listens on <ip>:7080, streams a synthetic MJPEG scene that moves with the sticks.
//! `--drone kyufo`: see [`crate::sim_kyufo`].

use crate::camera::Camera;
use crate::protocol::*;
pub use crate::sim_kyufo::{run_kyufo, KyufoVariant};
use crate::sim3d::{render, SimDrone, World};
use nalgebra::Vector3;
use std::io::Write;
use anyhow::Result;
use image::codecs::jpeg::JpegEncoder;
use image::ExtendedColorType;
use std::net::{SocketAddr, UdpSocket};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

struct State {
    video_to: Option<SocketAddr>,
    sticks: Sticks,
    flags: u8,
    drone: SimDrone,
    frames_rx: u64,
}

pub struct SimConfig {
    pub ip: String,
    pub opflow: bool,
    pub model_code: u8,
    pub fps: u32,
    /// Constant drift acceleration (m/s^2), like an uncalibrated drone without optical flow.
    pub drift: f64,
    /// Write ground truth (t, x, y, z, yaw, flying, crashed, frame_id) here.
    pub truth: Option<std::path::PathBuf>,
}

pub fn run(cfg: SimConfig) -> Result<()> {
    let sock = UdpSocket::bind((cfg.ip.as_str(), DRONE_PORT))?;
    let video_sock = UdpSocket::bind((cfg.ip.as_str(), 0))?;
    eprintln!("[sim] fake drone on {}:{DRONE_PORT} (opflow={}, model={})", cfg.ip, cfg.opflow, cfg.model_code);
    let world = Arc::new(World::living_room());
    let cam = Camera::sim_default();
    let st = Arc::new(Mutex::new(State {
        video_to: None,
        sticks: Sticks::default(),
        flags: 0,
        drone: SimDrone::new(Vector3::new(1.6, 2.2, 0.05), 0.0, cfg.drift, 42),
        frames_rx: 0,
    }));

    {
        let st = st.clone();
        let sock = sock.try_clone()?;
        thread::spawn(move || {
            let mut buf = [0u8; 2048];
            loop {
                let Ok((n, from)) = sock.recv_from(&mut buf) else { continue };
                let p = &buf[..n];
                let mut s = st.lock().unwrap();
                if p == VIDEO_START {
                    if s.video_to != Some(from) {
                        eprintln!("[sim] video start -> {from}");
                    }
                    s.video_to = Some(from);
                } else if p == VIDEO_STOP {
                    eprintln!("[sim] video stop");
                    s.video_to = None;
                } else if p == CAMERA_SWITCH {
                    eprintln!("[sim] camera switch");
                } else if let Some((sticks, flags)) = parse_control(p) {
                    s.frames_rx += 1;
                    let kind = if n == 26 { "opflow" } else { "std" };
                    if flags != s.flags {
                        eprintln!("[sim] {kind} flags {:#04x} -> {:#04x}", s.flags, flags);
                        let rising = flags & !s.flags;
                        let takeoff_bit = 0x01;
                        let land_bit = if n == 26 { 0x01 } else { 0x02 };
                        let stop_bit = if n == 26 { 0x02 } else { 0x04 };
                        if rising & stop_bit != 0 {
                            eprintln!("[sim] EMERGENCY STOP");
                            s.drone.kill();
                        } else if n == 26 && rising & 0x01 != 0 {
                            if s.drone.flying { s.drone.land() } else { s.drone.takeoff() }
                            eprintln!("[sim] toggle -> flying={}", s.drone.flying);
                        } else if rising & takeoff_bit != 0 {
                            s.drone.takeoff();
                            eprintln!("[sim] TAKEOFF");
                        } else if rising & land_bit != 0 {
                            s.drone.land();
                            eprintln!("[sim] LAND");
                        }
                    }
                    if sticks != s.sticks {
                        eprintln!("[sim] sticks r={} p={} t={} y={}", sticks.roll, sticks.pitch, sticks.throttle, sticks.yaw);
                    }
                    s.sticks = sticks;
                    s.flags = flags;
                } else {
                    eprintln!("[sim] unknown/bad-checksum packet {:02X?}", p);
                }
            }
        });
    }

    let flags_byte = (cfg.model_code << 4) | if cfg.opflow { 0x08 } else { 0 };
    let dt = 1.0 / cfg.fps as f64;
    let mut frame_id: u8 = 0;
    let mut rgb = vec![0u8; (cam.width * cam.height * 3) as usize];
    let mut truth = match &cfg.truth {
        Some(p) => {
            let mut f = std::fs::File::create(p)?;
            writeln!(f, "t,x,y,z,yaw,flying,crashed,frame_id")?;
            Some(f)
        }
        None => None,
    };
    let t_start = Instant::now();
    let mut was_crashed = false;
    loop {
        let t0 = Instant::now();
        let (target, pos, yaw) = {
            let mut s = st.lock().unwrap();
            let sticks = s.sticks;
            // physics substeps for stability
            for _ in 0..4 {
                s.drone.step(sticks, dt / 4.0, &world);
            }
            if s.drone.crashed && !was_crashed {
                eprintln!("[sim] *** CRASH at ({:.2}, {:.2}, {:.2}) ***", s.drone.pos.x, s.drone.pos.y, s.drone.pos.z);
                was_crashed = true;
            }
            if let Some(f) = truth.as_mut() {
                let d = &s.drone;
                writeln!(f, "{:.3},{:.4},{:.4},{:.4},{:.5},{},{},{}", t_start.elapsed().as_secs_f64(), d.pos.x, d.pos.y, d.pos.z, d.yaw, d.flying as u8, d.crashed as u8, frame_id)?;
            }
            (s.video_to, s.drone.pos, s.drone.yaw)
        };
        if let Some(to) = target {
            render(&world, &cam, &pos, yaw, &mut rgb);
            let mut jpeg = Vec::new();
            JpegEncoder::new_with_quality(&mut jpeg, 80).encode(&rgb, cam.width, cam.height, ExtendedColorType::Rgb8)?;
            for p in packetize(frame_id, flags_byte, &jpeg, 1400) {
                let _ = video_sock.send_to(&p, to);
            }
            frame_id = frame_id.wrapping_add(1);
        }
        if let Some(rest) = Duration::from_secs_f64(dt).checked_sub(t0.elapsed()) {
            thread::sleep(rest);
        }
    }
}

