//! High-level driver: control loop + video receiver, mirroring what the app does.

use crate::link::{Link, UdpLink};
use crate::protocol::*;
use anyhow::Result;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// How long one-shot commands (takeoff, land, stop, calibrate) stay set — same as the app (1 s).
const PULSE: Duration = Duration::from_millis(1000);
const FLIP_PULSE: Duration = Duration::from_millis(600);

#[derive(Debug, Clone, Copy, Default)]
pub struct DroneInfo {
    pub got_video: bool,
    pub opflow: bool,
    pub model_code: u8,
    pub fps: f32,
    pub frames_ok: u64,
    pub frames_dropped: u64,
    /// Number of presses of the physical remote's photo button seen in the video stream.
    pub remote_photo_presses: u64,
    pub remote_record_state: bool,
}

#[derive(Default)]
struct Pulses {
    takeoff: Option<Instant>,
    land: Option<Instant>,
    stop: Option<Instant>,
    calibrate: Option<Instant>,
    flip: Option<Instant>,
}

/// Stick trims (like the app's trim sliders): added to roll / pitch / yaw. App range: ±32.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Trim {
    pub roll: i32,
    pub pitch: i32,
    pub yaw: i32,
}

pub const TRIM_MAX: i32 = 32;

fn apply_trim(s: Sticks, t: Trim) -> Sticks {
    let f = |v: u8, d: i32| (v as i32 + d).clamp(0, 255) as u8;
    Sticks { roll: f(s.roll, t.roll), pitch: f(s.pitch, t.pitch), throttle: s.throttle, yaw: f(s.yaw, t.yaw) }
}

struct Shared {
    sticks: Sticks,
    trim: Trim,
    headless: bool,
    pulses: Pulses,
    info: DroneInfo,
}

pub struct Drone {
    link: Arc<dyn Link>,
    shared: Arc<Mutex<Shared>>,
    running: Arc<AtomicBool>,
    /// Control frames are only sent once "armed" (the app starts sending at the first
    /// takeoff/calibrate press). Before that we only receive video.
    armed: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl Drone {
    /// Connect directly over UDP (the PC is on the drone's WiFi).
    pub fn connect(ip: &str) -> Result<(Self, Receiver<VideoFrame>)> {
        Ok(Self::with_link(Arc::new(UdpLink::open(ip)?)))
    }

    /// Start the driver on any transport. Returns the driver and a channel of JPEG frames
    /// (bounded; old frames are dropped if you don't keep up).
    pub fn with_link(link: Arc<dyn Link>) -> (Self, Receiver<VideoFrame>) {
        let shared = Arc::new(Mutex::new(Shared {
            sticks: Sticks::default(),
            trim: Trim::default(),
            headless: false,
            pulses: Pulses::default(),
            info: DroneInfo::default(),
        }));
        let running = Arc::new(AtomicBool::new(true));
        let armed = Arc::new(AtomicBool::new(false));
        let (tx, rx) = sync_channel(4);

        let mut threads = Vec::new();
        {
            let (link, shared, running, armed) = (link.clone(), shared.clone(), running.clone(), armed.clone());
            threads.push(thread::spawn(move || control_loop(link, shared, running, armed)));
        }
        {
            let (link, shared, running) = (link.clone(), shared.clone(), running.clone());
            threads.push(thread::spawn(move || video_loop(link, shared, running, tx)));
        }
        (Drone { link, shared, running, armed, threads }, rx)
    }

    pub fn link(&self) -> &dyn Link {
        &*self.link
    }

    pub fn info(&self) -> DroneInfo {
        self.shared.lock().unwrap().info
    }

    pub fn is_armed(&self) -> bool {
        self.armed.load(Ordering::Relaxed)
    }

    /// Start sending control frames (neutral sticks). Done automatically by takeoff/calibrate.
    pub fn arm(&self) {
        self.armed.store(true, Ordering::Relaxed);
    }

    /// Stop sending control frames.
    pub fn disarm(&self) {
        self.armed.store(false, Ordering::Relaxed);
    }

    pub fn set_sticks(&self, s: Sticks) {
        self.shared.lock().unwrap().sticks = s;
    }

    /// Signed offsets in [-127, 127]: roll (+right), pitch (+forward), throttle (+up), yaw.
    pub fn set_offsets(&self, roll: i32, pitch: i32, throttle: i32, yaw: i32) {
        self.set_sticks(Sticks::from_offsets(roll, pitch, throttle, yaw));
    }

    pub fn neutral(&self) {
        self.set_sticks(Sticks::default());
    }

    fn pulse(&self, f: impl FnOnce(&mut Pulses) -> &mut Option<Instant>) {
        self.arm();
        let mut s = self.shared.lock().unwrap();
        *f(&mut s.pulses) = Some(Instant::now());
    }

    pub fn takeoff(&self) {
        self.pulse(|p| &mut p.takeoff);
    }
    pub fn land(&self) {
        self.pulse(|p| &mut p.land);
    }
    /// Cuts the motors immediately. The drone falls.
    pub fn emergency_stop(&self) {
        self.pulse(|p| &mut p.stop);
    }
    /// Gyro calibration — do it on the ground, on a flat surface.
    pub fn calibrate(&self) {
        self.pulse(|p| &mut p.calibrate);
    }
    /// 3D flip. Direction is given by the roll/pitch offset held during the pulse,
    /// like the app does (stick pushed to the extreme).
    pub fn flip(&self, roll: i32, pitch: i32) {
        self.set_offsets(roll.signum() * 127, pitch.signum() * 127, 0, 0);
        self.pulse(|p| &mut p.flip);
    }
    pub fn set_headless(&self, on: bool) {
        self.shared.lock().unwrap().headless = on;
    }
    pub fn trim(&self) -> Trim {
        self.shared.lock().unwrap().trim
    }
    pub fn set_trim(&self, t: Trim) {
        let c = |v: i32| v.clamp(-TRIM_MAX, TRIM_MAX);
        self.shared.lock().unwrap().trim = Trim { roll: c(t.roll), pitch: c(t.pitch), yaw: c(t.yaw) };
    }
    pub fn headless(&self) -> bool {
        self.shared.lock().unwrap().headless
    }

    pub fn send_raw(&self, bytes: &[u8]) -> Result<()> {
        self.link.send_video_port(bytes)
    }
    pub fn switch_camera(&self) -> Result<()> {
        self.send_raw(&CAMERA_SWITCH)
    }

    pub fn shutdown(mut self) {
        self.stop_threads();
    }

    fn stop_threads(&mut self) {
        let _ = self.send_raw(&VIDEO_STOP);
        self.running.store(false, Ordering::Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

impl Drop for Drone {
    fn drop(&mut self) {
        self.stop_threads();
    }
}

fn control_loop(link: Arc<dyn Link>, shared: Arc<Mutex<Shared>>, running: Arc<AtomicBool>, armed: Arc<AtomicBool>) {
    while running.load(Ordering::Relaxed) {
        let frame = {
            let mut s = shared.lock().unwrap();
            let now = Instant::now();
            let p = &mut s.pulses;
            let expire = |o: &mut Option<Instant>, d: Duration| match o {
                Some(t) if now.duration_since(*t) < d => true,
                _ => {
                    *o = None;
                    false
                }
            };
            let flip_active = p.flip.is_some();
            // trims are not applied during a flip (the stick is at its extreme on purpose)
            let c = Commands {
                takeoff: expire(&mut p.takeoff, PULSE),
                land: expire(&mut p.land, PULSE),
                emergency_stop: expire(&mut p.stop, PULSE),
                calibrate_gyro: expire(&mut p.calibrate, PULSE),
                flip: expire(&mut p.flip, FLIP_PULSE),
                headless: s.headless,
            };
            if flip_active && !c.flip {
                s.sticks = Sticks::default();
            }
            let info = s.info;
            let sticks = if c.flip { s.sticks } else { apply_trim(s.sticks, s.trim) };
            let fast = info.opflow && is_fast_model(info.model_code);
            // Failsafe = what the ESP32 bridge sends by itself if this program dies.
            // Standard frame: neutral sticks + LAND. Opflow frame: land is a *toggle*
            // (it would take off if already landed), so only neutral sticks = hover in
            // place; after 3 s the bridge stops sending and the drone's own link-loss
            // behaviour applies.
            let (frame, failsafe): (Vec<u8>, Vec<u8>) = if info.opflow {
                let mb = opflow_mode_base(info.model_code);
                let keep = Commands { headless: c.headless, ..Default::default() };
                (opflow_frame(sticks, c, mb).to_vec(), opflow_frame(apply_trim(Sticks::default(), s.trim), keep, mb).to_vec())
            } else {
                let land = Commands { land: true, headless: c.headless, ..Default::default() };
                (standard_frame(sticks, c).to_vec(), standard_frame(apply_trim(Sticks::default(), s.trim), land).to_vec())
            };
            (frame, failsafe, if fast { 20u8 } else { 40u8 })
        };
        let (frame, failsafe, period_ms) = frame;
        if armed.load(Ordering::Relaxed) {
            link.send_control(&frame, period_ms, &failsafe);
        }
        thread::sleep(Duration::from_millis(period_ms as u64));
    }
}

fn video_loop(link: Arc<dyn Link>, shared: Arc<Mutex<Shared>>, running: Arc<AtomicBool>, tx: SyncSender<VideoFrame>) {
    let mut asm = VideoAssembler::new();
    let mut last_frame = Instant::now() - Duration::from_secs(10);
    let mut last_start = Instant::now() - Duration::from_secs(10);
    let mut fps_t0 = Instant::now();
    let mut fps_n = 0u32;
    let mut prev_photo = false;
    while running.load(Ordering::Relaxed) {
        // (Re)request the stream until frames flow.
        if last_frame.elapsed() > Duration::from_secs(1) && last_start.elapsed() > Duration::from_secs(1) {
            let _ = link.send_video_port(&VIDEO_START);
            last_start = Instant::now();
        }
        let Some(data) = link.recv(Duration::from_millis(200)) else { continue };
        let pkt = &data[..];
        let n = pkt.len();
        // Replies from the command port start with 5A CC (optical-flow settings readback).
        if n >= 2 && pkt[0] == 0x5A && pkt[1] == 0xCC {
            eprintln!("[drone] settings reply: {:02X?}", pkt);
            continue;
        }
        if let Some(frame) = asm.push(pkt) {
            last_frame = Instant::now();
            fps_n += 1;
            {
                let mut s = shared.lock().unwrap();
                let i = &mut s.info;
                i.got_video = true;
                i.opflow = frame.flags.opflow;
                i.model_code = frame.flags.model_code;
                i.frames_ok = asm.frames_ok;
                i.frames_dropped = asm.frames_dropped;
                if frame.flags.photo_button && !prev_photo {
                    i.remote_photo_presses += 1;
                }
                i.remote_record_state = frame.flags.record_button;
                if fps_t0.elapsed() >= Duration::from_secs(1) {
                    i.fps = fps_n as f32 / fps_t0.elapsed().as_secs_f32();
                    fps_n = 0;
                    fps_t0 = Instant::now();
                }
            }
            prev_photo = frame.flags.photo_button;
            match tx.try_send(frame) {
                Ok(()) | Err(TrySendError::Full(_)) => {}
                Err(TrySendError::Disconnected(_)) => {}
            }
        }
    }
}
