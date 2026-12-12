//! High-level driver: control loop + video receiver, mirroring what the app does.

use crate::link::{Link, UdpLink};
use crate::protocol::*;
use anyhow::Result;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, Default)]
pub struct DroneInfo {
    /// Protocol family / variant ("rcfpv", "kyufo", "kyufo-gl", "kyufo-tc").
    pub variant: &'static str,
    pub got_video: bool,
    pub opflow: bool,
    pub model_code: u8,
    pub fps: f32,
    pub frames_ok: u64,
    pub frames_dropped: u64,
    /// Number of presses of the physical remote's photo button seen in the video stream.
    pub remote_photo_presses: u64,
    pub remote_record_state: bool,
    /// Non-video data reported by the drone (see [`Telemetry`]).
    pub telemetry: Telemetry,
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
    proto: Arc<Mutex<Box<dyn DroneProtocol>>>,
    shared: Arc<Mutex<Shared>>,
    running: Arc<AtomicBool>,
    /// Control frames are only sent once "armed" (the app starts sending at the first
    /// takeoff/calibrate press). Before that we only receive video.
    armed: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl Drone {
    /// Connect directly over UDP (the PC is on the drone's WiFi).
    pub fn connect(kind: DroneKind, ip: &str) -> Result<(Self, Receiver<VideoFrame>)> {
        Ok(Self::with_link(Arc::new(UdpLink::open(ip, kind.ports())?), kind.new_protocol()))
    }

    /// Start the driver on any transport. Returns the driver and a channel of JPEG frames
    /// (bounded; old frames are dropped if you don't keep up).
    pub fn with_link(link: Arc<dyn Link>, proto: Box<dyn DroneProtocol>) -> (Self, Receiver<VideoFrame>) {
        let info = DroneInfo { variant: proto.status().variant, ..Default::default() };
        let proto = Arc::new(Mutex::new(proto));
        let shared = Arc::new(Mutex::new(Shared {
            sticks: Sticks::default(),
            trim: Trim::default(),
            headless: false,
            pulses: Pulses::default(),
            info,
        }));
        let running = Arc::new(AtomicBool::new(true));
        let armed = Arc::new(AtomicBool::new(false));
        let (tx, rx) = sync_channel(4);

        let mut threads = Vec::new();
        {
            let (link, proto, shared, running, armed) =
                (link.clone(), proto.clone(), shared.clone(), running.clone(), armed.clone());
            threads.push(thread::spawn(move || control_loop(link, proto, shared, running, armed)));
        }
        {
            let (link, proto, shared, running) = (link.clone(), proto.clone(), shared.clone(), running.clone());
            threads.push(thread::spawn(move || video_loop(link, proto, shared, running, tx)));
        }
        (Drone { link, proto, shared, running, armed, threads }, rx)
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
        let pkt = self.proto.lock().unwrap().camera_switch();
        match pkt {
            Some(p) => self.send_raw(&p),
            None => Ok(()),
        }
    }

    pub fn kind(&self) -> DroneKind {
        self.proto.lock().unwrap().kind()
    }

    pub fn shutdown(mut self) {
        self.stop_threads();
    }

    fn stop_threads(&mut self) {
        let stop = self.proto.lock().unwrap().video_stop();
        if let Some(p) = stop {
            let _ = self.send_raw(&p);
        }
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

fn control_loop(
    link: Arc<dyn Link>,
    proto: Arc<Mutex<Box<dyn DroneProtocol>>>,
    shared: Arc<Mutex<Shared>>,
    running: Arc<AtomicBool>,
    armed: Arc<AtomicBool>,
) {
    let pulses = proto.lock().unwrap().pulses();
    while running.load(Ordering::Relaxed) {
        let input = {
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
                takeoff: expire(&mut p.takeoff, pulses.command),
                land: expire(&mut p.land, pulses.command),
                emergency_stop: expire(&mut p.stop, pulses.command),
                calibrate_gyro: expire(&mut p.calibrate, pulses.calibrate),
                flip: expire(&mut p.flip, pulses.flip),
                headless: s.headless,
            };
            if flip_active && !c.flip {
                s.sticks = Sticks::default();
            }
            let sticks = if c.flip { s.sticks } else { apply_trim(s.sticks, s.trim) };
            ControlIn { armed: armed.load(Ordering::Relaxed), sticks, neutral: apply_trim(Sticks::default(), s.trim), cmds: c }
        };
        let (out, period) = {
            let mut p = proto.lock().unwrap();
            (p.control(input), p.control_period())
        };
        if let Some(o) = out {
            link.send_control(&o.frame, o.period_ms, &o.failsafe);
        }
        thread::sleep(period);
    }
}

fn video_loop(
    link: Arc<dyn Link>,
    proto: Arc<Mutex<Box<dyn DroneProtocol>>>,
    shared: Arc<Mutex<Shared>>,
    running: Arc<AtomicBool>,
    tx: SyncSender<VideoFrame>,
) {
    let mut fps_t0 = Instant::now();
    let mut fps_n = 0u32;
    while running.load(Ordering::Relaxed) {
        let (out, timeout) = {
            let mut p = proto.lock().unwrap();
            (p.poll(Instant::now()), p.poll_interval())
        };
        for d in out {
            let _ = link.send_video_port(&d);
        }
        let Some(data) = link.recv(timeout) else { continue };
        let (events, st) = {
            let mut p = proto.lock().unwrap();
            let ev = p.on_packet(&data, Instant::now());
            (ev, p.status())
        };
        let mut frames = Vec::new();
        for e in events {
            match e {
                Event::Frame(f) => frames.push(f),
                Event::Log(m) => eprintln!("[drone] {m}"),
            }
        }
        {
            let mut s = shared.lock().unwrap();
            let i = &mut s.info;
            i.variant = st.variant;
            i.opflow = st.opflow;
            i.model_code = st.model_code;
            i.frames_ok = st.frames_ok;
            i.frames_dropped = st.frames_dropped;
            i.remote_photo_presses = st.remote_photo_presses;
            i.remote_record_state = st.remote_record_state;
            i.telemetry = st.telemetry;
            if !frames.is_empty() {
                i.got_video = true;
                fps_n += frames.len() as u32;
            }
            if fps_n > 0 && fps_t0.elapsed() >= Duration::from_secs(1) {
                i.fps = fps_n as f32 / fps_t0.elapsed().as_secs_f32();
                fps_n = 0;
                fps_t0 = Instant::now();
            }
        }
        for f in frames {
            match tx.try_send(f) {
                Ok(()) | Err(TrySendError::Full(_)) => {}
                Err(TrySendError::Disconnected(_)) => {}
            }
        }
    }
}
