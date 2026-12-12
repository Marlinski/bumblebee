//! Fake KY UFO (BL60x) drone: listens on <ip>:8800, streams the synthetic scene as
//! header-stripped 4:4:4 JPEG fragments, retransmits what the ACK bitmaps say is missing,
//! and flies with the commands embedded in the ACKs. See PROTOCOL-KYUFO.md.

use crate::camera::Camera;
use crate::protocol::jpeg;
use crate::protocol::kyufo::{self, *};
use crate::protocol::Sticks;
use crate::sim::SimConfig;
use crate::sim3d::{render, SimDrone, World};
use anyhow::Result;
use nalgebra::Vector3;
use std::collections::BTreeMap;
use std::io::Write;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

/// Which native library the fake drone imitates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum KyufoVariant {
    /// libuav_gl: optical-flow models, 20-byte fly frame, 64-byte command field.
    Gl,
    /// libuav_tc: 8-byte fly frame, MCU messages must be acknowledged.
    Tc,
}

impl From<KyufoVariant> for Variant {
    fn from(v: KyufoVariant) -> Self {
        match v {
            KyufoVariant::Gl => Variant::Gl,
            KyufoVariant::Tc => Variant::Tc,
        }
    }
}

const QUALITY: u8 = 50;
/// Frames in flight (the app's reassembly window).
const WINDOW: u64 = 4;
const RETX_MIN_INTERVAL: Duration = Duration::from_millis(40);
const CLIENT_TIMEOUT: Duration = Duration::from_secs(3);

struct TxFrame {
    body: Vec<u8>,
    count: u32,
    acked: bool,
    last_tx: Instant,
}

struct Sim {
    sock: UdpSocket,
    variant: Variant,
    client: Option<SocketAddr>,
    last_heard: Instant,
    frames: BTreeMap<u64, TxFrame>,
    next_seq: u64,
    /// all frames <= base are acknowledged
    base: u64,
    cmd_seq: u32,
    cam: u8,
    sticks: Sticks,
    flags: u16,
    drone: SimDrone,
    loss: f64,
    rng: u64,
    width: u16,
    height: u16,
    ctl_seq: u32,
    retx: u64,
}

impl Sim {
    fn rand(&mut self) -> f64 {
        self.rng = self.rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.rng >> 11) as f64 / (1u64 << 53) as f64
    }

    fn send_frag(&mut self, seq: u64, index: u32) {
        let Some(to) = self.client else { return };
        if self.loss > 0.0 && self.rand() < self.loss {
            return;
        }
        let f = &self.frames[&seq];
        let off = index as usize * FRAG_PAYLOAD;
        let chunk = &f.body[off..(off + FRAG_PAYLOAD).min(f.body.len())];
        let cam = match self.variant {
            Variant::Gl => [1, 1],
            Variant::Tc => [0, 0],
        };
        let h = FragHeader {
            seq,
            base: self.base,
            index,
            count: f.count,
            body_len: f.body.len() as u32,
            width: self.width,
            height: self.height,
            quality: QUALITY,
            cam,
        };
        let _ = self.sock.send_to(&build_frag(&h, chunk), to);
    }

    fn send_frame(&mut self, seq: u64, missing: Option<&[u32]>) {
        let now = Instant::now();
        let count = {
            let f = self.frames.get_mut(&seq).unwrap();
            if missing.is_some() && now.duration_since(f.last_tx) < RETX_MIN_INTERVAL {
                return;
            }
            f.last_tx = now;
            f.count
        };
        for i in 0..count {
            let have = missing.is_some_and(|bm| bm.get(i as usize / 32).is_some_and(|w| w >> (i % 32) & 1 == 1));
            if !have {
                if missing.is_some() {
                    self.retx += 1;
                }
                self.send_frag(seq, i);
            }
        }
    }

    fn advance_base(&mut self) {
        while self.frames.get(&(self.base + 1)).is_some_and(|f| f.acked) {
            self.frames.remove(&(self.base + 1));
            self.base += 1;
        }
    }

    fn on_ack(&mut self, a: Ack) {
        for e in &a.entries {
            if !self.frames.contains_key(&e.seq) {
                continue;
            }
            match e.status {
                ACK_COMPLETE => self.frames.get_mut(&e.seq).unwrap().acked = true,
                ACK_RECEIVING => self.send_frame(e.seq, Some(&e.bitmap)),
                // never arrived (or "send me this one next"): whole frame again
                _ => {
                    if !self.frames[&e.seq].acked {
                        self.send_frame(e.seq, Some(&[]))
                    }
                }
            }
        }
        self.advance_base();
        if a.cam != self.cam {
            eprintln!("[sim] camera index {} -> {}", self.cam, a.cam);
            self.cam = a.cam;
        }
        if a.cmd_seq != 0 && a.cmd_seq != self.cmd_seq {
            self.cmd_seq = a.cmd_seq;
            self.on_command(&a.cmd);
        }
    }

    fn on_command(&mut self, cmd: &[u8]) {
        let cmd = match self.variant {
            // GL carries the exact length; TC always has 8 bytes (1-byte commands are zero padded).
            Variant::Gl => cmd,
            Variant::Tc if cmd.first() != Some(&0x66) => &cmd[..1],
            Variant::Tc => cmd,
        };
        let Some((sticks, flags)) = parse_fly(cmd) else {
            eprintln!("[sim] command {:?}", cmd);
            return;
        };
        if flags != self.flags {
            eprintln!("[sim] flags {:#06x} -> {:#06x}", self.flags, flags);
            let rising = flags & !self.flags;
            match self.variant {
                Variant::Gl => {
                    if rising & 0x02 != 0 {
                        eprintln!("[sim] EMERGENCY STOP");
                        self.drone.kill();
                    } else if rising & 0x01 != 0 {
                        if self.drone.flying {
                            self.drone.land();
                            eprintln!("[sim] takeoff/land toggle -> LAND");
                        } else {
                            self.drone.takeoff();
                            eprintln!("[sim] takeoff/land toggle -> TAKEOFF");
                        }
                    }
                }
                Variant::Tc => {
                    if rising & 0x04 != 0 {
                        eprintln!("[sim] EMERGENCY STOP");
                        self.drone.kill();
                    } else if rising & 0x01 != 0 {
                        self.drone.takeoff();
                        eprintln!("[sim] TAKEOFF");
                    } else if rising & 0x02 != 0 {
                        self.drone.land();
                        eprintln!("[sim] LAND");
                    }
                }
            }
        }
        if sticks != self.sticks {
            eprintln!("[sim] sticks r={} p={} t={} y={}", sticks.roll, sticks.pitch, sticks.throttle, sticks.yaw);
        }
        self.sticks = sticks;
        self.flags = flags;
    }

    fn on_packet(&mut self, p: &[u8], from: SocketAddr) {
        if p.len() < 4 || p[0] != MAGIC_TX {
            eprintln!("[sim] unexpected datagram {:02X?}", &p[..p.len().min(16)]);
            return;
        }
        self.last_heard = Instant::now();
        match p[1] {
            T_START if p == START => {
                if self.client != Some(from) {
                    eprintln!("[sim] start request from {from}");
                    self.client = Some(from);
                }
            }
            T_ACK => match parse_ack(self.variant, p) {
                Some(a) => {
                    self.client = Some(from);
                    self.on_ack(a)
                }
                None => eprintln!("[sim] bad ACK ({} bytes) for {:?} layout", p.len(), self.variant),
            },
            T_CTL_ACK => {}
            t => eprintln!("[sim] unknown type {t:#04x}"),
        }
    }

    fn send_mcu_message(&mut self, code: u8) {
        let Some(to) = self.client else { return };
        self.ctl_seq += 1;
        let payload: Vec<u8> = match self.variant {
            Variant::Gl => vec![0x01, code],
            Variant::Tc => vec![code],
        };
        let _ = self.sock.send_to(&build_ctl(self.ctl_seq, &payload), to);
    }
}

pub fn run_kyufo(cfg: SimConfig, variant: KyufoVariant, loss: f64) -> Result<()> {
    let sock = UdpSocket::bind((cfg.ip.as_str(), kyufo::DRONE_PORT))?;
    sock.set_read_timeout(Some(Duration::from_millis(2)))?;
    let variant: Variant = variant.into();
    // device code reported by the MCU: 90 = optical flow 720p (GL), 9 = 720p (TC)
    let code = match variant {
        Variant::Gl => 90,
        Variant::Tc => 9,
    };
    eprintln!("[sim] fake KY UFO drone on {}:{} ({variant:?}, device code {code}, loss {loss})", cfg.ip, kyufo::DRONE_PORT);
    let world = World::living_room();
    let cam = Camera::sim_default();
    let mut sim = Sim {
        sock,
        variant,
        client: None,
        last_heard: Instant::now(),
        frames: BTreeMap::new(),
        next_seq: 1,
        base: 0,
        cmd_seq: 0,
        cam: 0,
        sticks: Sticks::default(),
        flags: 0,
        drone: SimDrone::new(Vector3::new(1.6, 2.2, 0.05), 0.0, cfg.drift, 42),
        loss: loss.clamp(0.0, 0.9),
        rng: 0x1234_5678,
        width: cam.width as u16,
        height: cam.height as u16,
        ctl_seq: 0,
        retx: 0,
    };
    let mut truth = match &cfg.truth {
        Some(p) => {
            let mut f = std::fs::File::create(p)?;
            writeln!(f, "t,x,y,z,yaw,flying,crashed,frame_id")?;
            Some(f)
        }
        None => None,
    };
    let dt = 1.0 / cfg.fps.max(1) as f64;
    let mut rgb = vec![0u8; (cam.width * cam.height * 3) as usize];
    let mut buf = [0u8; 2048];
    let t_start = Instant::now();
    let mut next_frame = Instant::now();
    let mut next_mcu = Instant::now();
    let mut next_stats = Instant::now() + Duration::from_secs(5);
    let mut was_crashed = false;
    let mut skipped = 0u64;
    loop {
        // drain everything pending (ACKs arrive every 25 ms, rendering takes a while)
        if let Ok((n, from)) = sim.sock.recv_from(&mut buf) {
            sim.on_packet(&buf[..n], from);
            sim.sock.set_nonblocking(true)?;
            while let Ok((n, from)) = sim.sock.recv_from(&mut buf) {
                sim.on_packet(&buf[..n], from);
            }
            sim.sock.set_nonblocking(false)?;
        }
        let now = Instant::now();
        if sim.client.is_some() && now.duration_since(sim.last_heard) > CLIENT_TIMEOUT {
            eprintln!("[sim] client silent for 3 s: stop streaming");
            sim.client = None;
            sim.frames.clear();
            sim.base = sim.next_seq - 1;
        }
        if sim.client.is_some() && now >= next_mcu {
            next_mcu = now + Duration::from_secs(1);
            sim.send_mcu_message(code);
        }
        if now < next_frame {
            continue;
        }
        next_frame += Duration::from_secs_f64(dt);
        if next_frame < now {
            next_frame = now + Duration::from_secs_f64(dt);
        }
        let sticks = sim.sticks;
        for _ in 0..4 {
            sim.drone.step(sticks, dt / 4.0, &world);
        }
        if sim.drone.crashed && !was_crashed {
            let p = sim.drone.pos;
            eprintln!("[sim] *** CRASH at ({:.2}, {:.2}, {:.2}) ***", p.x, p.y, p.z);
            was_crashed = true;
        }
        if let Some(f) = truth.as_mut() {
            let d = &sim.drone;
            writeln!(f, "{:.3},{:.4},{:.4},{:.4},{:.5},{},{},{}", t_start.elapsed().as_secs_f64(), d.pos.x, d.pos.y, d.pos.z, d.yaw, d.flying as u8, d.crashed as u8, sim.next_seq)?;
        }
        if sim.client.is_none() {
            continue;
        }
        if sim.next_seq > sim.base + WINDOW {
            // window full: the app would refuse this frame; like the drone, skip it
            skipped += 1;
            continue;
        }
        render(&world, &cam, &sim.drone.pos, sim.drone.yaw, &mut rgb);
        let full = jpeg::encode_444(&rgb, cam.width as u16, cam.height as u16, QUALITY);
        let body = full[jpeg::HEADER_LEN..full.len() - 2].to_vec();
        let seq = sim.next_seq;
        sim.next_seq += 1;
        let count = body.len().div_ceil(FRAG_PAYLOAD) as u32;
        sim.frames.insert(seq, TxFrame { body, count, acked: false, last_tx: Instant::now() });
        sim.send_frame(seq, None);
        if now >= next_stats {
            next_stats = now + Duration::from_secs(5);
            eprintln!("[sim] seq {} base {} retransmitted frags {} skipped frames {}", seq, sim.base, sim.retx, skipped);
        }
    }
}
