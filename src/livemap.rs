//! Live dense mapping with VGGT on a remote GPU machine, reached over ssh.
//!
//! The laptop picks keyframes from the video (sharpest frame of each time window), streams them
//! as JPEG to `remote/vggt_worker.py` running on the remote machine, and folds the returned
//! cameras + coloured points into a [`Scene`] shown live in the scene viewer.
//!
//! Remote side conventions (`--remote-dir`, default `/tmp/bb`): `venv/` python with torch,
//! `vggt/` clone of facebookresearch/vggt, `hf/` Hugging Face cache holding VGGT-1B.
//! The worker script itself is pushed on every start, nothing else needs to persist.

use crate::camera::Camera;
use crate::scene::{Scene, SceneKf};
use crate::slam::geometry::{Pose, V3};
use anyhow::{bail, Context, Result};
use nalgebra::{Quaternion, Translation3, UnitQuaternion};
use std::collections::HashMap;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::time::{Duration, Instant};

const WORKER: &str = include_str!("../remote/vggt_worker.py");

/// Where the GPU work runs.
#[derive(Clone, Debug)]
pub struct Remote {
    /// ssh destination (`user@host` or a `~/.ssh/config` alias).
    pub host: String,
    pub dir: String,
}

/// One camera placed by the worker, already in the map frame.
pub struct Placed {
    pub id: u64,
    pub t: f64,
    /// T_cw at the worker's image size.
    pub pose: Pose,
    pub k: [f64; 4],
    pub size: (f64, f64),
}

pub enum Msg {
    Ready(String),
    Log(String),
    /// `segment` changes when the worker lost tracking and restarted the map.
    Update { segment: u64, cams: Vec<Placed>, points: Vec<(V3, [u8; 3])>, info: String },
    Closed,
}

pub struct Worker {
    child: Child,
    stdin: ChildStdin,
    pub rx: Receiver<Msg>,
}

fn ssh_bash(host: &str, script: &str) -> Command {
    // the remote login shell may not be POSIX (fish): hand the whole command to bash
    let mut c = Command::new("ssh");
    c.arg("-T").arg("-o").arg("ServerAliveInterval=10").arg(host).arg(format!("bash -c '{script}'"));
    c
}

impl Worker {
    /// Push the worker script, start it, and read its messages on a thread.
    pub fn start(remote: &Remote, log: &Path) -> Result<Self> {
        anyhow::ensure!(!remote.dir.contains('\'') && !remote.dir.contains(' '), "remote dir must not contain quotes or spaces");
        let d = &remote.dir;
        let mut push = ssh_bash(&remote.host, &format!("mkdir -p {d} && cat > {d}/bb_vggt_worker.py")).stdin(Stdio::piped()).spawn().context("ssh")?;
        push.stdin.take().context("ssh stdin")?.write_all(WORKER.as_bytes())?;
        anyhow::ensure!(push.wait()?.success(), "could not copy the worker to {}:{d}", remote.host);
        let mut child = ssh_bash(
            &remote.host,
            &format!("cd {d} && HF_HOME={d}/hf HF_HUB_OFFLINE=1 VGGT_SRC={d}/vggt PYTORCH_ENABLE_MPS_FALLBACK=1 exec {d}/venv/bin/python -u bb_vggt_worker.py"),
        )
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(std::fs::File::create(log)?)
        .spawn()
        .context("ssh")?;
        let stdin = child.stdin.take().context("ssh stdin")?;
        let mut stdout = child.stdout.take().context("ssh stdout")?;
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let _ = read_loop(&mut stdout, &tx);
            let _ = tx.send(Msg::Closed);
        });
        Ok(Worker { child, stdin, rx })
    }

    pub fn send_frame(&mut self, id: u64, t: f64, jpeg: &[u8]) -> Result<()> {
        let j = format!("{{\"op\":\"frame\",\"id\":{id},\"t\":{t:.3}}}");
        self.send(j.as_bytes(), jpeg)
    }

    fn send(&mut self, j: &[u8], payload: &[u8]) -> Result<()> {
        let mut b = Vec::with_capacity(8 + j.len() + payload.len());
        b.extend((j.len() as u32).to_le_bytes());
        b.extend(j);
        b.extend((payload.len() as u32).to_le_bytes());
        b.extend(payload);
        self.stdin.write_all(&b)?;
        self.stdin.flush()?;
        Ok(())
    }

    /// Ask the worker to finish what is queued, then wait for it to exit.
    pub fn finish(mut self, on_msg: &mut dyn FnMut(Msg), timeout: Duration) {
        let _ = self.send(b"{\"op\":\"quit\"}", b"");
        let t0 = Instant::now();
        while t0.elapsed() < timeout {
            match self.rx.recv_timeout(Duration::from_millis(200)) {
                Ok(Msg::Closed) | Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
                Ok(m) => on_msg(m),
                Err(_) => {}
            }
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        let _ = self.child.kill();
    }
}

fn read_exact_vec(r: &mut impl Read, n: usize) -> Result<Vec<u8>> {
    let mut b = vec![0u8; n];
    r.read_exact(&mut b)?;
    Ok(b)
}

fn read_loop(r: &mut impl Read, tx: &Sender<Msg>) -> Result<()> {
    loop {
        let n = u32::from_le_bytes(read_exact_vec(r, 4)?.try_into().unwrap()) as usize;
        let j: serde_json::Value = serde_json::from_slice(&read_exact_vec(r, n)?)?;
        let n = u32::from_le_bytes(read_exact_vec(r, 4)?.try_into().unwrap()) as usize;
        let payload = read_exact_vec(r, n)?;
        let msg = match j["op"].as_str().unwrap_or("") {
            "ready" => Msg::Ready(format!("{} (model loaded in {} s)", j["device"].as_str().unwrap_or("?"), j["load_s"])),
            "log" => Msg::Log(j["msg"].as_str().unwrap_or("").to_string()),
            "update" => parse_update(&j, &payload)?,
            _ => continue,
        };
        if tx.send(msg).is_err() {
            return Ok(());
        }
    }
}

fn parse_update(j: &serde_json::Value, payload: &[u8]) -> Result<Msg> {
    let f = |v: &serde_json::Value| v.as_f64().unwrap_or(0.0);
    let mut cams = Vec::new();
    for c in j["cams"].as_array().context("cams")? {
        let q = &c["q"];
        let t = &c["t"];
        let rot = UnitQuaternion::from_quaternion(Quaternion::new(f(&q[0]), f(&q[1]), f(&q[2]), f(&q[3])));
        cams.push(Placed {
            id: c["id"].as_u64().unwrap_or(0),
            t: f(&c["t_s"]),
            pose: Pose::from_parts(Translation3::new(f(&t[0]), f(&t[1]), f(&t[2])), rot),
            k: [f(&c["fx"]), f(&c["fy"]), f(&c["cx"]), f(&c["cy"])],
            size: (f(&c["w"]), f(&c["h"])),
        });
    }
    let m = j["npts"].as_u64().unwrap_or(0) as usize;
    if payload.len() != m * 15 {
        bail!("update payload {} bytes for {m} points", payload.len());
    }
    let (xyz, rgb) = payload.split_at(m * 12);
    let fl = |i: usize| f32::from_le_bytes(xyz[i * 4..i * 4 + 4].try_into().unwrap()) as f64;
    let points = (0..m).map(|i| (V3::new(fl(3 * i), fl(3 * i + 1), fl(3 * i + 2)), [rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2]])).collect();
    let info = format!(
        "{} ms, lag {} s, dropped {}, alignment {:.0}% inliers",
        j["ms"],
        j["lag_s"],
        j["dropped"],
        f(&j["align_inliers"]) * 100.0
    );
    Ok(Msg::Update { segment: j["segment"].as_u64().unwrap_or(0), cams, points, info })
}

/// Keyframe picker: the sharpest frame (variance of the Laplacian) of each `1/fps` window.
pub struct KeyframePicker {
    window: f64,
    cur: Option<(i64, f64, f64, Vec<u8>)>, // window index, sharpness, t, jpeg
}

impl KeyframePicker {
    pub fn new(fps: f64) -> Self {
        KeyframePicker { window: 1.0 / fps.max(0.05), cur: None }
    }

    /// Feed a frame; returns the keyframe of the previous window when a window closes.
    pub fn push(&mut self, t: f64, jpeg: &[u8]) -> Option<(f64, Vec<u8>)> {
        let w = (t / self.window).floor() as i64;
        let out = match &self.cur {
            Some((cw, ..)) if *cw != w => self.cur.take().map(|(_, _, t, j)| (t, j)),
            _ => None,
        };
        let s = sharpness(jpeg).unwrap_or(0.0);
        if self.cur.as_ref().is_none_or(|c| s > c.1) {
            self.cur = Some((w, s, t, jpeg.to_vec()));
        }
        out
    }
}

/// Variance of the Laplacian on a small grey version of the image: high = sharp.
pub fn sharpness(jpeg: &[u8]) -> Option<f64> {
    let img = image::load_from_memory(jpeg).ok()?.resize_exact(320, 192, image::imageops::FilterType::Triangle).to_luma8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let p = |x: usize, y: usize| img.as_raw()[y * w + x] as f64;
    let (mut s, mut s2, mut n) = (0.0, 0.0, 0.0);
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let l = p(x - 1, y) + p(x + 1, y) + p(x, y - 1) + p(x, y + 1) - 4.0 * p(x, y);
            s += l;
            s2 += l * l;
            n += 1.0;
        }
    }
    Some(s2 / n - (s / n).powi(2))
}

pub fn rotate180(jpeg: &[u8]) -> Result<Vec<u8>> {
    let img = image::load_from_memory(jpeg)?.rotate180().to_rgb8();
    let mut out = Vec::new();
    image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 92).encode_image(&img)?;
    Ok(out)
}

/// Frames for the live map: from the drone, or a recording replayed at its real pace.
pub enum Source {
    Live(std::sync::mpsc::Receiver<crate::protocol::VideoFrame>, Instant),
    Replay { frames: Vec<(f64, PathBuf)>, next: usize, start: Instant, speed: f64 },
}

impl Source {
    pub fn recording(dir: &Path, speed: f64) -> Result<Self> {
        let csv = std::fs::read_to_string(dir.join("frames.csv")).with_context(|| format!("{}/frames.csv", dir.display()))?;
        let frames: Vec<(f64, PathBuf)> = csv
            .lines()
            .skip(1)
            .filter_map(|l| {
                let f: Vec<&str> = l.split(',').collect();
                Some((f.get(1)?.parse().ok()?, dir.join(f.get(7)?)))
            })
            .collect();
        anyhow::ensure!(!frames.is_empty(), "no frames in {}", dir.display());
        Ok(Source::Replay { frames, next: 0, start: Instant::now(), speed })
    }

    /// Frames available now (time in seconds since the start), and whether the source ended.
    pub fn poll(&mut self) -> (Vec<(f64, Vec<u8>)>, bool) {
        match self {
            Source::Live(rx, t0) => {
                let mut v = Vec::new();
                loop {
                    match rx.try_recv() {
                        Ok(f) => v.push((t0.elapsed().as_secs_f64(), f.jpeg)),
                        Err(std::sync::mpsc::TryRecvError::Empty) => return (v, false),
                        Err(_) => return (v, true),
                    }
                }
            }
            Source::Replay { frames, next, start, speed } => {
                let now = start.elapsed().as_secs_f64() * *speed + frames[0].0;
                let mut v = Vec::new();
                while *next < frames.len() && frames[*next].0 <= now {
                    if let Ok(j) = std::fs::read(&frames[*next].1) {
                        v.push((frames[*next].0, j));
                    }
                    *next += 1;
                }
                (v, *next >= frames.len())
            }
        }
    }
}

/// Live map state: everything received so far, kept as a [`Scene`] (saved on the fly).
pub struct LiveMap {
    pub out: PathBuf,
    pub images: HashMap<u64, Vec<u8>>,
    sent: HashMap<u64, Vec<u8>>,
    pub updates: usize,
    scaled: bool,
    segment: u64,
    /// Summary of the last worker update (timing, lag), for status lines.
    pub last_info: String,
}

impl LiveMap {
    pub fn new(out: &Path) -> Result<Self> {
        std::fs::create_dir_all(out.join("images"))?;
        Ok(LiveMap { out: out.to_path_buf(), images: HashMap::new(), sent: HashMap::new(), updates: 0, scaled: false, segment: 0, last_info: String::from("waiting for the first result") })
    }

    pub fn remember(&mut self, id: u64, jpeg: Vec<u8>) {
        self.sent.insert(id, jpeg);
    }

    /// Fold a worker message into the scene; true when the scene changed.
    pub fn apply(&mut self, scene: &mut Scene, msg: Msg) -> bool {
        match msg {
            Msg::Ready(d) => eprintln!("[live-map] worker ready on {d}"),
            Msg::Log(m) => eprintln!("[live-map] worker: {m}"),
            Msg::Closed => eprintln!("[live-map] worker connection closed (see {}/worker.log)", self.out.display()),
            Msg::Update { segment, cams, points, info } => {
                if segment != self.segment {
                    // tracking was lost: the new segment has its own frame. Keep the old map on
                    // disk (when it is worth it) and start over in the viewer.
                    if scene.kfs.len() >= 10 {
                        let dir = self.out.join(format!("segment_{}", self.segment));
                        if let Err(e) = scene.save(&dir, &self.images) {
                            eprintln!("[live-map] could not archive segment: {e:#}");
                        }
                        eprintln!("[live-map] tracking lost: segment {} ({} keyframes) archived in {}", self.segment, scene.kfs.len(), dir.display());
                    }
                    scene.points.clear();
                    scene.kfs.clear();
                    scene.traj.clear();
                    self.images.clear();
                    self.segment = segment;
                }
                for c in cams {
                    let Some(jpeg) = self.sent.remove(&c.id) else { continue };
                    if !self.scaled {
                        // intrinsics at the worker's image size -> the stored image size
                        if let Ok(img) = image::load_from_memory(&jpeg) {
                            let (sx, sy) = (img.width() as f64 / c.size.0, img.height() as f64 / c.size.1);
                            let cam = &mut scene.cam;
                            (cam.width, cam.height) = (img.width(), img.height());
                            (cam.fx, cam.fy, cam.cx, cam.cy) = (c.k[0] * sx, c.k[1] * sy, c.k[2] * sx, c.k[3] * sy);
                            (cam.k1, cam.k2, cam.k3) = (0.0, 0.0, 0.0);
                            self.scaled = true;
                        }
                    }
                    let image = format!("kf_{:06}.jpg", c.id);
                    let _ = std::fs::write(self.out.join("images").join(&image), &jpeg);
                    self.images.insert(c.id, jpeg);
                    scene.traj.push((c.id, c.t, c.pose.inverse().translation.vector));
                    scene.kfs.push(SceneKf { pose: c.pose, frame: c.id, image });
                }
                scene.points.extend(points);
                self.updates += 1;
                self.last_info = info.clone();
                eprintln!("[live-map] update {}: {} keyframes, {} points | {info}", self.updates, scene.kfs.len(), scene.points.len());
                if self.updates % 5 == 0 {
                    self.save(scene);
                }
                return true;
            }
        }
        false
    }

    pub fn save(&self, scene: &Scene) {
        match scene.save(&self.out, &self.images) {
            Ok(()) => {}
            Err(e) => eprintln!("[live-map] could not save the scene: {e:#}"),
        }
    }
}

/// Empty scene with the user's camera (only its orientation flags matter until the first update).
pub fn empty_scene(cam: Camera) -> Scene {
    Scene { cam, points: Vec::new(), kfs: Vec::new(), traj: Vec::new(), mesh: Vec::new(), cmesh: Vec::new() }
}
