use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use minifb::{Key, KeyRepeat};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::Arc;
use std::time::{Duration, Instant};
use bumblebee::drone::{Drone, Trim};
use bumblebee::esp::EspLink;
use bumblebee::protocol::{DroneKind, Sticks, VideoFrame};
use bumblebee::recorder::Recorder;
use bumblebee::viewer::Viewer;
use bumblebee::{mission, sim};

#[derive(Parser)]
#[command(about = "Control cheap WiFi drones (RCFPVPro / KY UFO apps) from a computer")]
struct Cli {
    /// Drone family / app protocol
    #[arg(long, global = true, value_enum, default_value_t = DroneKind::Rcfpv)]
    drone: DroneKind,
    /// Drone IP. Default: 192.168.28.1 for rcfpv (also .25.1 / .24.1), 192.168.169.1 for kyufo
    #[arg(long, global = true)]
    ip: Option<String>,
    /// Go through the ESP32 USB bridge on this serial port (e.g. /dev/ttyACM0) instead of the PC's WiFi
    #[arg(long, global = true)]
    esp: Option<String>,
    /// Rotate the displayed video 180 degrees (camera mounted upside down)
    #[arg(long, global = true)]
    flip: bool,
    /// Drone WiFi SSID for the ESP32 bridge to join (see `esp-scan`)
    #[arg(long, global = true)]
    ssid: Option<String>,
    /// WiFi password (drones are usually open)
    #[arg(long, global = true, default_value = "")]
    password: String,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Read-only: request the video and report model / opflow / fps. Never sends flight commands.
    Probe {
        #[arg(long, default_value_t = 5)]
        seconds: u64,
        /// Save the first frame here
        #[arg(long)]
        snapshot: Option<PathBuf>,
    },
    /// Fly with the keyboard, video in a window.
    Fly {
        /// Record all frames to this directory (also toggled with R)
        #[arg(long)]
        record: Option<PathBuf>,
    },
    /// Record the video stream only (fly with the physical remote meanwhile).
    Record {
        out: PathBuf,
        #[arg(long, default_value_t = 60)]
        seconds: u64,
    },
    /// Run a mission script (see src/mission.rs for the syntax).
    Mission {
        file: PathBuf,
        #[arg(long)]
        record: Option<PathBuf>,
        /// Only parse and print the mission
        #[arg(long)]
        dry_run: bool,
        /// Don't open the video window
        #[arg(long)]
        no_view: bool,
    },
    /// Watch the video only (read-only: never sends flight commands). R = record, P = snapshot.
    View {
        #[arg(long)]
        record: Option<PathBuf>,
    },
    /// List WiFi networks seen by the ESP32 bridge (find the drone's SSID).
    EspScan,
    /// Show the ESP32 bridge status (optionally joining --ssid).
    EspStatus,
    /// Measure ESP32 -> PC USB throughput (to know if full video fits).
    EspBench {
        #[arg(long, default_value_t = 2_000_000)]
        bytes: u32,
    },
    /// Diagnose video lag: measures fps with control off / on (neutral frames, NO takeoff flag:
    /// motors stay off). Run with the drone on the ground.
    Diag {
        #[arg(long, default_value_t = 6)]
        seconds: u64,
    },
    /// Calibrate the camera from a recording of the checkerboard (see `calib-pattern`)
    Calibrate {
        /// Recording directory (from `view --record` / `record`)
        dir: PathBuf,
        /// Measured size of one printed square, in millimetres
        #[arg(long, default_value_t = 25.0)]
        square_mm: f64,
        #[arg(long, default_value_t = 40)]
        max_views: usize,
        /// Number of radial distortion coefficients (k1..k3) to estimate
        #[arg(long, default_value_t = 2)]
        dist_coeffs: usize,
        /// Camera pitch down from the drone's forward axis (degrees), stored in the file
        #[arg(long, default_value_t = 15.0)]
        tilt_deg: f64,
        #[arg(long, default_value = "camera.txt")]
        out: PathBuf,
    },
    /// Write a printable A4 checkerboard (SVG, and PDF if rsvg-convert is installed)
    CalibPattern {
        #[arg(default_value = "checkerboard.svg")]
        out: PathBuf,
    },
    /// Build a 3D map (SLAM) from a recording, a folder of JPEGs, or the live video (--live),
    /// save it as a scene folder, then open the 3D viewer
    Map {
        /// Recording dir (frames.csv + images/) or a folder of .jpg files
        source: Option<PathBuf>,
        /// Map from the live drone video instead (read-only, no flight command)
        #[arg(long)]
        live: bool,
        #[arg(long, default_value = "cameras/broadream-foldable.txt")]
        camera: PathBuf,
        /// Scene output dir (default: <source>/scene, or captures/map_<time> when live)
        #[arg(long)]
        out: Option<PathBuf>,
        /// Do not open the 3D viewer at the end
        #[arg(long)]
        no_view: bool,
    },
    /// Live dense map: keyframes are streamed to VGGT on a remote GPU machine over ssh, the
    /// returned cameras and points fill the 3D viewer as they arrive. Read-only: no flight command.
    LiveMap {
        /// Replay a recording dir (frames.csv + images/) at its real pace instead of the drone
        source: Option<PathBuf>,
        /// ssh destination running the worker (user@host or ~/.ssh/config alias)
        #[arg(long)]
        remote: String,
        /// Remote work dir holding venv/, vggt/ and hf/ (VGGT-1B weights)
        #[arg(long, default_value = "/tmp/bb")]
        remote_dir: String,
        /// Keyframes per second sent to VGGT (sharpest frame of each window)
        #[arg(long, default_value_t = 1.0)]
        kf_fps: f64,
        /// Replay speed for a recording
        #[arg(long, default_value_t = 1.0)]
        speed: f64,
        #[arg(long, default_value = "cameras/broadream-foldable.txt")]
        camera: PathBuf,
        /// Scene output dir (default: captures/livemap_<time>)
        #[arg(long)]
        out: Option<PathBuf>,
        /// No window: run until the recording ends, then render the scene to this JPEG
        #[arg(long)]
        snapshot: Option<PathBuf>,
        /// Stop after this many seconds of video
        #[arg(long)]
        seconds: Option<f64>,
        /// With --snapshot: every 0.5 s write the current video frame and 3D view
        /// (video_NNNNN.jpg, scene_NNNNN.jpg) to make a side-by-side video
        #[arg(long)]
        frames_dir: Option<PathBuf>,
    },
    /// Read-only RTSP check (KY UFO legacy family): print the stream description, play a few
    /// seconds of interleaved RTP and report what arrives. No flight command is sent.
    RtspProbe {
        #[arg(long, default_value_t = 7070)]
        port: u16,
        #[arg(long, default_value = "webcam")]
        path: String,
        #[arg(long, default_value_t = 5)]
        seconds: u64,
        /// Show the video in a window (until ESC) instead of only counting packets
        #[arg(long)]
        view: bool,
        /// Save the first decoded frame here
        #[arg(long)]
        snapshot: Option<PathBuf>,
    },
    /// Open a saved 3D scene in the viewer
    Scene {
        dir: PathBuf,
        /// Render the default view to this JPEG instead of opening a window
        #[arg(long)]
        snapshot: Option<PathBuf>,
        /// With --snapshot: render N frames turning once around the scene (<snapshot>_NNNN.jpg)
        #[arg(long)]
        orbit: Option<usize>,
        /// Camera distance factor for --snapshot / --orbit (< 1 = closer)
        #[arg(long, default_value_t = 1.0)]
        zoom: f64,
        /// Start from this keyframe camera's viewpoint
        #[arg(long)]
        kf: Option<usize>,
    },
    /// Fake drone for testing without hardware (use --ip 127.0.0.2 on both sides).
    FakeDrone {
        /// rcfpv only: optical-flow model (26-byte control frame)
        #[arg(long)]
        opflow: bool,
        /// kyufo only: which native library the fake drone imitates (gl = optical flow, tc)
        #[arg(long, value_enum, default_value_t = sim::KyufoVariant::Gl)]
        variant: sim::KyufoVariant,
        /// kyufo only: fraction of video fragments the fake drone drops (tests retransmission)
        #[arg(long, default_value_t = 0.0)]
        loss: f64,
        #[arg(long, default_value_t = 7)]
        model: u8,
        #[arg(long, default_value_t = 20)]
        fps: u32,
        /// Drift acceleration in m/s^2 (0 = perfectly calibrated drone)
        #[arg(long, default_value_t = 0.15)]
        drift: f64,
        /// Write ground-truth poses to this CSV
        #[arg(long)]
        truth: Option<PathBuf>,
    },
    /// Print a task-oriented cheat sheet (recipes, keys, files)
    Cheat {
        /// Layout width (default: $COLUMNS or the terminal width)
        #[arg(long)]
        width: Option<usize>,
    },
}

pub struct Conn {
    kind: DroneKind,
    ip: String,
    esp: Option<String>,
    ssid: Option<String>,
    password: String,
}

impl Conn {
    fn open_esp(&self) -> Result<Arc<EspLink>> {
        let port = self.esp.as_deref().context("--esp <serial port> is required for this command")?;
        let esp = Arc::new(EspLink::open(port)?);
        eprintln!("[esp] bridge firmware v{} on {port}", esp.status().version.unwrap_or(0));
        if let Some(ssid) = &self.ssid {
            esp.connect_wifi(ssid, &self.password)?;
        }
        Ok(esp)
    }

    /// Open the drone through the selected transport.
    fn drone(&self) -> Result<(Drone, Receiver<VideoFrame>)> {
        self.drone_esp().map(|(d, rx, _)| (d, rx))
    }

    /// Like `drone`, also returning the ESP32 bridge when one is used.
    fn drone_esp(&self) -> Result<(Drone, Receiver<VideoFrame>, Option<Arc<EspLink>>)> {
        let (d, rx, esp) = self.drone_inner()?;
        if self.kind == DroneKind::KyufoRtsp {
            // video needs an RTSP session (TCP) beside the UDP protocol
            let running = Arc::new(AtomicBool::new(true));
            std::mem::forget(bumblebee::rtsp::spawn_session(esp.clone(), self.ip.clone(), 7070, "webcam".into(), 7070, running));
        }
        Ok((d, rx, esp))
    }

    fn drone_inner(&self) -> Result<(Drone, Receiver<VideoFrame>, Option<Arc<EspLink>>)> {
        match &self.esp {
            None => Drone::connect(self.kind, &self.ip).map(|(d, rx)| (d, rx, None)),
            Some(_) => {
                if self.ssid.is_none() {
                    eprintln!("[esp] no --ssid given: using the bridge's current WiFi (run `bumblebee --esp PORT esp-scan` to find the drone)");
                }
                let esp = self.open_esp()?;
                let st = esp.wait_ready(Duration::from_secs(25))?;
                esp.set_ports(self.kind.ports())?;
                if self.ip != self.kind.default_ip() || self.kind != DroneKind::Rcfpv {
                    esp.set_target(self.ip.parse().context("bad --ip")?)?;
                } else if st.target.is_unspecified() {
                    esp.set_target(self.ip.parse()?)?;
                } else {
                    // forget an override left by another drone family (e.g. 192.168.1.1 for the
                    // K55): back to the DHCP gateway, which is the drone
                    esp.set_target(std::net::Ipv4Addr::UNSPECIFIED)?;
                }
                esp.set_verbose(false);
                let (d, rx) = Drone::with_link(esp.clone(), self.kind.new_protocol());
                Ok((d, rx, Some(esp)))
            }
        }
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    FLIP.store(cli.flip, Ordering::Relaxed);
    let ip = cli.ip.unwrap_or_else(|| cli.drone.default_ip().to_string());
    let conn = Conn { kind: cli.drone, ip, esp: cli.esp, ssid: cli.ssid, password: cli.password };
    match cli.cmd {
        Cmd::Probe { seconds, snapshot } => probe(&conn, seconds, snapshot),
        Cmd::Fly { record } => fly(&conn, record),
        Cmd::Record { out, seconds } => record(&conn, &out, seconds),
        Cmd::Mission { file, record, dry_run, no_view } => run_mission(&conn, &file, record, dry_run, !no_view),
        Cmd::View { record } => view(&conn, record),
        Cmd::Diag { seconds } => diag(&conn, seconds),
        Cmd::EspScan => {
            let esp = conn.open_esp()?;
            let list = esp.scan()?;
            println!("{:>5}  {:>3}  {:<6}  SSID", "RSSI", "CH", "AUTH");
            for e in list {
                println!("{:>5}  {:>3}  {:<6}  {}", e.rssi, e.channel, if e.open { "open" } else { "secure" }, e.ssid);
            }
            Ok(())
        }
        Cmd::EspStatus => {
            let esp = conn.open_esp()?;
            if conn.ssid.is_some() {
                esp.wait_ready(Duration::from_secs(25))?;
            }
            std::thread::sleep(Duration::from_millis(700));
            let s = esp.status();
            println!("{s:#?}\nstate: {}", s.state_str());
            Ok(())
        }
        Cmd::EspBench { bytes } => {
            let esp = conn.open_esp()?;
            esp.set_verbose(false);
            let bps = esp.bench(bytes)?;
            println!("ESP32 -> PC USB throughput: {:.0} KB/s ({:.2} Mbit/s)", bps / 1024.0, bps * 8.0 / 1e6);
            println!("MJPEG 640x480 @20fps needs ~400-800 KB/s.");
            Ok(())
        }
        Cmd::Calibrate { dir, square_mm, max_views, dist_coeffs, tilt_deg, out } => {
            bumblebee::calib::run::run(&dir, square_mm, max_views, dist_coeffs, tilt_deg, &out).map(|_| ())
        }
        Cmd::CalibPattern { out } => {
            let b = bumblebee::calib::pattern::Board::default();
            std::fs::write(&out, b.to_svg())?;
            println!("wrote {}", out.display());
            let pdf = out.with_extension("pdf");
            if std::process::Command::new("rsvg-convert").args(["-f", "pdf", "-o"]).arg(&pdf).arg(&out).status().is_ok_and(|s| s.success()) {
                println!("wrote {}", pdf.display());
            }
            println!("Print at 100% / actual size (no 'fit to page'), check the 50 mm ruler, keep it flat.");
            Ok(())
        }
        Cmd::Cheat { width } => Ok(bumblebee::cheat::print(width)?),
        Cmd::Map { source, live, camera, out, no_view } => map_cmd(&conn, source, live, &camera, out, no_view),
        Cmd::LiveMap { source, remote, remote_dir, kf_fps, speed, camera, out, snapshot, seconds, frames_dir } => live_map(&conn, source, remote, remote_dir, kf_fps, speed, &camera, out, snapshot, seconds, frames_dir),
        Cmd::RtspProbe { port, path, seconds, view, snapshot } => rtsp_probe(&conn, port, &path, seconds, view, snapshot),
        Cmd::Scene { dir, snapshot, kf, orbit, zoom } => {
            let mut scene = bumblebee::scene::Scene::load(&dir)?;
            match (orbit, &snapshot) {
                (Some(n), Some(snap)) => {
                    let stem = snap.with_extension("");
                    for i in 0..n {
                        let p = PathBuf::from(format!("{}_{i:04}.jpg", stem.display()));
                        let yaw = std::f64::consts::TAU * i as f64 / n as f64;
                        bumblebee::scene_view::snapshot_turned(&mut scene, &dir, &p, kf, yaw, zoom)?;
                    }
                    Ok(())
                }
                (None, Some(snap)) if zoom != 1.0 => bumblebee::scene_view::snapshot_turned(&mut scene, &dir, snap, kf, 0.0, zoom),
                _ => bumblebee::scene_view::run_full(&mut scene, &dir, "bumblebee scene", snapshot.as_deref(), kf),
            }
        }
        Cmd::FakeDrone { opflow, variant, loss, model, fps, drift, truth } => {
            let cfg = sim::SimConfig { ip: conn.ip.clone(), opflow, model_code: model, fps, drift, truth };
            match conn.kind {
                DroneKind::Rcfpv => sim::run(cfg),
                DroneKind::Kyufo => sim::run_kyufo(cfg, variant, loss),
            DroneKind::KyufoRtsp => anyhow::bail!("no fake drone for kyufo-rtsp yet"),
            }
        }
    }
}

fn map_cmd(conn: &Conn, source: Option<PathBuf>, live: bool, camera: &std::path::Path, out: Option<PathBuf>, no_view: bool) -> Result<()> {
    use bumblebee::scene::Mapper;
    use bumblebee::slam::tracker::{Slam, SlamConfig};
    let cam = bumblebee::camera::Camera::load(camera)?;
    let mut mapper = Mapper::new(Slam::new(cam, SlamConfig::default()));
    let status = |m: &Mapper, r: &bumblebee::slam::tracker::FrameResult| {
        format!("frame {} {:?} tracked {} | {} keyframes {} points | {:.0} ms", m.frames(), r.state, r.tracked, m.slam.map.kfs.len(), m.slam.map.good_points().count(), r.ms)
    };
    let out = if live {
        if source.is_some() {
            anyhow::bail!("give either a source or --live, not both");
        }
        let (drone, rx) = conn.drone()?;
        eprintln!("[map] live SLAM on video via {} (no flight command is sent) | ESC: stop and save", drone.link().describe());
        let mut v = Viewer::new("bumblebee map").map(|mut v| { v.flip = FLIP.load(Ordering::Relaxed); v })?;
        let t0 = Instant::now();
        let mut last_title = Instant::now();
        while v.is_open() && !v.pressed(Key::Escape) {
            // always process the newest frame: if the SLAM is slower than the video, skip frames
            let mut newest = None;
            while let Ok(f) = rx.try_recv() {
                newest = Some(f);
            }
            if let Some(f) = newest {
                let r = mapper.feed(&f.jpeg, t0.elapsed().as_secs_f64())?;
                v.set_frame(&f);
                if last_title.elapsed() > Duration::from_millis(300) {
                    v.win.set_title(&format!("bumblebee map | {}", status(&mapper, &r)));
                    last_title = Instant::now();
                }
            }
            v.update()?;
        }
        out.unwrap_or_else(|| PathBuf::from(format!("captures/map_{}", unix_ts())))
    } else {
        let src = source.context("give a recording dir / jpg folder, or --live")?;
        let csv = src.join("frames.csv");
        let frames: Vec<(f64, PathBuf)> = if csv.exists() {
            std::fs::read_to_string(&csv)?
                .lines()
                .skip(1)
                .filter_map(|l| {
                    let f: Vec<&str> = l.split(',').collect();
                    Some((f.get(1)?.parse().ok()?, src.join(f.get(7)?)))
                })
                .collect()
        } else {
            let mut v: Vec<PathBuf> = std::fs::read_dir(&src)?
                .filter_map(|e| e.ok().map(|e| e.path()))
                .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("jpg") || x.eq_ignore_ascii_case("jpeg")))
                .collect();
            v.sort();
            v.into_iter().enumerate().map(|(i, p)| (i as f64 / 20.0, p)).collect()
        };
        anyhow::ensure!(!frames.is_empty(), "no frames found in {}", src.display());
        eprintln!("[map] {} frames from {}", frames.len(), src.display());
        for (i, (t, p)) in frames.iter().enumerate() {
            let r = mapper.feed(&std::fs::read(p)?, *t)?;
            if i % 100 == 0 || i + 1 == frames.len() {
                eprintln!("[map] {}", status(&mapper, &r));
            }
        }
        out.unwrap_or_else(|| src.join("scene"))
    };
    let mut scene = mapper.scene();
    scene.save(&out, &mapper.images)?;
    eprintln!("[map] scene saved to {} ({} points, {} keyframes) — reopen with `bumblebee scene {}`", out.display(), scene.points.len(), scene.kfs.len(), out.display());
    if !no_view {
        bumblebee::scene_view::run(&mut scene, &out, "bumblebee scene")?;
    }
    Ok(())
}

fn live_map(conn: &Conn, source: Option<PathBuf>, remote: String, remote_dir: String, kf_fps: f64, speed: f64, camera: &std::path::Path, out: Option<PathBuf>, snapshot: Option<PathBuf>, seconds: Option<f64>, frames_dir: Option<PathBuf>) -> Result<()> {
    use bumblebee::livemap::{self, KeyframePicker, LiveMap, Remote, Source, Worker};
    let cam = bumblebee::camera::Camera::load(camera)?;
    let out = out.unwrap_or_else(|| PathBuf::from(format!("captures/livemap_{}", unix_ts())));
    let mut map = LiveMap::new(&out)?;
    // the drone handle must outlive the loop: it keeps the video link alive
    let mut _drone = None;
    let mut src = match &source {
        Some(dir) => Source::recording(dir, speed)?,
        None => {
            let (drone, rx) = conn.drone()?;
            eprintln!("[live-map] video via {} (no flight command is sent)", drone.link().describe());
            _drone = Some(drone);
            Source::Live(rx, Instant::now())
        }
    };
    eprintln!("[live-map] starting the VGGT worker on {remote}:{remote_dir} (model load takes ~40 s)");
    let mut worker = Worker::start(&Remote { host: remote.clone(), dir: remote_dir }, &out.join("worker.log"))?;
    // wait for the model before streaming, so the first keyframes are not stale
    loop {
        match worker.rx.recv_timeout(Duration::from_secs(300)) {
            Ok(livemap::Msg::Ready(d)) => {
                eprintln!("[live-map] worker ready on {d} | ESC in the viewer: stop and save");
                break;
            }
            Ok(livemap::Msg::Log(m)) => eprintln!("[live-map] worker: {m}"),
            _ => anyhow::bail!("the worker did not start, see {}/worker.log", out.display()),
        }
    }
    if let Source::Replay { start, .. } = &mut src {
        *start = Instant::now();
    }
    let mut picker = KeyframePicker::new(kf_fps);
    // video window next to the 3D view (both on this thread, pumped by the scene viewer's poll)
    let mut video = if snapshot.is_none() {
        let mut v = Viewer::new("bumblebee live-map | video")?;
        v.flip = cam.upside_down != FLIP.load(Ordering::Relaxed);
        v.win.set_target_fps(0); // the scene window already paces the loop
        Some(v)
    } else {
        None
    };
    let mut last_title = Instant::now();
    let mut scene = livemap::empty_scene(cam);
    let (mut next_id, mut sent) = (0u64, 0usize);
    let ended = std::cell::Cell::new(false);
    let mut err: Option<anyhow::Error> = None;
    let mut t_first: Option<f64> = None;
    let latest = std::cell::RefCell::new(None::<Vec<u8>>);
    let mut poll = |scene: &mut bumblebee::scene::Scene| -> bool {
        if !ended.get() {
            let (frames, mut end) = src.poll();
            if let Some((_, jpeg)) = frames.last() {
                if let Some(v) = video.as_mut() {
                    v.set_jpeg(jpeg);
                }
                *latest.borrow_mut() = Some(jpeg.clone());
            }
            for (t, jpeg) in frames {
                if seconds.is_some_and(|s| t - t_first.get_or_insert(t).to_owned() > s) {
                    end = true;
                    break;
                }
                if let Some((t, kf)) = picker.push(t, &jpeg) {
                    let kf = if cam.upside_down { livemap::rotate180(&kf).unwrap_or(kf) } else { kf };
                    if err.is_none() {
                        if let Err(e) = worker.send_frame(next_id, t, &kf) {
                            err = Some(e);
                        }
                    }
                    map.remember(next_id, kf);
                    next_id += 1;
                    sent += 1;
                }
            }
            if end {
                ended.set(true);
                eprintln!("[live-map] end of the recording ({sent} keyframes sent), waiting for the last results");
            }
        }
        let mut changed = false;
        while let Ok(m) = worker.rx.try_recv() {
            changed |= map.apply(scene, m);
        }
        if let Some(v) = video.as_mut() {
            if v.is_open() {
                if last_title.elapsed() > Duration::from_millis(500) {
                    v.win.set_title(&format!(
                        "bumblebee live-map | video | {sent} keyframes sent, {} placed | {}",
                        scene.kfs.len(),
                        map.last_info
                    ));
                    last_title = Instant::now();
                }
                let _ = v.update();
            }
        }
        changed
    };
    if snapshot.is_some() {
        if let Some(d) = &frames_dir {
            std::fs::create_dir_all(d)?;
        }
        let (mut tick, mut n, mut have_scene) = (Instant::now(), 0usize, false);
        while !ended.get() {
            let changed = poll(&mut scene);
            if let Some(d) = &frames_dir {
                if changed && !scene.kfs.is_empty() {
                    bumblebee::scene_view::run_full(&mut scene, &out, "", Some(&d.join("scene_latest.jpg")), None)?;
                    have_scene = true;
                }
                if tick.elapsed() >= Duration::from_millis(500) {
                    tick += Duration::from_millis(500);
                    if let Some(j) = latest.borrow().as_ref() {
                        let j = if cam.upside_down { livemap::rotate180(j).unwrap_or_else(|_| j.clone()) } else { j.clone() };
                        std::fs::write(d.join(format!("video_{n:05}.jpg")), j)?;
                        if have_scene {
                            std::fs::copy(d.join("scene_latest.jpg"), d.join(format!("scene_{n:05}.jpg")))?;
                        }
                        n += 1;
                    }
                }
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    } else {
        bumblebee::scene_view::run_live(&mut scene, &out, "bumblebee live-map", &mut poll)?;
    }
    if let Some(e) = err {
        eprintln!("[live-map] sending to the worker failed: {e:#}");
    }
    eprintln!("[live-map] stopping the worker");
    worker.finish(&mut |m| { map.apply(&mut scene, m); }, Duration::from_secs(60));
    map.save(&scene);
    eprintln!("[live-map] scene saved to {} ({} keyframes, {} points) — reopen with `bumblebee scene {}`", out.display(), scene.kfs.len(), scene.points.len(), out.display());
    if let Some(snap) = snapshot {
        bumblebee::scene_view::run_full(&mut scene, &out, "bumblebee live-map", Some(&snap), None)?;
    }
    Ok(())
}

fn rtsp_probe(conn: &Conn, port: u16, path: &str, seconds: u64, view: bool, snapshot: Option<PathBuf>) -> Result<()> {
    use bumblebee::link::Link;
    use bumblebee::rtsp::{Rtsp, Transport};
    let esp = match &conn.esp {
        Some(_) => {
            let esp = conn.open_esp()?;
            esp.wait_ready(Duration::from_secs(25))?;
            esp.set_target(conn.ip.parse().context("bad --ip")?)?;
            std::thread::sleep(Duration::from_millis(700)); // let a status report confirm the target
            // RTP arrives by UDP on the bridge's port 7070: relay it raw
            esp.set_ports(bumblebee::protocol::Ports { drone: 7099, local_control: 7060, local_video: 7070, single_socket: false })?;
            esp.set_verbose(false);
            eprintln!("[rtsp] via bridge, drone {}", esp.status().target);
            Some(esp)
        }
        None => None,
    };
    let url = format!("rtsp://{}:{port}/{path}", conn.ip);
    let esp_rx = esp.clone();
    // direct mode: our own UDP socket for RTP
    let udp = if esp.is_none() {
        let u = std::net::UdpSocket::bind("0.0.0.0:7070")?;
        u.set_read_timeout(Some(Duration::from_millis(200)))?;
        Some(u)
    } else {
        None
    };
    let t = Transport::connect(esp, &conn.ip, port)?;
    eprintln!("[rtsp] TCP connected to {}:{port}", conn.ip);
    let mut r = Rtsp::new(t, &url);
    let o = r.request("OPTIONS", None, &[])?;
    eprintln!("[rtsp] OPTIONS -> {} {}", o.status, o.header("Public").unwrap_or(""));
    let d = r.request("DESCRIBE", None, &[("Accept", "application/sdp")])?;
    eprintln!("[rtsp] DESCRIBE -> {}\n{}", d.status, d.body.trim());
    // first media track control URL
    let base = d.header("Content-Base").unwrap_or(&url).trim_end_matches('/').to_string();
    let ctrl = d.body.lines().filter_map(|l| l.strip_prefix("a=control:")).map(|c| c.trim().to_string()).find(|c| c != "*");
    let track = match ctrl {
        Some(c) if c.starts_with("rtsp://") => c,
        Some(c) => format!("{base}/{c}"),
        None => base.clone(),
    };
    // the drone refuses RTP interleaved in TCP (461): ask for UDP to port 7070 (bridge-relayed)
    let su = r.request("SETUP", Some(&track), &[("Transport", "RTP/AVP;unicast;client_port=7070-7071")])?;
    eprintln!("[rtsp] SETUP {track} -> {} transport={} session={}", su.status, su.header("Transport").unwrap_or("?"), su.header("Session").unwrap_or("?"));
    if su.status != 200 {
        anyhow::bail!("SETUP refused ({})", su.status);
    }
    let pl = r.request("PLAY", None, &[("Range", "npt=0.000-")])?;
    eprintln!("[rtsp] PLAY -> {}", pl.status);
    // legacy control channel: heartbeat 01 01 every second on UDP 7099 (UdpComm), otherwise
    // the drone stops streaming after a while. Not a flight command.
    let hb_sock = if esp_rx.is_none() { Some(std::net::UdpSocket::bind("0.0.0.0:0")?) } else { None };
    let send_hb = |hb_sock: &Option<std::net::UdpSocket>| {
        match (&esp_rx, hb_sock) {
            (Some(e), _) => {
                let _ = e.send_ctrl_port(&[0x01, 0x01]);
            }
            (None, Some(u)) => {
                let _ = u.send_to(&[0x01, 0x01], format!("{}:7099", conn.ip));
            }
            _ => {}
        }
    };
    send_hb(&hb_sock);
    let mut last_hb = Instant::now();
    let mut replies = 0u32;
    let mut win = if view { Some(Viewer::new("bumblebee kyufo video").map(|mut v| { v.flip = FLIP.load(Ordering::Relaxed); v })?) } else { None };
    let mut dec = bumblebee::rtsp::RtpJpeg::default();
    let t0 = Instant::now();
    let (mut pkts, mut bytes) = (0u64, 0u64);
    let mut last_ka = Instant::now();
    let mut last_title = Instant::now();
    let mut snap = snapshot;
    loop {
        if let Some(w) = &win {
            if !w.is_open() || w.pressed(Key::Escape) {
                break;
            }
        } else if t0.elapsed() > Duration::from_secs(seconds) {
            break;
        }
        // drain everything that is waiting (the window refresh paces this loop at ~60 Hz,
        // the drone sends ~300 packets/s): only the newest complete frame is displayed
        let mut newest: Option<Vec<u8>> = None;
        let mut wait = Duration::from_millis(30);
        for _ in 0..4000 {
            let pkt = match (&esp_rx, &udp) {
                (Some(e), _) => e.recv(wait),
                (None, Some(u)) => {
                    let _ = u.set_read_timeout(Some(wait));
                    let mut b = vec![0u8; 2048];
                    u.recv_from(&mut b).ok().map(|(n, _)| { b.truncate(n); b })
                }
                _ => None,
            };
            let Some(p) = pkt else { break };
            wait = Duration::from_millis(1);
            if p.len() < 16 || p[0] >> 6 != 2 {
                // reply on the control channel: [device code, camera-reset mode, screen state]
                replies += 1;
                if replies <= 3 {
                    eprintln!("[kyufo-lw] control reply: {:02x?}", &p[..p.len().min(16)]);
                }
                continue;
            }
            pkts += 1;
            bytes += p.len() as u64;
            if pkts == 1 {
                eprintln!("[rtsp] first RTP packet: {:02x?}", &p[..p.len().min(28)]);
            }
            if let Some(jpg) = dec.push(&p) {
                if let Some(path) = snap.take() {
                    std::fs::write(&path, &jpg)?;
                    eprintln!("[rtsp] saved {}", path.display());
                }
                newest = Some(jpg);
            }
        }
        if let (Some(w), Some(jpg)) = (win.as_mut(), newest) {
            w.set_frame(&VideoFrame { frame_id: 0, flags: Default::default(), jpeg: jpg });
        }
        if let Some(w) = win.as_mut() {
            w.update()?;
            if last_title.elapsed() > Duration::from_secs(1) {
                let s = t0.elapsed().as_secs_f64();
                w.win.set_title(&format!("bumblebee kyufo video | {:.1} fps | {:.0} KB/s | broken {}", dec.frames as f64 / s, bytes as f64 / s / 1024.0, dec.broken));
                last_title = Instant::now();
            }
        }
        if last_hb.elapsed() > Duration::from_secs(1) {
            if t0.elapsed().as_secs() % 2 == 0 {
                let es = esp_rx.as_ref().map(|e| { let st = e.status(); format!(" | bridge udp_rx {} usb_dropped {}", st.udp_rx, st.usb_dropped) }).unwrap_or_default();
                eprintln!("[stats] t={:.0}s pkts {pkts} frames {} broken {} replies {replies}{es}", t0.elapsed().as_secs_f64(), dec.frames, dec.broken);
            }
            send_hb(&hb_sock);
            last_hb = Instant::now();
        }
        if last_ka.elapsed() > Duration::from_secs(5) {
            // RTSP session keep-alive: this server drops the stream ~15 s after PLAY otherwise
            match r.request("GET_PARAMETER", None, &[]) {
                Ok(resp) if resp.status == 200 => {}
                _ => {
                    let _ = r.request("OPTIONS", None, &[]);
                }
            }
            last_ka = Instant::now();
        }
    }
    let s = t0.elapsed().as_secs_f64();
    eprintln!("[rtsp] {pkts} RTP packets, {} frames ({:.1} fps), {} broken, {:.0} KB/s", dec.frames, dec.frames as f64 / s, dec.broken, bytes as f64 / s / 1024.0);
    let _ = r.request("TEARDOWN", None, &[]);
    r.t.close();
    Ok(())
}

fn print_info(d: &Drone) {
    let i = d.info();
    let tel = match i.telemetry.device_code {
        Some(c) => format!(" device_code={c} mcu_msgs={}", i.telemetry.mcu_messages),
        None => String::new(),
    };
    eprintln!(
        "[{}] video={} fps={:.1} ok={} dropped={} model={} opflow={} remote_photo={} remote_rec={} armed={}{tel}",
        i.variant, i.got_video, i.fps, i.frames_ok, i.frames_dropped, i.model_code, i.opflow, i.remote_photo_presses, i.remote_record_state, d.is_armed()
    );
}

fn probe(conn: &Conn, seconds: u64, snapshot: Option<PathBuf>) -> Result<()> {
    let (drone, rx) = conn.drone()?;
    eprintln!("Requesting video via {} (no flight command is sent)...", drone.link().describe());
    let end = Instant::now() + Duration::from_secs(seconds);
    let mut first = true;
    let mut last_print = Instant::now();
    while Instant::now() < end {
        if let Ok(f) = rx.recv_timeout(Duration::from_millis(200)) {
            if first {
                first = false;
                let img = image::load_from_memory_with_format(&f.jpeg, image::ImageFormat::Jpeg)?;
                eprintln!("first frame: {}x{}, {} bytes, flags={:?}", img.width(), img.height(), f.jpeg.len(), f.flags);
                if let Some(p) = &snapshot {
                    std::fs::write(p, &f.jpeg)?;
                    eprintln!("saved {}", p.display());
                }
            }
        }
        if last_print.elapsed() > Duration::from_secs(1) {
            print_info(&drone);
            last_print = Instant::now();
        }
    }
    if first {
        match conn.kind {
            DroneKind::Rcfpv => eprintln!("No video received. Are you connected to the drone's WiFi? Try --ip 192.168.25.1 / 192.168.24.1, or --drone kyufo, and check `ip addr`."),
            DroneKind::Kyufo => eprintln!("No video received. Are you connected to the drone's WiFi (e.g. FLOW-xxxx)? The drone should be 192.168.169.1 (check `ip addr` / `ip route`); also try --drone rcfpv or --drone kyufo-rtsp."),
            DroneKind::KyufoRtsp => eprintln!("No video received. The drone should be 192.168.1.1 (FLOW_WIFI-xxxx network); also try --drone kyufo."),
        }
    }
    Ok(())
}

fn record(conn: &Conn, out: &PathBuf, seconds: u64) -> Result<()> {
    let (drone, rx) = conn.drone()?;
    let mut rec = Recorder::new(out)?;
    let end = Instant::now() + Duration::from_secs(seconds);
    while Instant::now() < end {
        if let Ok(f) = rx.recv_timeout(Duration::from_millis(200)) {
            rec.save(&f, Sticks::default())?;
        }
    }
    print_info(&drone);
    eprintln!("{} frames in {}", rec.count(), out.display());
    Ok(())
}

fn ctrlc_flag() -> Result<Arc<AtomicBool>> {
    let abort = Arc::new(AtomicBool::new(false));
    let a = abort.clone();
    ctrlc::set_handler(move || {
        eprintln!("\n[ctrl-c] aborting -> landing");
        a.store(true, Ordering::Relaxed);
    })?;
    Ok(abort)
}

fn run_mission(conn: &Conn, file: &PathBuf, record: Option<PathBuf>, dry_run: bool, show: bool) -> Result<()> {
    let src = std::fs::read_to_string(file).with_context(|| format!("read {}", file.display()))?;
    let steps = mission::parse(&src)?;
    if dry_run {
        for s in &steps {
            println!("{s:?}");
        }
        return Ok(());
    }
    let abort = ctrlc_flag()?;
    let (drone, rx) = conn.drone()?;
    // Wait for video so we know which frame format (std / opflow) the drone wants.
    let t0 = Instant::now();
    while !drone.info().got_video {
        if t0.elapsed() > Duration::from_secs(5) {
            anyhow::bail!("no video from the drone after 5 s, refusing to fly blind (frame format unknown)");
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    print_info(&drone);
    let drone = Arc::new(drone);

    // The mission runs on its own thread; the main thread shows video + records.
    let mission_thread = {
        let (drone, abort) = (drone.clone(), abort.clone());
        std::thread::spawn(move || {
            let res = mission::run(&drone, &steps, &abort);
            if let Err(e) = &res {
                eprintln!("[mission] {e} -> landing");
                drone.neutral();
                drone.land();
                std::thread::sleep(Duration::from_secs(3));
            }
            res
        })
    };

    let mut rec = record.map(|d| Recorder::new(&d)).transpose()?;
    let mut viewer = if show {
        eprintln!("[view] ESC = abort mission and land | SPACE = emergency stop (motors off)");
        Some(Viewer::new("bumblebee mission").map(|mut v| { v.flip = FLIP.load(Ordering::Relaxed); v })?)
    } else {
        None
    };
    let mut last_title = Instant::now();
    while !mission_thread.is_finished() {
        match rx.recv_timeout(Duration::from_millis(15)) {
            Ok(f) => {
                if let Some(r) = rec.as_mut() {
                    r.save(&f, Sticks::default())?;
                }
                if let Some(v) = viewer.as_mut() {
                    v.set_frame(&f);
                }
            }
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
            Err(_) => {}
        }
        if let Some(v) = viewer.as_mut() {
            v.update()?;
            if v.pressed(Key::Space) {
                drone.emergency_stop();
                abort.store(true, Ordering::Relaxed);
                eprintln!("EMERGENCY STOP");
            }
            if v.pressed(Key::Escape) || !v.is_open() {
                abort.store(true, Ordering::Relaxed);
            }
            if last_title.elapsed() > Duration::from_millis(500) {
                let i = drone.info();
                v.win.set_title(&format!("bumblebee mission | {:.0} fps | model {} | opflow {}", i.fps, i.model_code, i.opflow));
                last_title = Instant::now();
            }
        }
    }
    let res = mission_thread.join().map_err(|_| anyhow::anyhow!("mission thread panicked"))?;
    if let Some(r) = rec {
        eprintln!("recorded {} frames in {}", r.count(), r.dir().display());
    }
    res
}

fn diag(conn: &Conn, seconds: u64) -> Result<()> {
    let (drone, rx, esp) = conn.drone_esp()?;
    let measure = |label: &str| {
        let t0 = Instant::now();
        let i0 = drone.info();
        let (d0, b0) = esp.as_ref().map(|e| (e.status().usb_dropped, e.status().usb_tx_bytes)).unwrap_or((0, 0));
        while t0.elapsed() < Duration::from_secs(seconds) {
            while rx.try_recv().is_ok() {}
            std::thread::sleep(Duration::from_millis(20));
        }
        let i1 = drone.info();
        let ok = i1.frames_ok - i0.frames_ok;
        let dropped = i1.frames_dropped - i0.frames_dropped;
        let esp_s = esp
            .as_ref()
            .map(|e| {
                let s = e.status();
                format!(
                    " | esp: usb {:.0} KB/s, dropped pkts {}, rssi {}",
                    s.usb_tx_bytes.wrapping_sub(b0) as f64 / 1024.0 / seconds as f64,
                    s.usb_dropped.wrapping_sub(d0),
                    s.rssi
                )
            })
            .unwrap_or_default();
        println!("{label:<46} {:5.1} fps  ok={ok:<4} dropped={dropped:<4}{esp_s}", ok as f64 / seconds as f64);
    };
    std::thread::sleep(Duration::from_secs(2));
    measure("1. control OFF");
    drone.arm(); // neutral sticks, no flags: motors stay off
    if let Some(e) = &esp {
        *e.ctrl_keepalive.lock().unwrap() = Duration::ZERO;
        measure("2. control ON, PC->ESP 25 msg/s (old behaviour)");
        *e.ctrl_keepalive.lock().unwrap() = Duration::from_millis(200);
        measure("3. control ON, PC->ESP 5 msg/s (new behaviour)");
    } else {
        measure("2. control ON (direct UDP)");
    }
    drone.disarm();
    std::thread::sleep(Duration::from_secs(1));
    measure("4. control OFF again");
    Ok(())
}

fn view(conn: &Conn, record: Option<PathBuf>) -> Result<()> {
    let (drone, rx) = conn.drone()?;
    eprintln!("[view] read-only video via {} | R record | P snapshot | ESC quit", drone.link().describe());
    let mut v = Viewer::new("bumblebee view").map(|mut v| { v.flip = FLIP.load(Ordering::Relaxed); v })?;
    let mut rec = record.map(|d| Recorder::new(&d)).transpose()?;
    let mut last: Option<VideoFrame> = None;
    let mut last_title = Instant::now();
    while v.is_open() && !v.pressed(Key::Escape) {
        let mut newest = None;
        while let Ok(f) = rx.try_recv() {
            if let Some(r) = rec.as_mut() {
                r.save(&f, Sticks::default())?;
            }
            newest = Some(f);
        }
        if let Some(f) = newest {
            v.set_frame(&f);
            last = Some(f);
        }
        if v.pressed(Key::R) {
            rec = match rec.take() {
                Some(r) => {
                    eprintln!("recording stopped: {} frames in {}", r.count(), r.dir().display());
                    None
                }
                None => {
                    let dir = PathBuf::from(format!("captures/{}", unix_ts()));
                    eprintln!("recording to {}", dir.display());
                    Some(Recorder::new(&dir)?)
                }
            };
        }
        if v.pressed(Key::P) {
            if let Some(f) = &last {
                std::fs::create_dir_all("captures")?;
                let p = format!("captures/snap_{}.jpg", unix_ts());
                std::fs::write(&p, &f.jpeg)?;
                eprintln!("saved {p}");
            }
        }
        if last_title.elapsed() > Duration::from_millis(500) {
            let i = drone.info();
            let r = if rec.is_some() { " | REC" } else { "" };
            v.win.set_title(&format!("bumblebee view | {:.0} fps | ok {} dropped {}{r}", i.fps, i.frames_ok, i.frames_dropped));
            last_title = Instant::now();
        }
        v.update()?;
    }
    if let Some(r) = rec {
        eprintln!("recorded {} frames in {}", r.count(), r.dir().display());
    }
    Ok(())
}

const HELP: &str = "\
Keys (AZERTY or QWERTY):
  C gyro calibrate (on the ground, flat!) | T takeoff | L land | SPACE emergency stop (motors off!)
  Z/W forward  S back  Q/A left  D right   (pitch / roll)
  Up/Down throttle   Left/Right yaw
  SHIFT + Z/Q/S/D or SHIFT + Left/Right: trim (compensate drift; saved in bumblebee-trim.txt) | 0 reset trim
  1/2/3 speed low/mid/high (like the app: 1/3, 1/2, full; starts LOW)
  F flip (in the direction held, default forward) | H headless toggle
  V switch camera | R record toggle | P snapshot | ESC land and quit";

static FLIP: AtomicBool = AtomicBool::new(false);

const TRIM_FILE: &str = "bumblebee-trim.txt";

fn load_trim() -> Trim {
    let v: Vec<i32> = std::fs::read_to_string(TRIM_FILE)
        .unwrap_or_default()
        .split_whitespace()
        .filter_map(|x| x.parse().ok())
        .collect();
    match v[..] {
        [roll, pitch, yaw] => Trim { roll, pitch, yaw },
        _ => Trim::default(),
    }
}

fn fly(conn: &Conn, record: Option<PathBuf>) -> Result<()> {
    eprintln!("{HELP}");
    let (drone, rx) = conn.drone()?;
    drone.set_trim(load_trim());
    eprintln!("trim: {:?}", drone.trim());
    let mut v = Viewer::new("bumblebee").map(|mut v| { v.flip = FLIP.load(Ordering::Relaxed); v })?;
    let mut rec: Option<Recorder> = record.map(|d| Recorder::new(&d)).transpose()?;
    let mut speed = 1.0f32 / 3.0;
    let mut last_print = Instant::now();
    let mut quit_at: Option<Instant> = None;
    let mut sticks = Sticks::default();
    let mut snap_n = 0;
    let mut last_frame: Option<VideoFrame> = None;
    let mut last_frame_at = Instant::now();
    let mut link_lost = false;
    let mut calibrated = false;

    while v.is_open() {
        if let Some(t) = quit_at {
            if t.elapsed() > Duration::from_secs(2) {
                break;
            }
        }
        let win = &v.win;
        let down = |k: &[Key]| k.iter().any(|k| win.is_key_down(*k));
        let pressed = |k: &[Key]| k.iter().any(|k| win.is_key_pressed(*k, KeyRepeat::No));
        let shift = down(&[Key::LeftShift, Key::RightShift]);

        if pressed(&[Key::Space]) {
            drone.emergency_stop();
            eprintln!("EMERGENCY STOP");
        }
        if pressed(&[Key::T]) {
            if !calibrated {
                eprintln!("WARNING: takeoff without calibrating (C) this session — expect drift");
            }
            drone.takeoff();
            eprintln!("takeoff");
        }
        if pressed(&[Key::L]) {
            drone.land();
            eprintln!("land");
        }
        if pressed(&[Key::C]) {
            drone.calibrate();
            calibrated = true;
            eprintln!("calibrate");
        }
        if pressed(&[Key::H]) {
            drone.set_headless(!drone.headless());
            eprintln!("headless={}", drone.headless());
        }
        if pressed(&[Key::V]) {
            drone.switch_camera()?;
        }
        if pressed(&[Key::Key1]) {
            speed = 1.0 / 3.0;
            eprintln!("speed low");
        }
        if pressed(&[Key::Key2]) {
            speed = 0.5;
            eprintln!("speed mid");
        }
        if pressed(&[Key::Key3]) {
            speed = 1.0;
            eprintln!("speed high");
        }
        if pressed(&[Key::R]) {
            rec = match rec.take() {
                Some(r) => {
                    eprintln!("recording stopped: {} frames in {}", r.count(), r.dir().display());
                    None
                }
                None => {
                    let dir = PathBuf::from(format!("captures/{}", unix_ts()));
                    eprintln!("recording to {}", dir.display());
                    Some(Recorder::new(&dir)?)
                }
            };
        }
        if pressed(&[Key::P]) {
            if let Some(f) = &last_frame {
                std::fs::create_dir_all("captures")?;
                let p = format!("captures/snap_{}_{snap_n}.jpg", unix_ts());
                std::fs::write(&p, &f.jpeg)?;
                snap_n += 1;
                eprintln!("saved {p}");
            }
        }
        if pressed(&[Key::Escape]) && quit_at.is_none() {
            drone.neutral();
            if drone.is_armed() {
                drone.land();
            }
            quit_at = Some(Instant::now());
            eprintln!("landing and quitting...");
        }

        // Trim (shift + direction), step 2 like the app.
        let mut t = drone.trim();
        let before = t;
        if shift {
            if pressed(&[Key::Z, Key::W]) { t.pitch += 2; }
            if pressed(&[Key::S]) { t.pitch -= 2; }
            if pressed(&[Key::D]) { t.roll += 2; }
            if pressed(&[Key::Q, Key::A]) { t.roll -= 2; }
            if pressed(&[Key::Right]) { t.yaw += 2; }
            if pressed(&[Key::Left]) { t.yaw -= 2; }
        }
        if pressed(&[Key::Key0, Key::NumPad0]) {
            t = Trim::default();
        }
        if t != before {
            drone.set_trim(t);
            let t = drone.trim();
            let _ = std::fs::write(TRIM_FILE, format!("{} {} {}\n", t.roll, t.pitch, t.yaw));
            eprintln!("trim roll={} pitch={} yaw={}", t.roll, t.pitch, t.yaw);
        }

        let amp = (127.0 * speed) as i32;
        let axis = |pos: bool, neg: bool| if shift { 0 } else { (pos as i32 - neg as i32) * amp };
        let pitch = axis(down(&[Key::Z, Key::W]), down(&[Key::S]));
        let roll = axis(down(&[Key::D]), down(&[Key::Q, Key::A]));
        let thr = axis(down(&[Key::Up]), down(&[Key::Down]));
        let yaw = axis(down(&[Key::Right]), down(&[Key::Left]));
        if pressed(&[Key::F]) {
            let (r, p) = if roll == 0 && pitch == 0 { (0, 1) } else { (roll, pitch) };
            drone.flip(r, p);
            eprintln!("flip");
        } else if quit_at.is_none() {
            let s = Sticks::from_offsets(roll, pitch, thr, yaw);
            if s != sticks {
                sticks = s;
                drone.set_sticks(s);
            }
        }

        // Latest frame only.
        let mut newest = None;
        while let Ok(f) = rx.try_recv() {
            newest = Some(f);
        }
        if let Some(f) = newest {
            if let Some(r) = rec.as_mut() {
                r.save(&f, sticks)?;
            }
            v.set_frame(&f);
            last_frame = Some(f);
            last_frame_at = Instant::now();
            if link_lost {
                link_lost = false;
                eprintln!("video back");
            }
        }
        if last_frame.is_some() && !link_lost && last_frame_at.elapsed() > Duration::from_millis(1500) {
            link_lost = true;
            eprintln!("!!! LINK LOST: no video for 1.5 s (drone off? out of range? battery?) !!!");
        }
        v.update()?;

        if last_print.elapsed() > Duration::from_millis(500) {
            print_info(&drone);
            let i = drone.info();
            let t = drone.trim();
            let state = if link_lost { "!!! LINK LOST !!!".to_string() } else { format!("{:.0} fps", i.fps) };
            let r = if rec.is_some() { " | REC" } else { "" };
            v.win.set_title(&format!(
                "bumblebee | {state} | speed {:.0}% | trim r{} p{} y{} | {}{r}",
                speed * 100.0,
                t.roll,
                t.pitch,
                t.yaw,
                if drone.is_armed() { "armed" } else { "idle" }
            ));
            last_print = Instant::now();
        }
    }
    Ok(())
}

fn unix_ts() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0)
}
