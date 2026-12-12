//! Reconstructed scene: coloured sparse points, keyframe cameras with their images, trajectory.
//!
//! On disk (one directory):
//! - `points.ply`      ASCII PLY, x y z red green blue (SLAM world frame = first keyframe camera)
//! - `keyframes.csv`   kf,frame,image,qw,qx,qy,qz,tx,ty,tz   (T_cw: world -> camera)
//! - `trajectory.csv`  frame,t,x,y,z                            (camera centres of tracked frames)
//! - `camera.txt`      intrinsics used
//! - `images/kf_NNNN.jpg` keyframe images (raw camera orientation)
//! - `mesh.obj` + `mesh.mtl` textured triangle mesh (each triangle textured by one keyframe image)

use crate::camera::Camera;
use crate::slam::geometry::{Pose, V3};
use crate::slam::tracker::{FrameResult, Slam};
use crate::slam::features::Gray;
use anyhow::{Context, Result};
use nalgebra::{Quaternion, Translation3, UnitQuaternion};
use std::collections::{HashMap, VecDeque};
use std::io::Write;
use std::path::Path;

pub struct SceneKf {
    /// T_cw
    pub pose: Pose,
    pub frame: u64,
    /// File name inside `images/`.
    pub image: String,
}

/// One textured triangle: world vertices and texture coordinates (0..1, v down) in keyframe `kf`'s image.
#[derive(Clone)]
pub struct TexTri {
    pub kf: usize,
    pub v: [V3; 3],
    pub uv: [[f32; 2]; 3],
}

pub struct Scene {
    pub cam: Camera,
    pub points: Vec<(V3, [u8; 3])>,
    pub kfs: Vec<SceneKf>,
    pub traj: Vec<(u64, f64, V3)>,
    pub mesh: Vec<TexTri>,
}

impl Scene {
    pub fn save(&self, dir: &Path, images: &HashMap<u64, Vec<u8>>) -> Result<()> {
        std::fs::create_dir_all(dir.join("images"))?;
        self.cam.save(&dir.join("camera.txt"))?;
        let mut f = std::io::BufWriter::new(std::fs::File::create(dir.join("points.ply"))?);
        writeln!(f, "ply\nformat ascii 1.0\nelement vertex {}", self.points.len())?;
        writeln!(f, "property float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header")?;
        for (p, c) in &self.points {
            writeln!(f, "{:.5} {:.5} {:.5} {} {} {}", p.x, p.y, p.z, c[0], c[1], c[2])?;
        }
        let mut f = std::io::BufWriter::new(std::fs::File::create(dir.join("keyframes.csv"))?);
        writeln!(f, "kf,frame,image,qw,qx,qy,qz,tx,ty,tz")?;
        for (i, k) in self.kfs.iter().enumerate() {
            let (q, t) = (k.pose.rotation.quaternion(), k.pose.translation.vector);
            writeln!(f, "{i},{},{},{:.7},{:.7},{:.7},{:.7},{:.6},{:.6},{:.6}", k.frame, k.image, q.w, q.i, q.j, q.k, t.x, t.y, t.z)?;
            if let Some(jpg) = images.get(&k.frame) {
                std::fs::write(dir.join("images").join(&k.image), jpg)?;
            }
        }
        self.save_obj(dir)?;
        let mut f = std::io::BufWriter::new(std::fs::File::create(dir.join("trajectory.csv"))?);
        writeln!(f, "frame,t,x,y,z")?;
        for (fr, t, c) in &self.traj {
            writeln!(f, "{fr},{t:.3},{:.5},{:.5},{:.5}", c.x, c.y, c.z)?;
        }
        Ok(())
    }

    fn save_obj(&self, dir: &Path) -> Result<()> {
        let mut m = std::io::BufWriter::new(std::fs::File::create(dir.join("mesh.mtl"))?);
        let mut used: Vec<usize> = self.mesh.iter().map(|t| t.kf).collect();
        used.sort_unstable();
        used.dedup();
        for &k in &used {
            writeln!(m, "newmtl kf{k}\nKd 1 1 1\nmap_Kd images/{}\n", self.kfs[k].image)?;
        }
        let mut f = std::io::BufWriter::new(std::fs::File::create(dir.join("mesh.obj"))?);
        writeln!(f, "# bumblebee textured mesh\nmtllib mesh.mtl")?;
        let mut tris: Vec<&TexTri> = self.mesh.iter().collect();
        tris.sort_by_key(|t| t.kf);
        let mut cur = usize::MAX;
        for (n, t) in tris.iter().enumerate() {
            if t.kf != cur {
                cur = t.kf;
                writeln!(f, "usemtl kf{cur}")?;
            }
            for i in 0..3 {
                writeln!(f, "v {:.5} {:.5} {:.5}\nvt {:.5} {:.5}", t.v[i].x, t.v[i].y, t.v[i].z, t.uv[i][0], 1.0 - t.uv[i][1])?;
            }
            let b = n * 3 + 1;
            writeln!(f, "f {b}/{b} {}/{} {}/{}", b + 1, b + 1, b + 2, b + 2)?;
        }
        Ok(())
    }

    fn load_obj(dir: &Path, kfs: &[SceneKf]) -> Vec<TexTri> {
        let Ok(txt) = std::fs::read_to_string(dir.join("mesh.obj")) else { return Vec::new() };
        let mtl = std::fs::read_to_string(dir.join("mesh.mtl")).unwrap_or_default();
        // material name -> keyframe index (through the texture file name)
        let mut mat_kf: HashMap<String, usize> = HashMap::new();
        let mut name = String::new();
        for l in mtl.lines() {
            if let Some(n) = l.strip_prefix("newmtl ") {
                name = n.trim().to_string();
            } else if let Some(img) = l.strip_prefix("map_Kd ") {
                let file = img.trim().trim_start_matches("images/");
                if let Some(k) = kfs.iter().position(|k| k.image == file) {
                    mat_kf.insert(name.clone(), k);
                }
            }
        }
        let (mut vs, mut vts, mut out) = (Vec::new(), Vec::new(), Vec::new());
        let mut cur: Option<usize> = None;
        for l in txt.lines() {
            let mut it = l.split_whitespace();
            match it.next() {
                Some("v") => {
                    let v: Vec<f64> = it.filter_map(|s| s.parse().ok()).collect();
                    if v.len() >= 3 {
                        vs.push(V3::new(v[0], v[1], v[2]));
                    }
                }
                Some("vt") => {
                    let v: Vec<f32> = it.filter_map(|s| s.parse().ok()).collect();
                    if v.len() >= 2 {
                        vts.push([v[0], 1.0 - v[1]]);
                    }
                }
                Some("usemtl") => cur = it.next().and_then(|n| mat_kf.get(n).copied()),
                Some("f") => {
                    let idx: Vec<(usize, usize)> = it
                        .filter_map(|s| {
                            let mut p = s.split('/');
                            Some((p.next()?.parse::<usize>().ok()? - 1, p.next()?.parse::<usize>().ok()? - 1))
                        })
                        .collect();
                    if let (Some(k), 3) = (cur, idx.len()) {
                        if idx.iter().all(|&(a, b)| a < vs.len() && b < vts.len()) {
                            out.push(TexTri { kf: k, v: [vs[idx[0].0], vs[idx[1].0], vs[idx[2].0]], uv: [vts[idx[0].1], vts[idx[1].1], vts[idx[2].1]] });
                        }
                    }
                }
                _ => {}
            }
        }
        out
    }

    pub fn load(dir: &Path) -> Result<Self> {
        let cam = Camera::load(&dir.join("camera.txt"))?;
        let txt = std::fs::read_to_string(dir.join("points.ply")).with_context(|| format!("no scene in {}", dir.display()))?;
        let body = txt.split("end_header").nth(1).context("bad ply")?;
        let mut points = Vec::new();
        for l in body.lines() {
            let v: Vec<f64> = l.split_whitespace().filter_map(|s| s.parse().ok()).collect();
            if v.len() >= 6 {
                points.push((V3::new(v[0], v[1], v[2]), [v[3] as u8, v[4] as u8, v[5] as u8]));
            }
        }
        let mut kfs = Vec::new();
        for l in std::fs::read_to_string(dir.join("keyframes.csv"))?.lines().skip(1) {
            let f: Vec<&str> = l.split(',').collect();
            if f.len() < 10 {
                continue;
            }
            let n = |i: usize| f[i].parse::<f64>().unwrap_or(0.0);
            let q = UnitQuaternion::from_quaternion(Quaternion::new(n(3), n(4), n(5), n(6)));
            kfs.push(SceneKf { pose: Pose::from_parts(Translation3::new(n(7), n(8), n(9)), q), frame: f[1].parse().unwrap_or(0), image: f[2].to_string() });
        }
        let mut traj = Vec::new();
        if let Ok(t) = std::fs::read_to_string(dir.join("trajectory.csv")) {
            for l in t.lines().skip(1) {
                let f: Vec<f64> = l.split(',').filter_map(|s| s.parse().ok()).collect();
                if f.len() == 5 {
                    traj.push((f[0] as u64, f[1], V3::new(f[2], f[3], f[4])));
                }
            }
        }
        let mesh = Self::load_obj(dir, &kfs);
        Ok(Scene { cam, points, kfs, traj, mesh })
    }

    /// Approximate world "up" direction: keyframe cameras are pitched down by `cam.tilt_deg`
    /// on a roughly level airframe, so average their up vectors.
    pub fn up(&self) -> V3 {
        let t = self.cam.tilt_deg.to_radians();
        // up in the (upright) camera frame is (0, -cos t, -sin t); an upside-down mount rotates
        // raw images 180 degrees about the optical axis: x and y flip, z stays
        let sgn = if self.cam.upside_down { -1.0 } else { 1.0 };
        let u_cam = V3::new(0.0, -t.cos() * sgn, -t.sin());
        let s: V3 = self.kfs.iter().map(|k| k.pose.inverse().rotation * u_cam).sum();
        if s.norm() < 1e-9 { V3::new(0.0, -1.0, 0.0) } else { s.normalize() }
    }
}

/// Feeds JPEG frames to the SLAM and keeps what is needed to build a [`Scene`].
pub struct Mapper {
    pub slam: Slam,
    recent: VecDeque<(u64, Vec<u8>)>,
    pub images: HashMap<u64, Vec<u8>>,
    traj: Vec<(u64, f64, V3)>,
    n: u64,
}

impl Mapper {
    pub fn new(slam: Slam) -> Self {
        Mapper { slam, recent: VecDeque::new(), images: HashMap::new(), traj: Vec::new(), n: 0 }
    }

    pub fn frames(&self) -> u64 {
        self.n
    }

    pub fn feed(&mut self, jpeg: &[u8], t: f64) -> Result<FrameResult> {
        let img = image::load_from_memory_with_format(jpeg, image::ImageFormat::Jpeg)?.to_rgb8();
        let g = Gray::from_rgb(img.as_raw(), img.width() as usize, img.height() as usize);
        let id = self.n;
        self.n += 1;
        let r = self.slam.process(&g);
        self.recent.push_back((id, jpeg.to_vec()));
        if self.recent.len() > 90 {
            self.recent.pop_front();
        }
        if r.new_kf {
            // the init keyframe pair refers to an older frame: look it up in the recent buffer
            for kf in &self.slam.map.kfs {
                if !self.images.contains_key(&kf.frame_id) {
                    if let Some((_, j)) = self.recent.iter().find(|(i, _)| *i == kf.frame_id) {
                        self.images.insert(kf.frame_id, j.clone());
                    }
                }
            }
        }
        if let Some(p) = r.pose {
            self.traj.push((id, t, p.inverse().translation.vector));
        }
        Ok(r)
    }

    /// Build the scene; points are coloured from the keyframe image they were first seen in.
    pub fn scene(&self) -> Scene {
        let map = &self.slam.map;
        let mut decoded: HashMap<u32, image::RgbImage> = HashMap::new();
        let mut points = Vec::new();
        for p in map.good_points() {
            let Some(&(k, i)) = p.obs.first() else { continue };
            let kf = &map.kfs[k as usize];
            if !decoded.contains_key(&k) {
                if let Some(img) = self.images.get(&kf.frame_id).and_then(|j| image::load_from_memory(j).ok()) {
                    decoded.insert(k, img.to_rgb8());
                }
            }
            let col = decoded.get(&k).map(|img| {
                let kp = &kf.kps[i as usize];
                let (mut s, mut n) = ([0u32; 3], 0);
                for dy in -1i32..=1 {
                    for dx in -1i32..=1 {
                        let (x, y) = (kp.u as i32 + dx, kp.v as i32 + dy);
                        if x >= 0 && y >= 0 && (x as u32) < img.width() && (y as u32) < img.height() {
                            let px = img.get_pixel(x as u32, y as u32);
                            (0..3).for_each(|c| s[c] += px[c] as u32);
                            n += 1;
                        }
                    }
                }
                let n = n.max(1);
                [(s[0] / n) as u8, (s[1] / n) as u8, (s[2] / n) as u8]
            });
            points.push((p.pos, col.unwrap_or([200, 200, 200])));
        }
        let kfs = map.kfs.iter().map(|k| SceneKf { pose: k.pose, frame: k.frame_id, image: format!("kf_{:06}.jpg", k.frame_id) }).collect();
        let mesh = self.build_mesh();
        Scene { cam: self.slam.cam, points, kfs, traj: self.traj.clone(), mesh }
    }

    /// Textured surface: per keyframe, Delaunay-triangulate the image positions of the map points
    /// it observes, lift the triangles to 3D and texture them with that keyframe's image.
    /// Triangles spanning depth discontinuities, too long, or seen too obliquely are dropped.
    fn build_mesh(&self) -> Vec<TexTri> {
        let map = &self.slam.map;
        let cam = &self.slam.cam;
        let (w, h) = (cam.width as f64, cam.height as f64);
        let step = map.kfs.len().div_ceil(30).max(1);
        let mut out = Vec::new();
        for k in (0..map.kfs.len()).step_by(step) {
            let kf = &map.kfs[k];
            if !self.images.contains_key(&kf.frame_id) {
                continue;
            }
            let center = kf.center();
            let mut uv = Vec::new();
            let mut xs = Vec::new();
            let mut depth = Vec::new();
            for (i, m) in kf.mp.iter().enumerate() {
                let Some(pid) = m else { continue };
                let p = &map.mps[*pid as usize];
                if p.bad || p.obs.len() < 3 {
                    continue; // points seen only twice are the least reliable
                }
                let Some((_, z)) = crate::slam::geometry::project(&kf.pose, &p.pos) else { continue };
                uv.push(delaunator::Point { x: kf.kps[i].u as f64, y: kf.kps[i].v as f64 });
                xs.push(p.pos);
                depth.push(z);
            }
            if uv.len() < 3 {
                continue;
            }
            let tri = delaunator::triangulate(&uv);
            for t in tri.triangles.chunks_exact(3) {
                let (a, b, c) = (t[0], t[1], t[2]);
                let e = |i: usize, j: usize| ((uv[i].x - uv[j].x).powi(2) + (uv[i].y - uv[j].y).powi(2)).sqrt();
                if e(a, b).max(e(b, c)).max(e(c, a)) > 0.12 * w {
                    continue;
                }
                let (dmin, dmax) = (depth[a].min(depth[b]).min(depth[c]), depth[a].max(depth[b]).max(depth[c]));
                if dmax > dmin * 1.25 {
                    continue;
                }
                let n = (xs[b] - xs[a]).cross(&(xs[c] - xs[a]));
                let view = (xs[a] + xs[b] + xs[c]) / 3.0 - center;
                if n.norm() < 1e-12 || (n.normalize().dot(&view.normalize())).abs() < 0.25 {
                    continue;
                }
                let tc = |i: usize| [(uv[i].x / w) as f32, (uv[i].y / h) as f32];
                out.push(TexTri { kf: k, v: [xs[a], xs[b], xs[c]], uv: [tc(a), tc(b), tc(c)] });
            }
        }
        out
    }
}
