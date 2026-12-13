//! Interactive 3D viewer for a [`Scene`] (CPU software rendering in a minifb window).
//!
//! Mouse: left-drag orbit, right-drag pan, wheel zoom.
//! Keys: arrows orbit, W/S zoom, M mesh, F fused (mesh_color.ply) / textured, C cameras, I keyframe images, T trajectory, P points,
//! N / B jump to the next / previous keyframe camera viewpoint, +/- point size, R reset view, ESC quit. Redraws only when something changes.

use crate::scene::Scene;
use crate::slam::geometry::V3;
use anyhow::Result;
use minifb::{Key, KeyRepeat, MouseButton, MouseMode, Window, WindowOptions};
use nalgebra::Point3;

const W: usize = 1100;
const H: usize = 700;

struct Thumb {
    w: usize,
    h: usize,
    px: Vec<u32>,
}

struct View {
    target: V3,
    yaw: f64,
    pitch: f64,
    dist: f64,
    /// Basis around world up: e1, e2 horizontal, up.
    e1: V3,
    e2: V3,
    up: V3,
}

impl View {
    fn eye(&self) -> V3 {
        let (cp, sp) = (self.pitch.cos(), self.pitch.sin());
        self.target + (self.e1 * (cp * self.yaw.cos()) + self.e2 * (cp * self.yaw.sin()) + self.up * sp) * self.dist
    }
    /// (eye, right, cam_up, forward)
    fn frame(&self) -> (V3, V3, V3, V3) {
        let eye = self.eye();
        let fwd = (self.target - eye).normalize();
        let right = fwd.cross(&self.up).normalize();
        let cup = right.cross(&fwd);
        (eye, right, cup, fwd)
    }
}

struct Raster {
    buf: Vec<u32>,
    z: Vec<f32>,
    f: f64,
    eye: V3,
    right: V3,
    cup: V3,
    fwd: V3,
}

impl Raster {
    fn project(&self, p: &V3) -> Option<(f64, f64, f32)> {
        let d = p - self.eye;
        let z = d.dot(&self.fwd);
        if z < 0.02 {
            return None;
        }
        Some((W as f64 / 2.0 + self.f * d.dot(&self.right) / z, H as f64 / 2.0 - self.f * d.dot(&self.cup) / z, z as f32))
    }
    fn plot(&mut self, x: i64, y: i64, z: f32, c: u32) {
        if x >= 0 && y >= 0 && (x as usize) < W && (y as usize) < H {
            let i = y as usize * W + x as usize;
            if z < self.z[i] {
                self.z[i] = z;
                self.buf[i] = c;
            }
        }
    }
    fn splat(&mut self, p: &V3, size: i64, c: u32) {
        if let Some((x, y, z)) = self.project(p) {
            let (x0, y0) = (x as i64 - size / 2, y as i64 - size / 2);
            for dy in 0..size {
                for dx in 0..size {
                    self.plot(x0 + dx, y0 + dy, z, c);
                }
            }
        }
    }
    /// Perspective-correct textured triangle with z-buffer.
    fn tri(&mut self, v: &[V3; 3], uv: &[[f32; 2]; 3], tex: &Thumb) {
        let (Some(a), Some(b), Some(c)) = (self.project(&v[0]), self.project(&v[1]), self.project(&v[2])) else { return };
        let area = (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
        if area.abs() < 1e-9 {
            return;
        }
        let x0 = a.0.min(b.0).min(c.0).floor().max(0.0) as i64;
        let x1 = a.0.max(b.0).max(c.0).ceil().min(W as f64 - 1.0) as i64;
        let y0 = a.1.min(b.1).min(c.1).floor().max(0.0) as i64;
        let y1 = a.1.max(b.1).max(c.1).ceil().min(H as f64 - 1.0) as i64;
        if x0 > x1 || y0 > y1 || (x1 - x0) * (y1 - y0) > (W * H) as i64 {
            return;
        }
        let iz = [1.0 / a.2 as f64, 1.0 / b.2 as f64, 1.0 / c.2 as f64];
        let (tw, th) = (tex.w as f64, tex.h as f64);
        for y in y0..=y1 {
            let py = y as f64 + 0.5;
            for x in x0..=x1 {
                let px = x as f64 + 0.5;
                let w0 = ((b.0 - px) * (c.1 - py) - (b.1 - py) * (c.0 - px)) / area;
                let w1 = ((c.0 - px) * (a.1 - py) - (c.1 - py) * (a.0 - px)) / area;
                let w2 = 1.0 - w0 - w1;
                if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                    continue;
                }
                let q = w0 * iz[0] + w1 * iz[1] + w2 * iz[2];
                let z = (1.0 / q) as f32;
                let i = y as usize * W + x as usize;
                if z >= self.z[i] {
                    continue;
                }
                let u = (w0 * iz[0] * uv[0][0] as f64 + w1 * iz[1] * uv[1][0] as f64 + w2 * iz[2] * uv[2][0] as f64) / q;
                let v = (w0 * iz[0] * uv[0][1] as f64 + w1 * iz[1] * uv[1][1] as f64 + w2 * iz[2] * uv[2][1] as f64) / q;
                let tx = ((u * tw) as usize).min(tex.w - 1);
                let ty = ((v * th) as usize).min(tex.h - 1);
                self.z[i] = z;
                self.buf[i] = tex.px[ty * tex.w + tx];
            }
        }
    }

    /// Gouraud vertex-coloured triangle with z-buffer, dimmed by how much it faces away.
    fn ctri(&mut self, v: &[V3; 3], col: &[[u8; 3]; 3]) {
        let (Some(a), Some(b), Some(c)) = (self.project(&v[0]), self.project(&v[1]), self.project(&v[2])) else { return };
        let area = (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
        if area.abs() < 1e-9 {
            return;
        }
        let n = (v[1] - v[0]).cross(&(v[2] - v[0]));
        let view = (v[0] - self.eye).normalize();
        let shade = 0.55 + 0.45 * (n.normalize().dot(&view)).abs();
        let x0 = a.0.min(b.0).min(c.0).floor().max(0.0) as i64;
        let x1 = a.0.max(b.0).max(c.0).ceil().min(W as f64 - 1.0) as i64;
        let y0 = a.1.min(b.1).min(c.1).floor().max(0.0) as i64;
        let y1 = a.1.max(b.1).max(c.1).ceil().min(H as f64 - 1.0) as i64;
        if x0 > x1 || y0 > y1 || (x1 - x0) * (y1 - y0) > (W * H) as i64 {
            return;
        }
        let cf = |k: usize, i: usize| col[k][i] as f64 * shade;
        for y in y0..=y1 {
            let py = y as f64 + 0.5;
            for x in x0..=x1 {
                let px = x as f64 + 0.5;
                let w0 = ((b.0 - px) * (c.1 - py) - (b.1 - py) * (c.0 - px)) / area;
                let w1 = ((c.0 - px) * (a.1 - py) - (c.1 - py) * (a.0 - px)) / area;
                let w2 = 1.0 - w0 - w1;
                if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                    continue;
                }
                let z = (w0 * a.2 as f64 + w1 * b.2 as f64 + w2 * c.2 as f64) as f32;
                let i = y as usize * W + x as usize;
                if z >= self.z[i] {
                    continue;
                }
                let ch = |i: usize| (w0 * cf(0, i) + w1 * cf(1, i) + w2 * cf(2, i)).clamp(0.0, 255.0) as u8;
                self.z[i] = z;
                self.buf[i] = rgb([ch(0), ch(1), ch(2)]);
            }
        }
    }

    fn line(&mut self, a: &V3, b: &V3, c: u32) {
        let (Some(pa), Some(pb)) = (self.project(a), self.project(b)) else { return };
        let n = ((pb.0 - pa.0).abs().max((pb.1 - pa.1).abs()) as usize).clamp(1, 4000);
        for i in 0..=n {
            let t = i as f64 / n as f64;
            let z = pa.2 + (pb.2 - pa.2) * t as f32;
            self.plot((pa.0 + (pb.0 - pa.0) * t) as i64, (pa.1 + (pb.1 - pa.1) * t) as i64, z - 1e-3, c);
        }
    }
}

fn rgb(c: [u8; 3]) -> u32 {
    (c[0] as u32) << 16 | (c[1] as u32) << 8 | c[2] as u32
}

/// Open the viewer window, or with `snapshot` render the default view to a JPEG and return.
pub fn run(scene: &mut Scene, dir: &std::path::Path, title: &str) -> Result<()> {
    run_full(scene, dir, title, None, None)
}

/// `start_kf`: start from that keyframe's camera viewpoint.
pub fn run_full(scene: &mut Scene, dir: &std::path::Path, title: &str, snapshot: Option<&std::path::Path>, start_kf: Option<usize>) -> Result<()> {
    run_core(scene, dir, title, snapshot, start_kf, None, (0.0, 1.0))
}

/// Render one JPEG from the default view (or keyframe `start_kf`'s), turned by `yaw` radians
/// around the vertical axis and with the distance multiplied by `zoom` (turntable videos).
pub fn snapshot_turned(scene: &mut Scene, dir: &std::path::Path, path: &std::path::Path, start_kf: Option<usize>, yaw: f64, zoom: f64) -> Result<()> {
    run_core(scene, dir, "bumblebee scene", Some(path), start_kf, None, (yaw, zoom))
}

/// Live viewer: `poll` is called every frame and returns true when it changed the scene
/// (new points, keyframes...). The view follows the scene until the user moves it.
pub fn run_live(scene: &mut Scene, dir: &std::path::Path, title: &str, poll: &mut dyn FnMut(&mut Scene) -> bool) -> Result<()> {
    run_core(scene, dir, title, None, None, Some(poll), (0.0, 1.0))
}

/// Values derived from the scene, recomputed when it changes.
struct Derived {
    center: V3,
    extent: f64,
    pts: Vec<(V3, u32)>,
    thumbs: Vec<Option<Thumb>>,
    up: V3,
    e1: V3,
    e2: V3,
}

fn derive(scene: &Scene, dir: &std::path::Path, old_thumbs: Option<Vec<Option<Thumb>>>) -> Derived {
    let n = scene.points.len().max(1) as f64;
    let center: V3 = if scene.points.is_empty() { V3::zeros() } else { scene.points.iter().map(|p| p.0).sum::<V3>() / n };
    let mut d: Vec<f64> = scene.points.iter().map(|p| (p.0 - center).norm()).collect();
    d.sort_by(|a, b| a.total_cmp(b));
    let extent = d.get(d.len() * 3 / 4).copied().unwrap_or(1.0).max(1e-3);
    // drop far outliers from the display
    let far = d.get(d.len() * 98 / 100).copied().unwrap_or(f64::INFINITY) * 1.5;
    let pts: Vec<(V3, u32)> = scene.points.iter().filter(|p| (p.0 - center).norm() <= far).map(|p| (p.0, rgb(p.1))).collect();
    // keyframe thumbnails, kept from the previous derive (keyframes are only appended)
    let mut thumbs = old_thumbs.unwrap_or_default();
    thumbs.truncate(scene.kfs.len());
    for k in &scene.kfs[thumbs.len()..] {
        thumbs.push((|| {
            let img = image::open(dir.join("images").join(&k.image)).ok()?.to_rgb8();
            let tw = 64usize;
            let th = (tw as u32 * img.height() / img.width().max(1)) as usize;
            let mut px = Vec::with_capacity(tw * th);
            for y in 0..th {
                for x in 0..tw {
                    let p = img.get_pixel((x as u32 * img.width()) / tw as u32, (y as u32 * img.height()) / th as u32);
                    px.push(rgb([p[0], p[1], p[2]]));
                }
            }
            Some(Thumb { w: tw, h: th, px })
        })());
    }
    let up = scene.up();
    let e1 = {
        let a = if up.x.abs() < 0.9 { V3::x() } else { V3::y() };
        (a - up * a.dot(&up)).normalize()
    };
    let e2 = up.cross(&e1);
    Derived { center, extent, pts, thumbs, up, e1, e2 }
}

fn reset_view(v: &mut View, dv: &Derived) {
    v.e1 = dv.e1;
    v.e2 = dv.e2;
    v.up = dv.up;
    v.target = dv.center;
    v.yaw = -1.0;
    v.pitch = 0.6;
    v.dist = dv.extent * 3.0;
}

/// Put the orbit camera at keyframe k's position, looking where it looked.
fn kf_view(v: &mut View, scene: &Scene, k: usize, extent: f64) {
    let twc = scene.kfs[k].pose.inverse();
    let eye = twc.translation.vector;
    let fwd = twc.rotation * V3::z();
    let d = extent * 0.05;
    v.target = eye + fwd * d;
    v.dist = d;
    let back = -fwd;
    v.pitch = back.dot(&v.up).clamp(-1.0, 1.0).asin().clamp(-1.5, 1.5);
    v.yaw = back.dot(&v.e2).atan2(back.dot(&v.e1));
}

fn run_core(
    scene: &mut Scene,
    dir: &std::path::Path,
    title: &str,
    snapshot: Option<&std::path::Path>,
    start_kf: Option<usize>,
    mut poll: Option<&mut dyn FnMut(&mut Scene) -> bool>,
    (yaw_add, zoom): (f64, f64),
) -> Result<()> {
    let mut dv = derive(scene, dir, None);
    // full-resolution textures for the mesh
    let mut textures: std::collections::HashMap<usize, Thumb> = std::collections::HashMap::new();
    for t in &scene.mesh {
        if textures.contains_key(&t.kf) {
            continue;
        }
        if let Ok(img) = image::open(dir.join("images").join(&scene.kfs[t.kf].image)) {
            let img = img.to_rgb8();
            let px = img.pixels().map(|p| rgb([p[0], p[1], p[2]])).collect();
            textures.insert(t.kf, Thumb { w: img.width() as usize, h: img.height() as usize, px });
        }
    }
    let mut view = View { target: dv.center, yaw: 0.0, pitch: 0.0, dist: 1.0, e1: dv.e1, e2: dv.e2, up: dv.up };
    reset_view(&mut view, &dv);
    let mut cur_kf = start_kf.unwrap_or(0).min(scene.kfs.len().saturating_sub(1));
    if start_kf.is_some() && !scene.kfs.is_empty() {
        kf_view(&mut view, scene, cur_kf, dv.extent);
    }
    view.yaw += yaw_add;
    view.dist *= zoom;
    let mut touched = false;

    let mut win = match snapshot {
        Some(_) => None,
        None => {
            let mut w = Window::new(title, W, H, WindowOptions { resize: true, scale_mode: minifb::ScaleMode::AspectRatioStretch, ..Default::default() })?;
            w.set_target_fps(60);
            Some(w)
        }
    };
    let has_mesh = !scene.mesh.is_empty() || !scene.cmesh.is_empty();
    // F: fused surface (mesh_color.ply) or per-keyframe textured surfaces
    let mut fused = !scene.cmesh.is_empty();
    let (mut show_cams, mut show_imgs, mut show_traj, mut show_pts, mut psize) = (true, !has_mesh, true, !has_mesh, 2i64);
    let mut show_mesh = has_mesh;
    let mut dirty = true;
    let mut last_mouse: Option<(f32, f32)> = None;
    let mut r = Raster { buf: vec![0; W * H], z: vec![f32::INFINITY; W * H], f: W as f64 * 0.7, eye: V3::zeros(), right: V3::zeros(), cup: V3::zeros(), fwd: V3::zeros() };
    let bg = 0x10141b;
    let (c_cam, c_traj, c_grid) = (0x6fa2ff, 0xffa733, 0x2a3441);


    loop {
        if let Some(p) = poll.as_mut() {
            if p(scene) {
                dv = derive(scene, dir, Some(std::mem::take(&mut dv.thumbs)));
                if !touched {
                    reset_view(&mut view, &dv);
                }
                dirty = true;
            }
        }
        let fr = dv.extent * 0.12; // frustum depth
        let cam = scene.cam;
        if let Some(win) = win.as_mut() {
        if !win.is_open() || win.is_key_down(Key::Escape) {
            break;
        }
        // ---- input
        if let Some((mx, my)) = win.get_mouse_pos(MouseMode::Discard) {
            let (l, rb) = (win.get_mouse_down(MouseButton::Left), win.get_mouse_down(MouseButton::Right));
            if let (Some((lx, ly)), true) = (last_mouse, l || rb) {
                let (dx, dy) = ((mx - lx) as f64, (my - ly) as f64);
                if dx != 0.0 || dy != 0.0 {
                    if l {
                        view.yaw -= dx * 0.008;
                        view.pitch = (view.pitch + dy * 0.008).clamp(-1.5, 1.5);
                    } else {
                        let (_, right, cup, _) = view.frame();
                        let s = view.dist / r.f;
                        view.target += (-right * dx + cup * dy) * s;
                    }
                    dirty = true;
                    touched = true;
                }
            }
            last_mouse = (l || rb).then_some((mx, my));
        }
        if let Some((_, wy)) = win.get_scroll_wheel() {
            view.dist *= (1.0 + wy as f64 * 0.08).clamp(0.5, 1.5);
            dirty = true;
            touched = true;
        }
        let step = 0.04;
        for (k, f) in [(Key::Left, 0), (Key::Right, 1), (Key::Up, 2), (Key::Down, 3), (Key::W, 4), (Key::S, 5)] {
            if win.is_key_down(k) {
                match f {
                    0 => view.yaw += step,
                    1 => view.yaw -= step,
                    2 => view.pitch = (view.pitch + step).min(1.5),
                    3 => view.pitch = (view.pitch - step).max(-1.5),
                    4 => view.dist *= 0.97,
                    _ => view.dist *= 1.03,
                }
                dirty = true;
            }
        }
        for (k, f) in [(Key::C, 0), (Key::I, 1), (Key::T, 2), (Key::P, 3), (Key::Equal, 4), (Key::NumPadPlus, 4), (Key::Minus, 5), (Key::NumPadMinus, 5), (Key::R, 6), (Key::M, 7), (Key::N, 8), (Key::B, 9), (Key::F, 10)] {
            if win.is_key_pressed(k, KeyRepeat::No) {
                match f {
                    0 => show_cams = !show_cams,
                    1 => show_imgs = !show_imgs,
                    2 => show_traj = !show_traj,
                    3 => show_pts = !show_pts,
                    4 => psize = (psize + 1).min(8),
                    5 => psize = (psize - 1).max(1),
                    7 => show_mesh = !show_mesh,
                    10 => fused = !fused && !scene.cmesh.is_empty(),
                    8 | 9 if !scene.kfs.is_empty() => {
                        let n = scene.kfs.len();
                        cur_kf = if f == 8 { (cur_kf + 1) % n } else { (cur_kf + n - 1) % n };
                        kf_view(&mut view, scene, cur_kf, dv.extent);
                        touched = true;
                    }
                    8 | 9 => {}
                    _ => {
                        reset_view(&mut view, &dv);
                        touched = false;
                    }
                }
                dirty = true;
            }
        }
        if !dirty {
            win.update();
            continue;
        }
        }
        dirty = false;

        // ---- render
        (r.eye, r.right, r.cup, r.fwd) = view.frame();
        r.buf.fill(bg);
        r.z.fill(f32::INFINITY);
        // ground grid under the scene, perpendicular to up
        let (up, e1, e2) = (dv.up, dv.e1, dv.e2);
        let floor = dv.pts.iter().map(|p| p.0.dot(&up)).fold(f64::INFINITY, f64::min);
        if floor.is_finite() {
            let o = dv.center + up * (floor - dv.center.dot(&up));
            let (gs, gn) = (dv.extent * 0.5, 8);
            for i in -gn..=gn {
                let a = i as f64 * gs;
                r.line(&(o + e1 * a - e2 * (gn as f64 * gs)), &(o + e1 * a + e2 * (gn as f64 * gs)), c_grid);
                r.line(&(o + e2 * a - e1 * (gn as f64 * gs)), &(o + e2 * a + e1 * (gn as f64 * gs)), c_grid);
            }
        }
        if show_mesh && fused {
            for t in &scene.cmesh {
                r.ctri(&t.v, &t.c);
            }
        } else if show_mesh {
            for t in &scene.mesh {
                if let Some(tex) = textures.get(&t.kf) {
                    r.tri(&t.v, &t.uv, tex);
                }
            }
        }
        if show_pts {
            for (p, c) in &dv.pts {
                r.splat(p, psize, *c);
            }
        }
        if show_traj {
            for w in scene.traj.windows(2) {
                if w[1].0 - w[0].0 < 15 {
                    r.line(&w[0].2, &w[1].2, c_traj);
                }
            }
        }
        // at most ~40 cameras drawn, evenly spread, so long sequences stay readable
        let cam_step = scene.kfs.len().div_ceil(40).max(1);
        for (k, kf) in scene.kfs.iter().enumerate().step_by(cam_step) {
            let twc = kf.pose.inverse();
            let c = twc.translation.vector;
            // image-plane corners at depth fr (raw image orientation: the pose already encodes it)
            let corner = |u: f64, v: f64| -> V3 {
                let (x, y) = ((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy);
                (twc * Point3::new(x * fr, y * fr, fr)).coords
            };
            let (wf, hf) = (cam.width as f64, cam.height as f64);
            if show_imgs {
                if let Some(Some(t)) = dv.thumbs.get(k) {
                    // texel splats sized to their projected footprint
                    let texel = fr * (wf / cam.fx) / t.w as f64;
                    for y in 0..t.h {
                        for x in 0..t.w {
                            let p = corner((x as f64 + 0.5) * wf / t.w as f64, (y as f64 + 0.5) * hf / t.h as f64);
                            if let Some((sx, sy, z)) = r.project(&p) {
                                let s = ((r.f * texel / z as f64).ceil() as i64).clamp(1, 24);
                                let c = t.px[y * t.w + x];
                                for dy in 0..s {
                                    for dx in 0..s {
                                        r.plot(sx as i64 - s / 2 + dx, sy as i64 - s / 2 + dy, z + 1e-3, c);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if show_cams {
                let cs = [corner(0.0, 0.0), corner(wf, 0.0), corner(wf, hf), corner(0.0, hf)];
                for i in 0..4 {
                    r.line(&c, &cs[i], c_cam);
                    r.line(&cs[i], &cs[(i + 1) % 4], c_cam);
                }
            }
        }
        let Some(win) = win.as_mut() else {
            let raw: Vec<u8> = r.buf.iter().flat_map(|c| [(c >> 16) as u8, (c >> 8) as u8, *c as u8]).collect();
            let img = image::RgbImage::from_raw(W as u32, H as u32, raw).expect("buffer size");
            img.save(snapshot.expect("snapshot mode"))?;
            return Ok(());
        };
        win.set_title(&format!(
            "{title} | {} pts, {} triangles, {} keyframes | drag: orbit, right-drag: pan, wheel: zoom | M mesh F fused/textured C cams I images T traj P points N/B keyframe view +/- size R reset",
            dv.pts.len(),
            scene.mesh.len(),
            scene.kfs.len()
        ));
        win.update_with_buffer(&r.buf, W, H)?;
    }
    Ok(())
}
