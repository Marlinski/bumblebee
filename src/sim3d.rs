//! 3D simulator: textured living room (ray-cast), drone physics with drift, ground truth.
//! Used to develop / validate the SLAM and the autonomous controller without crashing the real drone.
//!
//! World frame: x east, y north, z up (metres). Drone yaw: CCW from +x.

use crate::camera::Camera;
use crate::protocol::Sticks;
use nalgebra::Vector3;
use rayon::prelude::*;

type V3 = Vector3<f64>;

#[derive(Debug, Clone, Copy)]
pub struct Aabb {
    pub min: V3,
    pub max: V3,
}

impl Aabb {
    pub fn new(min: [f64; 3], max: [f64; 3]) -> Self {
        Aabb { min: V3::from(min), max: V3::from(max) }
    }
    fn contains_xy_margin(&self, p: &V3, m: f64) -> bool {
        p.x > self.min.x - m && p.x < self.max.x + m && p.y > self.min.y - m && p.y < self.max.y + m && p.z < self.max.z + m
    }
}

pub struct World {
    /// Interior of the room.
    pub room: Aabb,
    /// Solid furniture.
    pub furniture: Vec<Aabb>,
}

impl World {
    /// 6 x 4.5 x 2.5 m living room with a sofa, a table, a cabinet and a shelf.
    pub fn living_room() -> Self {
        World {
            room: Aabb::new([0.0, 0.0, 0.0], [6.0, 4.5, 2.5]),
            furniture: vec![
                Aabb::new([0.3, 3.4, 0.0], [2.6, 4.3, 0.85]), // sofa
                Aabb::new([2.8, 1.6, 0.0], [3.9, 2.4, 0.45]), // coffee table
                Aabb::new([5.4, 0.4, 0.0], [5.95, 2.2, 1.8]), // cabinet
                Aabb::new([0.05, 0.3, 1.2], [0.35, 1.8, 1.5]), // wall shelf
                Aabb::new([4.6, 3.8, 0.0], [5.2, 4.4, 1.1]),  // plant stand
            ],
        }
    }

    /// Distance from `p` to the nearest visible surface (room faces or furniture box surface).
    pub fn surface_distance(&self, p: &V3) -> f64 {
        let r = &self.room;
        let mut d = f64::INFINITY;
        for a in 0..3 {
            d = d.min((p[a] - r.min[a]).abs()).min((r.max[a] - p[a]).abs());
        }
        for f in &self.furniture {
            // distance to the box surface (inside or outside)
            let mut out = 0.0f64;
            let mut inside = f64::INFINITY;
            for a in 0..3 {
                let e = (f.min[a] - p[a]).max(p[a] - f.max[a]);
                if e > 0.0 {
                    out += e * e;
                }
                inside = inside.min((p[a] - f.min[a]).min(f.max[a] - p[a]));
            }
            d = d.min(if out > 0.0 { out.sqrt() } else { inside.max(0.0) });
        }
        d
    }

    /// Is `p` closer than `margin` to a wall/ceiling or inside furniture (+margin)?
    pub fn collides(&self, p: &V3, margin: f64) -> bool {
        let r = &self.room;
        if p.x < r.min.x + margin || p.y < r.min.y + margin || p.x > r.max.x - margin || p.y > r.max.y - margin || p.z > r.max.z - margin {
            return true;
        }
        self.furniture.iter().any(|f| f.contains_xy_margin(p, margin))
    }

    /// Ray cast: returns (distance, surface id, hit point, normal).
    fn cast(&self, o: &V3, d: &V3) -> (f64, u32, V3, V3) {
        // exit of the room box
        let mut best_t = f64::INFINITY;
        let mut best_axis = 0;
        let mut best_pos = false;
        for a in 0..3 {
            if d[a].abs() < 1e-12 {
                continue;
            }
            let (t, pos) = if d[a] > 0.0 { ((self.room.max[a] - o[a]) / d[a], true) } else { ((self.room.min[a] - o[a]) / d[a], false) };
            if t < best_t {
                best_t = t;
                best_axis = a;
                best_pos = pos;
            }
        }
        let mut id = (best_axis * 2 + best_pos as usize) as u32; // 0..5 room faces
        let mut normal = V3::zeros();
        normal[best_axis] = if best_pos { -1.0 } else { 1.0 };
        // furniture (slab test)
        for (k, b) in self.furniture.iter().enumerate() {
            let (mut tmin, mut tmax) = (0.0f64, f64::INFINITY);
            let mut axis = 0;
            let mut ok = true;
            for a in 0..3 {
                if d[a].abs() < 1e-12 {
                    if o[a] < b.min[a] || o[a] > b.max[a] {
                        ok = false;
                        break;
                    }
                    continue;
                }
                let (mut t1, mut t2) = ((b.min[a] - o[a]) / d[a], (b.max[a] - o[a]) / d[a]);
                if t1 > t2 {
                    std::mem::swap(&mut t1, &mut t2);
                }
                if t1 > tmin {
                    tmin = t1;
                    axis = a;
                }
                tmax = tmax.min(t2);
                if tmin > tmax {
                    ok = false;
                    break;
                }
            }
            if ok && tmin > 1e-6 && tmin < best_t {
                best_t = tmin;
                id = 6 + (k * 6 + axis * 2 + (d[axis] < 0.0) as usize) as u32;
                normal = V3::zeros();
                normal[axis] = -d[axis].signum();
            }
        }
        (best_t, id, o + d * best_t, normal)
    }
}

fn hash(x: i32, y: i32, s: u32) -> f32 {
    let mut h = (x as u32).wrapping_mul(0x8da6b343) ^ (y as u32).wrapping_mul(0xd8163841) ^ s.wrapping_mul(0xcb1ab31f);
    h ^= h >> 13;
    h = h.wrapping_mul(0x5bd1e995);
    h ^= h >> 15;
    (h & 0xFFFF) as f32 / 65535.0
}

fn value_noise(x: f32, y: f32, s: u32) -> f32 {
    let (xi, yi) = (x.floor() as i32, y.floor() as i32);
    let (fx, fy) = (x - x.floor(), y - y.floor());
    let (sx, sy) = (fx * fx * (3.0 - 2.0 * fx), fy * fy * (3.0 - 2.0 * fy));
    let a = hash(xi, yi, s) + (hash(xi + 1, yi, s) - hash(xi, yi, s)) * sx;
    let b = hash(xi, yi + 1, s) + (hash(xi + 1, yi + 1, s) - hash(xi, yi + 1, s)) * sx;
    a + (b - a) * sy
}

/// Procedural, non-repetitive, feature-rich texture (u, v in metres on the surface).
fn texture(id: u32, u: f32, v: f32) -> [f32; 3] {
    let base = [0.35 + 0.5 * hash(id as i32, 1, 7), 0.35 + 0.5 * hash(id as i32, 2, 7), 0.35 + 0.5 * hash(id as i32, 3, 7)];
    let n = 0.5 * value_noise(u * 3.0, v * 3.0, id) + 0.3 * value_noise(u * 11.0, v * 11.0, id + 99) + 0.2 * value_noise(u * 37.0, v * 37.0, id + 7);
    let mut b = 0.45 + 0.75 * (n - 0.5) + 0.25;
    // "posters / objects": high-contrast blobs in some 0.6 m cells
    let (cu, cv) = ((u / 0.6).floor() as i32, (v / 0.6).floor() as i32);
    if hash(cu, cv, id + 1234) < 0.22 {
        let p = value_noise(u * 8.0, v * 8.0, id + cu as u32 * 31 + cv as u32 * 17);
        b = if p > 0.5 { 1.25 } else { 0.25 };
        let c = hash(cu, cv, id + 77);
        return [b * (0.3 + 0.7 * c), b * (0.3 + 0.7 * (1.0 - c)), b * 0.6];
    }
    [base[0] * b, base[1] * b, base[2] * b]
}

/// Camera axes in world frame for a drone at `yaw` with the camera tilted down.
pub fn camera_axes(yaw: f64, tilt_deg: f64) -> (V3, V3, V3) {
    let t = tilt_deg.to_radians();
    let fw = V3::new(yaw.cos(), yaw.sin(), 0.0);
    let right = V3::new(yaw.sin(), -yaw.cos(), 0.0);
    let up = V3::new(0.0, 0.0, 1.0);
    let cam_fwd = fw * t.cos() - up * t.sin();
    let cam_up = up * t.cos() + fw * t.sin();
    (right, -cam_up, cam_fwd) // camera x (right), y (down), z (forward) in world
}

/// Render the view into an RGB8 buffer.
pub fn render(world: &World, cam: &Camera, pos: &V3, yaw: f64, rgb: &mut [u8]) {
    let (cx_w, cy_w, cz_w) = camera_axes(yaw, cam.tilt_deg);
    let w = cam.width as usize;
    rgb.par_chunks_mut(w * 3).enumerate().for_each(|(j, row)| {
        for i in 0..w {
            let (x, y) = ((i as f64 + 0.5 - cam.cx) / cam.fx, (j as f64 + 0.5 - cam.cy) / cam.fy);
            let d = (cx_w * x + cy_w * y + cz_w).normalize();
            let (_t, id, p, n) = world.cast(pos, &d);
            let (u, v) = if n.x.abs() > 0.5 { (p.y, p.z) } else if n.y.abs() > 0.5 { (p.x, p.z) } else { (p.x, p.y) };
            let c = texture(id, u as f32, v as f32);
            let shade = if n.z > 0.5 { 1.0 } else if n.z < -0.5 { 0.65 } else if n.x.abs() > 0.5 { 0.9 } else { 0.8 };
            for k in 0..3 {
                row[i * 3 + k] = (c[k] * shade * 255.0).clamp(0.0, 255.0) as u8;
            }
        }
    });
}

/// Drone physics, tuned to feel like a small toy drone without optical flow:
/// sticks command acceleration, there is drag, and a constant random drift.
pub struct SimDrone {
    pub pos: V3,
    pub vel: V3,
    pub yaw: f64,
    pub flying: bool,
    pub crashed: bool,
    target_alt: f64,
    pub drift: V3,
}

impl SimDrone {
    pub fn new(start: V3, yaw: f64, drift_mps2: f64, seed: u32) -> Self {
        let a = hash(seed as i32, 0, 5) as f64 * std::f64::consts::TAU;
        SimDrone {
            pos: start,
            vel: V3::zeros(),
            yaw,
            flying: false,
            crashed: false,
            target_alt: start.z,
            drift: V3::new(a.cos(), a.sin(), 0.0) * drift_mps2,
        }
    }

    pub fn takeoff(&mut self) {
        if !self.crashed {
            self.flying = true;
            self.target_alt = 1.0;
        }
    }
    pub fn land(&mut self) {
        self.target_alt = 0.05;
    }
    pub fn kill(&mut self) {
        self.flying = false;
    }

    pub fn step(&mut self, s: Sticks, dt: f64, world: &World) {
        let off = |v: u8| (v as f64 - 128.0) / 127.0;
        let (r, p, t, w) = (off(s.roll), off(s.pitch), off(s.throttle), off(s.yaw));
        if self.flying {
            let fw = V3::new(self.yaw.cos(), self.yaw.sin(), 0.0);
            let right = V3::new(self.yaw.sin(), -self.yaw.cos(), 0.0);
            let acc = fw * (p * 3.0) + right * (r * 3.0) + self.drift - self.vel * 1.3;
            self.vel += acc * dt;
            self.vel.z = 0.0;
            self.yaw -= w * 1.6 * dt; // stick right = clockwise seen from above
            self.target_alt = (self.target_alt + t * 0.7 * dt).clamp(0.05, 2.3);
            let dz = (self.target_alt - self.pos.z).clamp(-0.6 * dt, 0.6 * dt);
            self.pos += self.vel * dt;
            self.pos.z += dz;
            if self.target_alt <= 0.06 && self.pos.z <= 0.06 {
                self.flying = false;
            }
            if world.collides(&self.pos, 0.08) {
                self.crashed = true;
                self.flying = false;
                self.vel = V3::zeros();
            }
        } else {
            self.vel = V3::zeros();
            self.pos.z = (self.pos.z - 1.0 * dt).max(0.05);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn render_is_textured() {
        let w = World::living_room();
        let cam = Camera::sim_default();
        let mut rgb = vec![0u8; (cam.width * cam.height * 3) as usize];
        render(&w, &cam, &V3::new(1.5, 2.0, 1.0), 0.0, &mut rgb);
        let mean = rgb.iter().map(|&x| x as f64).sum::<f64>() / rgb.len() as f64;
        let var = rgb.iter().map(|&x| (x as f64 - mean).powi(2)).sum::<f64>() / rgb.len() as f64;
        assert!(var.sqrt() > 20.0, "image too flat: std={}", var.sqrt());
    }

    #[test]
    fn drone_takes_off_and_drifts() {
        let w = World::living_room();
        let mut d = SimDrone::new(V3::new(1.5, 2.0, 0.05), 0.0, 0.15, 1);
        d.takeoff();
        for _ in 0..100 {
            d.step(Sticks::default(), 0.04, &w);
        }
        assert!(d.pos.z > 0.9, "z={}", d.pos.z);
        let horiz = (d.pos.xy() - nalgebra::Vector2::new(1.5, 2.0)).norm();
        assert!(horiz > 0.05, "should drift");
    }

    #[test]
    fn crash_into_wall() {
        let w = World::living_room();
        let mut d = SimDrone::new(V3::new(4.5, 2.0, 0.05), 0.0, 0.0, 1);
        d.takeoff();
        for _ in 0..300 {
            d.step(Sticks::from_offsets(0, 127, 0, 0), 0.04, &w);
        }
        assert!(d.crashed);
    }
}
