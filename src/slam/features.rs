//! Feature extraction: image pyramid, FAST-9 corners with grid bucketing, intensity-centroid
//! orientation, steered BRIEF (ORB-like) 256-bit descriptors.

use std::sync::OnceLock;

/// Grayscale image, row-major u8.
#[derive(Clone)]
pub struct Gray {
    pub w: usize,
    pub h: usize,
    pub data: Vec<u8>,
}

impl Gray {
    pub fn from_rgb(rgb: &[u8], w: usize, h: usize) -> Self {
        let data = rgb.chunks_exact(3).map(|p| ((p[0] as u32 * 77 + p[1] as u32 * 150 + p[2] as u32 * 29) >> 8) as u8).collect();
        Gray { w, h, data }
    }

    #[inline]
    pub fn at(&self, x: usize, y: usize) -> u8 {
        self.data[y * self.w + x]
    }

    /// Bilinear downscale by `s` (> 1).
    pub fn downscale(&self, s: f32) -> Gray {
        let (w, h) = ((self.w as f32 / s) as usize, (self.h as f32 / s) as usize);
        let mut data = vec![0u8; w * h];
        for y in 0..h {
            let fy = ((y as f32 + 0.5) * s - 0.5).max(0.0);
            let y0 = (fy as usize).min(self.h - 2);
            let ay = fy - y0 as f32;
            for x in 0..w {
                let fx = ((x as f32 + 0.5) * s - 0.5).max(0.0);
                let x0 = (fx as usize).min(self.w - 2);
                let ax = fx - x0 as f32;
                let p = |xx, yy| self.at(xx, yy) as f32;
                let v = p(x0, y0) * (1.0 - ax) * (1.0 - ay) + p(x0 + 1, y0) * ax * (1.0 - ay) + p(x0, y0 + 1) * (1.0 - ax) * ay + p(x0 + 1, y0 + 1) * ax * ay;
                data[y * w + x] = v as u8;
            }
        }
        Gray { w, h, data }
    }

    /// 5x5 box blur (separable), used before sampling descriptor pairs.
    pub fn blur(&self) -> Gray {
        let (w, h) = (self.w, self.h);
        let mut tmp = vec![0u16; w * h];
        for y in 0..h {
            for x in 0..w {
                let mut s = 0u16;
                for dx in -2i32..=2 {
                    s += self.at((x as i32 + dx).clamp(0, w as i32 - 1) as usize, y) as u16;
                }
                tmp[y * w + x] = s;
            }
        }
        let mut data = vec![0u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let mut s = 0u32;
                for dy in -2i32..=2 {
                    s += tmp[(y as i32 + dy).clamp(0, h as i32 - 1) as usize * w + x] as u32;
                }
                data[y * w + x] = (s / 25) as u8;
            }
        }
        Gray { w, h, data }
    }
}

pub type Descriptor = [u64; 4];

#[inline]
pub fn hamming(a: &Descriptor, b: &Descriptor) -> u32 {
    (a[0] ^ b[0]).count_ones() + (a[1] ^ b[1]).count_ones() + (a[2] ^ b[2]).count_ones() + (a[3] ^ b[3]).count_ones()
}

#[derive(Clone, Debug)]
pub struct Keypoint {
    /// Position in level-0 pixels.
    pub u: f32,
    pub v: f32,
    pub level: u8,
    pub angle: f32,
    pub score: f32,
}

pub struct Features {
    pub kps: Vec<Keypoint>,
    pub desc: Vec<Descriptor>,
}

pub struct ExtractorConfig {
    pub levels: usize,
    pub scale: f32,
    pub fast_threshold: u8,
    /// Target number of features at level 0 (scaled down for upper levels).
    pub n_features: usize,
    pub cell: usize,
}

impl Default for ExtractorConfig {
    fn default() -> Self {
        ExtractorConfig { levels: 3, scale: 1.4, fast_threshold: 12, n_features: 900, cell: 32 }
    }
}

const CIRCLE: [(i32, i32); 16] = [
    (0, -3), (1, -3), (2, -2), (3, -1), (3, 0), (3, 1), (2, 2), (1, 3),
    (0, 3), (-1, 3), (-2, 2), (-3, 1), (-3, 0), (-3, -1), (-2, -3), (-1, -3),
];

const PATCH_R: i32 = 15;
const BORDER: usize = 19;

fn fast_score(img: &Gray, x: usize, y: usize, t: i16) -> Option<f32> {
    let c = img.at(x, y) as i16;
    let px = |k: usize| img.at((x as i32 + CIRCLE[k].0) as usize, (y as i32 + CIRCLE[k].1) as usize) as i16;
    // quick rejection with 4 compass points: need >= 3 of them on the same side
    let q = [px(0), px(4), px(8), px(12)];
    let bright = q.iter().filter(|&&p| p > c + t).count();
    let dark = q.iter().filter(|&&p| p < c - t).count();
    if bright < 3 && dark < 3 {
        return None;
    }
    let mut vals = [0i16; 16];
    for (k, v) in vals.iter_mut().enumerate() {
        *v = px(k);
    }
    for sign in [1i16, -1] {
        let mut run = 0;
        let mut best = 0;
        for k in 0..32 {
            let d = (vals[k % 16] - c) * sign;
            if d > t {
                run += 1;
                best = best.max(run);
            } else {
                run = 0;
            }
        }
        if best >= 9 {
            let s: i32 = vals.iter().map(|&v| ((v - c).abs() - t).max(0) as i32).sum();
            return Some(s as f32);
        }
    }
    None
}

fn orientation(img: &Gray, x: usize, y: usize) -> f32 {
    let (mut m01, mut m10) = (0i32, 0i32);
    for dy in -PATCH_R..=PATCH_R {
        let span = ((PATCH_R * PATCH_R - dy * dy) as f32).sqrt() as i32;
        for dx in -span..=span {
            let v = img.at((x as i32 + dx) as usize, (y as i32 + dy) as usize) as i32;
            m10 += dx * v;
            m01 += dy * v;
        }
    }
    (m01 as f32).atan2(m10 as f32)
}

/// Fixed pseudo-random (Gaussian-ish) BRIEF test pattern, 256 pairs inside the 31x31 patch.
fn pattern() -> &'static [[(f32, f32); 2]; 256] {
    static P: OnceLock<[[(f32, f32); 2]; 256]> = OnceLock::new();
    P.get_or_init(|| {
        let mut s: u64 = 0x9E3779B97F4A7C15;
        let mut rnd = move || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut gauss = move || {
            // Box-Muller, sigma = 31/5, clamped to the patch
            let (a, b) = (rnd().max(1e-12), rnd());
            let g = (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos() * 6.2;
            g.clamp(-13.0, 13.0) as f32
        };
        let mut p = [[(0.0, 0.0); 2]; 256];
        for pair in p.iter_mut() {
            *pair = [(gauss(), gauss()), (gauss(), gauss())];
        }
        p
    })
}

fn describe(img: &Gray, x: usize, y: usize, angle: f32) -> Descriptor {
    let (s, c) = angle.sin_cos();
    let mut d = [0u64; 4];
    let at = |px: f32, py: f32| {
        let (rx, ry) = (c * px - s * py, s * px + c * py);
        img.at((x as f32 + rx).round() as usize, (y as f32 + ry).round() as usize)
    };
    for (i, pair) in pattern().iter().enumerate() {
        if at(pair[0].0, pair[0].1) < at(pair[1].0, pair[1].1) {
            d[i / 64] |= 1 << (i % 64);
        }
    }
    d
}

pub fn extract(img: &Gray, cfg: &ExtractorConfig) -> Features {
    let mut kps = Vec::new();
    let mut desc = Vec::new();
    let mut level_img = img.clone();
    let mut scale = 1.0f32;
    for level in 0..cfg.levels {
        if level > 0 {
            level_img = level_img.downscale(cfg.scale);
            scale *= cfg.scale;
        }
        let g = &level_img;
        if g.w <= 2 * BORDER || g.h <= 2 * BORDER {
            break;
        }
        let target = (cfg.n_features as f32 / (scale * scale)).max(50.0) as usize;
        // corners + score map
        let mut score = vec![0f32; g.w * g.h];
        for y in BORDER..g.h - BORDER {
            for x in BORDER..g.w - BORDER {
                if let Some(s) = fast_score(g, x, y, cfg.fast_threshold as i16) {
                    score[y * g.w + x] = s;
                }
            }
        }
        // 3x3 non-max suppression, then bucket into grid cells keeping the best per cell
        let (gw, gh) = (g.w.div_ceil(cfg.cell), g.h.div_ceil(cfg.cell));
        let mut cells: Vec<Vec<(f32, usize, usize)>> = vec![Vec::new(); gw * gh];
        for y in BORDER..g.h - BORDER {
            for x in BORDER..g.w - BORDER {
                let s = score[y * g.w + x];
                if s <= 0.0 {
                    continue;
                }
                let mut is_max = true;
                'n: for dy in -1i32..=1 {
                    for dx in -1i32..=1 {
                        if (dx != 0 || dy != 0) && score[(y as i32 + dy) as usize * g.w + (x as i32 + dx) as usize] > s {
                            is_max = false;
                            break 'n;
                        }
                    }
                }
                if is_max {
                    cells[(y / cfg.cell) * gw + x / cfg.cell].push((s, x, y));
                }
            }
        }
        let per_cell = (target / (gw * gh)).max(1) + 1;
        let blurred = g.blur();
        let mut picked = 0;
        for cell in cells.iter_mut() {
            cell.sort_by(|a, b| b.0.total_cmp(&a.0));
            for &(s, x, y) in cell.iter().take(per_cell) {
                let angle = orientation(g, x, y);
                kps.push(Keypoint { u: x as f32 * scale, v: y as f32 * scale, level: level as u8, angle, score: s });
                desc.push(describe(&blurred, x, y, angle));
                picked += 1;
            }
        }
        let _ = picked;
    }
    Features { kps, desc }
}

/// Scale factor of a pyramid level.
pub fn level_scale(level: u8, cfg: &ExtractorConfig) -> f32 {
    cfg.scale.powi(level as i32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Camera;
    use crate::sim3d::{render, World};
    use nalgebra::Vector3;

    fn sim_gray(pos: Vector3<f64>, yaw: f64) -> Gray {
        let cam = Camera::sim_default();
        let mut rgb = vec![0u8; (cam.width * cam.height * 3) as usize];
        render(&World::living_room(), &cam, &pos, yaw, &mut rgb);
        Gray::from_rgb(&rgb, cam.width as usize, cam.height as usize)
    }

    #[test]
    fn extracts_spread_features() {
        let g = sim_gray(Vector3::new(1.6, 2.2, 1.0), 0.3);
        let f = extract(&g, &ExtractorConfig::default());
        assert!(f.kps.len() > 300, "only {} features", f.kps.len());
        assert_eq!(f.kps.len(), f.desc.len());
    }

    #[test]
    fn descriptors_match_under_small_motion() {
        let cfg = ExtractorConfig::default();
        let a = extract(&sim_gray(Vector3::new(1.6, 2.2, 1.0), 0.3), &cfg);
        let b = extract(&sim_gray(Vector3::new(1.62, 2.2, 1.0), 0.31), &cfg);
        // fraction of features in A whose best match in B is close in image and in descriptor space
        let mut good = 0;
        for (i, ka) in a.kps.iter().enumerate() {
            let best = b.desc.iter().enumerate().map(|(j, d)| (hamming(&a.desc[i], d), j)).min().unwrap();
            let kb = &b.kps[best.1];
            if best.0 < 50 && ((ka.u - kb.u).powi(2) + (ka.v - kb.v).powi(2)).sqrt() < 25.0 {
                good += 1;
            }
        }
        let frac = good as f32 / a.kps.len() as f32;
        assert!(frac > 0.4, "match fraction {frac}");
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    use crate::camera::Camera;
    use crate::sim3d::{render, World};

    #[test]
    #[ignore]
    fn bench_extract() {
        let cam = Camera::sim_default();
        let mut rgb = vec![0u8; (cam.width * cam.height * 3) as usize];
        render(&World::living_room(), &cam, &nalgebra::Vector3::new(1.6, 2.2, 1.0), 0.3, &mut rgb);
        let g = Gray::from_rgb(&rgb, cam.width as usize, cam.height as usize);
        let cfg = ExtractorConfig::default();
        let t = std::time::Instant::now();
        let mut n = 0;
        for _ in 0..30 {
            n = extract(&g, &cfg).kps.len();
        }
        eprintln!("extract: {:.1} ms/frame, {n} kps", t.elapsed().as_secs_f64() * 1000.0 / 30.0);
    }
}
