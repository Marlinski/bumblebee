//! Checkerboard inner-corner detection: saddle-point response (negative Hessian determinant),
//! sub-pixel refinement (gradient orthogonality, like OpenCV cornerSubPix), then lattice growth
//! from a seed with locally updated basis vectors (robust to perspective and distortion).

use crate::slam::features::Gray;
use nalgebra::{Matrix2, Vector2};
use std::collections::{HashMap, VecDeque};

type V2 = Vector2<f64>;

struct FloatImg {
    w: usize,
    h: usize,
    d: Vec<f32>,
}

impl FloatImg {
    #[inline]
    fn at(&self, x: usize, y: usize) -> f32 {
        self.d[y * self.w + x]
    }
    fn bilinear(&self, x: f64, y: f64) -> f32 {
        let (x0, y0) = (x.floor() as usize, y.floor() as usize);
        let (ax, ay) = ((x - x0 as f64) as f32, (y - y0 as f64) as f32);
        let p = |xx: usize, yy: usize| self.at(xx.min(self.w - 1), yy.min(self.h - 1));
        p(x0, y0) * (1.0 - ax) * (1.0 - ay) + p(x0 + 1, y0) * ax * (1.0 - ay) + p(x0, y0 + 1) * (1.0 - ax) * ay + p(x0 + 1, y0 + 1) * ax * ay
    }
}

fn gaussian_blur(g: &Gray, sigma: f32) -> FloatImg {
    let r = (sigma * 3.0).ceil() as i32;
    let k: Vec<f32> = (-r..=r).map(|i| (-(i * i) as f32 / (2.0 * sigma * sigma)).exp()).collect();
    let ks: f32 = k.iter().sum();
    let (w, h) = (g.w, g.h);
    let mut tmp = vec![0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut s = 0.0;
            for (i, kv) in k.iter().enumerate() {
                let xx = (x as i32 + i as i32 - r).clamp(0, w as i32 - 1) as usize;
                s += kv * g.at(xx, y) as f32;
            }
            tmp[y * w + x] = s / ks;
        }
    }
    let mut d = vec![0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut s = 0.0;
            for (i, kv) in k.iter().enumerate() {
                let yy = (y as i32 + i as i32 - r).clamp(0, h as i32 - 1) as usize;
                s += kv * tmp[yy * w + x];
            }
            d[y * w + x] = s / ks;
        }
    }
    FloatImg { w, h, d }
}

/// Dark-square quads -> inner-corner candidates.
/// Adaptive threshold, 4-connected dark components, quad corners by farthest-point search,
/// then corners of two different quads that coincide become one candidate (their midpoint).
/// Returns (candidates, typical quad side in px).
fn quad_corners(g: &Gray, c_off: i32, erode: usize) -> (Vec<V2>, f64) {
    let (w, h) = (g.w, g.h);
    // integral image for the local mean
    let mut ii = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0u32;
        for x in 0..w {
            row += g.at(x, y) as u32;
            ii[(y + 1) * (w + 1) + x + 1] = ii[y * (w + 1) + x + 1] + row;
        }
    }
    let r = 15usize;
    let mut dark = vec![false; w * h];
    for y in 0..h {
        let (y0, y1) = (y.saturating_sub(r), (y + r + 1).min(h));
        for x in 0..w {
            let (x0, x1) = (x.saturating_sub(r), (x + r + 1).min(w));
            let sum = ii[y1 * (w + 1) + x1] + ii[y0 * (w + 1) + x0] - ii[y0 * (w + 1) + x1] - ii[y1 * (w + 1) + x0];
            let mean = sum as i32 / ((y1 - y0) * (x1 - x0)) as i32;
            dark[y * w + x] = (g.at(x, y) as i32) < mean - c_off;
        }
    }
    // erode so squares touching at a corner are split
    let mut er = dark;
    for _ in 0..erode {
        let mut e2 = vec![false; w * h];
        for y in 1..h - 1 {
            for x in 1..w - 1 {
                let i = y * w + x;
                e2[i] = er[i] && er[i - 1] && er[i + 1] && er[i - w] && er[i + w];
            }
        }
        er = e2;
    }
    if let Ok(path) = std::env::var("BB_MASK") {
        if w == 640 && c_off == 10 && erode == 1 {
            let img = image::GrayImage::from_fn(w as u32, h as u32, |x, y| image::Luma([if er[y as usize * w + x as usize] { 0 } else { 255 }]));
            let _ = img.save(path);
        }
    }
    let mut label = vec![u32::MAX; w * h];
    let mut quads: Vec<[V2; 4]> = Vec::new();
    let mut sides = Vec::new();
    let mut stack = Vec::new();
    let mut comp: Vec<(usize, usize)> = Vec::new();
    for start in 0..w * h {
        if !er[start] || label[start] != u32::MAX {
            continue;
        }
        comp.clear();
        stack.push(start);
        label[start] = 0;
        let mut touches_border = false;
        while let Some(i) = stack.pop() {
            let (x, y) = (i % w, i / w);
            comp.push((x, y));
            if x <= 1 || y <= 1 || x >= w - 2 || y >= h - 2 {
                touches_border = true;
            }
            for j in [i.wrapping_sub(1), i + 1, i.wrapping_sub(w), i + w] {
                if j < w * h && er[j] && label[j] == u32::MAX {
                    label[j] = 0;
                    stack.push(j);
                }
            }
            if comp.len() > 20000 {
                break;
            }
        }
        if touches_border || comp.len() < 20 || comp.len() > 20000 {
            continue;
        }
        let n = comp.len() as f64;
        let c = comp.iter().fold(V2::zeros(), |acc, &(x, y)| acc + V2::new(x as f64, y as f64)) / n;
        let far = |from: V2| comp.iter().map(|&(x, y)| V2::new(x as f64, y as f64)).max_by(|a, b| (a - from).norm_squared().total_cmp(&(b - from).norm_squared())).unwrap();
        let p1 = far(c);
        let p3 = far(p1);
        let d = (p3 - p1).normalize();
        let side_of = |p: V2| (p - p1).perp(&d);
        let p2 = comp.iter().map(|&(x, y)| V2::new(x as f64, y as f64)).max_by(|a, b| (-side_of(*a)).total_cmp(&-side_of(*b))).unwrap();
        let p4 = comp.iter().map(|&(x, y)| V2::new(x as f64, y as f64)).max_by(|a, b| side_of(*a).total_cmp(&side_of(*b))).unwrap();
        let q = [p1, p2, p3, p4];
        // shoelace area must explain the blob (square-ish, convex)
        let area = 0.5 * (0..4).map(|k| q[k].perp(&q[(k + 1) % 4])).sum::<f64>().abs();
        let sides_k: Vec<f64> = (0..4).map(|k| (q[(k + 1) % 4] - q[k]).norm()).collect();
        let (smin, smax) = (sides_k.iter().cloned().fold(f64::MAX, f64::min), sides_k.iter().cloned().fold(0.0, f64::max));
        if area < 0.6 * n || area > 1.6 * n || smin < 0.35 * smax || smin < 4.0 {
            continue;
        }
        sides.push(sides_k.iter().sum::<f64>() / 4.0);
        quads.push(q);
    }
    if quads.is_empty() {
        return (Vec::new(), 0.0);
    }
    sides.sort_by(|a, b| a.total_cmp(b));
    let side = sides[sides.len() / 2];
    // pair corners of different quads (erosion opened a ~2-3 px gap between them)
    let mut out = Vec::new();
    let mut used = vec![[false; 4]; quads.len()];
    for a in 0..quads.len() {
        for ka in 0..4 {
            if used[a][ka] {
                continue;
            }
            let pa = quads[a][ka];
            let lim = (0.6 * side).max(2.0 * erode as f64 + 3.0);
            let mut best: Option<(f64, usize, usize)> = None;
            for b in a + 1..quads.len() {
                for kb in 0..4 {
                    let d = (quads[b][kb] - pa).norm();
                    if !used[b][kb] && d < lim && best.is_none_or(|x| d < x.0) {
                        best = Some((d, b, kb));
                    }
                }
            }
            if let Some((_, b, kb)) = best {
                used[a][ka] = true;
                used[b][kb] = true;
                out.push((pa + quads[b][kb]) * 0.5);
            }
        }
    }
    (out, side)
}

/// cornerSubPix-style refinement: the corner is the point q such that the image gradient at
/// every window pixel p is orthogonal to (p - q).
fn subpix(b: &FloatImg, mut q: V2, win: i32) -> Option<V2> {
    let start = q;
    for _ in 0..10 {
        let mut a = Matrix2::<f64>::zeros();
        let mut rhs = V2::zeros();
        for dy in -win..=win {
            for dx in -win..=win {
                let (px, py) = (q.x + dx as f64, q.y + dy as f64);
                if px < 1.0 || py < 1.0 || px >= (b.w - 2) as f64 || py >= (b.h - 2) as f64 {
                    return None;
                }
                let gx = (b.bilinear(px + 1.0, py) - b.bilinear(px - 1.0, py)) as f64 * 0.5;
                let gy = (b.bilinear(px, py + 1.0) - b.bilinear(px, py - 1.0)) as f64 * 0.5;
                let wgt = (-((dx * dx + dy * dy) as f64) / (win * win) as f64).exp();
                let g = V2::new(gx, gy);
                let ggt = g * g.transpose() * wgt;
                a += ggt;
                rhs += ggt * V2::new(px, py);
            }
        }
        let nq = a.try_inverse()? * rhs;
        let step = (nq - q).norm();
        q = nq;
        if step < 0.01 {
            break;
        }
    }
    ((q - start).norm() < win as f64).then_some(q)
}

pub struct Detection {
    /// Corners in pixel coordinates, row-major over the board (cols-1 per row).
    pub corners: Vec<V2>,
    /// Inner-corner grid size (nx, ny) as found (nx = longer side).
    pub size: (usize, usize),
}

/// Find a full (nx x ny) inner-corner grid. `nx`, `ny` are inner corners (e.g. 9, 6).
pub fn find_checkerboard(g: &Gray, nx: usize, ny: usize) -> Option<Detection> {
    let b = gaussian_blur(g, 0.8);
    for (c_off, erode) in [(10, 1), (5, 1), (18, 1), (10, 2)] {
        if let Some(d) = grow(g, &b, nx, ny, c_off, erode) {
            return Some(d);
        }
    }
    // small board: retry on a 2x upsampled image (more pixels per square for erosion/corners)
    let g2 = upscale2(g);
    let b2 = gaussian_blur(&g2, 1.2);
    for (c_off, erode) in [(10, 1), (5, 1), (10, 2), (18, 2)] {
        if let Some(mut d) = grow(&g2, &b2, nx, ny, c_off, erode) {
            for c in d.corners.iter_mut() {
                *c = (*c + V2::new(0.5, 0.5)) * 0.5 - V2::new(0.5, 0.5);
            }
            return Some(d);
        }
    }
    None
}

fn upscale2(g: &Gray) -> Gray {
    let (w, h) = (g.w * 2, g.h * 2);
    let mut data = vec![0u8; w * h];
    for y in 0..h {
        let fy = ((y as f32 + 0.5) / 2.0 - 0.5).clamp(0.0, (g.h - 1) as f32);
        let y0 = (fy as usize).min(g.h - 2);
        let ay = fy - y0 as f32;
        for x in 0..w {
            let fx = ((x as f32 + 0.5) / 2.0 - 0.5).clamp(0.0, (g.w - 1) as f32);
            let x0 = (fx as usize).min(g.w - 2);
            let ax = fx - x0 as f32;
            let p = |xx, yy| g.at(xx, yy) as f32;
            data[y * w + x] = (p(x0, y0) * (1.0 - ax) * (1.0 - ay) + p(x0 + 1, y0) * ax * (1.0 - ay) + p(x0, y0 + 1) * (1.0 - ax) * ay + p(x0 + 1, y0 + 1) * ax * ay) as u8;
        }
    }
    Gray { w, h, data }
}

fn grow(g: &Gray, b: &FloatImg, nx: usize, ny: usize, c_off: i32, erode: usize) -> Option<Detection> {
    let (pts, side) = quad_corners(g, c_off, erode);
    if std::env::var_os("BB_DEBUG").is_some() {
        eprintln!("c={c_off} e={erode} {}x: {} corner candidates, square side {side:.1}px", g.w / 640, pts.len());
    }
    if pts.len() < nx * ny {
        return None;
    }
    // coarse spatial hash for nearest-neighbor queries
    let cell = 8.0;
    let mut grid: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (i, p) in pts.iter().enumerate() {
        grid.entry(((p.x / cell) as i32, (p.y / cell) as i32)).or_default().push(i);
    }
    let nearest = |q: V2, radius: f64, exclude: &dyn Fn(usize) -> bool| -> Option<usize> {
        let r = (radius / cell).ceil() as i32;
        let (cx, cy) = ((q.x / cell) as i32, (q.y / cell) as i32);
        let mut best: Option<(f64, usize)> = None;
        for gy in cy - r..=cy + r {
            for gx in cx - r..=cx + r {
                if let Some(v) = grid.get(&(gx, gy)) {
                    for &i in v {
                        let d = (pts[i] - q).norm();
                        if d < radius && !exclude(i) && best.is_none_or(|b| d < b.0) {
                            best = Some((d, i));
                        }
                    }
                }
            }
        }
        best.map(|b| b.1)
    };

    // try the strongest candidates as seeds
    for seed in 0..pts.len() {
        let p0 = pts[seed];
        // neighbors sorted by distance
        let mut nb: Vec<(f64, usize)> = (0..pts.len()).filter(|&i| i != seed).map(|i| ((pts[i] - p0).norm(), i)).filter(|d| d.0 > 0.4 * side && d.0 < 2.5 * side).collect();
        nb.sort_by(|a, b| a.0.total_cmp(&b.0));
        if nb.len() < 4 {
            continue;
        }
        let a = pts[nb[0].1] - p0;
        let Some(bv) = nb.iter().skip(1).take(6).map(|n| pts[n.1] - p0).find(|v| {
            let cos = v.normalize().dot(&a.normalize()).abs();
            let ratio = v.norm() / a.norm();
            cos < 0.5 && ratio > 0.6 && ratio < 1.7
        }) else {
            continue;
        };
        // BFS lattice growth
        let mut lat: HashMap<(i32, i32), usize> = HashMap::new();
        let mut used = vec![false; pts.len()];
        lat.insert((0, 0), seed);
        used[seed] = true;
        let mut q = VecDeque::from([(0i32, 0i32)]);
        while let Some((i, j)) = q.pop_front() {
            let p = pts[lat[&(i, j)]];
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                if lat.contains_key(&(i + di, j + dj)) {
                    continue;
                }
                // local lattice step in direction (di, dj), estimated from existing neighbors
                let step = if let Some(&k) = lat.get(&(i - di, j - dj)) {
                    p - pts[k]
                } else if di != 0 {
                    a * di as f64
                } else {
                    bv * dj as f64
                };
                let pred = p + step;
                if let Some(k) = nearest(pred, step.norm() * 0.3, &|k| used[k]) {
                    used[k] = true;
                    lat.insert((i + di, j + dj), k);
                    q.push_back((i + di, j + dj));
                }
            }
            if lat.len() > nx * ny + 20 {
                break;
            }
        }
        if std::env::var_os("BB_DEBUG").is_some() {
            eprintln!("seed {seed} at ({:.0},{:.0}) a={:.1?} b={:.1?} -> {} pts", p0.x, p0.y, a, bv, lat.len());
        }
        if lat.len() != nx * ny {
            continue;
        }
        let (imin, imax) = (lat.keys().map(|k| k.0).min()?, lat.keys().map(|k| k.0).max()?);
        let (jmin, jmax) = (lat.keys().map(|k| k.1).min()?, lat.keys().map(|k| k.1).max()?);
        let (wi, wj) = ((imax - imin + 1) as usize, (jmax - jmin + 1) as usize);
        let swap = if (wi, wj) == (nx, ny) {
            false
        } else if (wi, wj) == (ny, nx) {
            true
        } else {
            continue;
        };
        let mut corners = Vec::with_capacity(nx * ny);
        for r in 0..ny as i32 {
            for c in 0..nx as i32 {
                let key = if swap { (imin + r, jmin + c) } else { (imin + c, jmin + r) };
                let k = *lat.get(&key)?;
                corners.push(subpix(b, pts[k], ((side / 4.0) as i32).clamp(2, 5))?);
            }
        }
        return Some(Detection { corners, size: (nx, ny) });
    }
    None
}
