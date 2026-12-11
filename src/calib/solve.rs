//! Intrinsic calibration from planar targets: Zhang's closed form for the initial K, then
//! Levenberg-Marquardt over (fx, fy, cx, cy, k1, k2, k3) + one 6-dof pose per view.

use nalgebra::{DMatrix, DVector, Matrix3, SMatrix, Vector2, Vector3};

type V2 = Vector2<f64>;
type V3 = Vector3<f64>;

fn rot(pose: &[f64]) -> Matrix3<f64> {
    *nalgebra::Rotation3::from_scaled_axis(V3::new(pose[0], pose[1], pose[2])).matrix()
}

#[derive(Debug, Clone, Copy)]
pub struct Intrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub k: [f64; 3],
}

impl Intrinsics {
    fn to_vec(self) -> [f64; 7] {
        [self.fx, self.fy, self.cx, self.cy, self.k[0], self.k[1], self.k[2]]
    }
    fn from_slice(p: &[f64]) -> Self {
        Intrinsics { fx: p[0], fy: p[1], cx: p[2], cy: p[3], k: [p[4], p[5], p[6]] }
    }
    pub fn project(&self, pc: &V3) -> V2 {
        let (x, y) = (pc.x / pc.z, pc.y / pc.z);
        let r2 = x * x + y * y;
        let f = 1.0 + r2 * (self.k[0] + r2 * (self.k[1] + r2 * self.k[2]));
        V2::new(self.fx * x * f + self.cx, self.fy * y * f + self.cy)
    }
}

pub struct CalibResult {
    pub intr: Intrinsics,
    pub rms_px: f64,
    pub per_view_rms: Vec<f64>,
    /// Per view: angle between the board normal and the optical axis (deg), distance (m).
    pub view_tilt_deg: Vec<f64>,
    pub view_dist_m: Vec<f64>,
}

/// DLT homography board (X, Y) -> image (u, v), with Hartley normalization.
pub fn homography(board: &[V2], img: &[V2]) -> Option<Matrix3<f64>> {
    let norm = |p: &[V2]| {
        let c = p.iter().sum::<V2>() / p.len() as f64;
        let d = p.iter().map(|q| (q - c).norm()).sum::<f64>() / p.len() as f64;
        let s = std::f64::consts::SQRT_2 / d.max(1e-12);
        Matrix3::new(s, 0.0, -s * c.x, 0.0, s, -s * c.y, 0.0, 0.0, 1.0)
    };
    let (tb, ti) = (norm(board), norm(img));
    let mut ata = SMatrix::<f64, 9, 9>::zeros();
    for (b, i) in board.iter().zip(img) {
        let b = tb * V3::new(b.x, b.y, 1.0);
        let i = ti * V3::new(i.x, i.y, 1.0);
        let r1 = SMatrix::<f64, 9, 1>::from_column_slice(&[-b.x, -b.y, -1.0, 0.0, 0.0, 0.0, i.x * b.x, i.x * b.y, i.x]);
        let r2 = SMatrix::<f64, 9, 1>::from_column_slice(&[0.0, 0.0, 0.0, -b.x, -b.y, -1.0, i.y * b.x, i.y * b.y, i.y]);
        ata += r1 * r1.transpose() + r2 * r2.transpose();
    }
    let e = ata.symmetric_eigen();
    let (imin, _) = e.eigenvalues.iter().enumerate().min_by(|a, b| a.1.total_cmp(b.1))?;
    let h = e.eigenvectors.column(imin);
    let hn = Matrix3::new(h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8]);
    let hm = ti.try_inverse()? * hn * tb;
    Some(hm / hm[(2, 2)])
}

/// Zhang's closed-form K (zero skew). None if the views lack tilt diversity.
fn zhang_k(hs: &[Matrix3<f64>]) -> Option<Matrix3<f64>> {
    let v = |h: &Matrix3<f64>, i: usize, j: usize| {
        let (hi, hj) = (h.column(i), h.column(j));
        SMatrix::<f64, 6, 1>::from_column_slice(&[
            hi[0] * hj[0],
            hi[0] * hj[1] + hi[1] * hj[0],
            hi[1] * hj[1],
            hi[2] * hj[0] + hi[0] * hj[2],
            hi[2] * hj[1] + hi[1] * hj[2],
            hi[2] * hj[2],
        ])
    };
    let mut ata = SMatrix::<f64, 6, 6>::zeros();
    for h in hs {
        let r1 = v(h, 0, 1);
        let r2 = v(h, 0, 0) - v(h, 1, 1);
        ata += r1 * r1.transpose() + r2 * r2.transpose();
    }
    // zero skew constraint B12 = 0, weighted
    let mut sk = SMatrix::<f64, 6, 1>::zeros();
    sk[1] = 1.0;
    ata += sk * sk.transpose() * 1e3 * ata.norm();
    let e = ata.symmetric_eigen();
    let (imin, _) = e.eigenvalues.iter().enumerate().min_by(|a, b| a.1.total_cmp(b.1))?;
    let mut b = e.eigenvectors.column(imin).into_owned();
    if b[0] < 0.0 {
        b = -b;
    }
    let (b11, b12, b22, b13, b23, b33) = (b[0], b[1], b[2], b[3], b[4], b[5]);
    let v0 = (b12 * b13 - b11 * b23) / (b11 * b22 - b12 * b12);
    let lambda = b33 - (b13 * b13 + v0 * (b12 * b13 - b11 * b23)) / b11;
    let alpha = (lambda / b11).sqrt();
    let beta = (lambda * b11 / (b11 * b22 - b12 * b12)).sqrt();
    let u0 = -b13 * alpha * alpha / lambda;
    let k = Matrix3::new(alpha, 0.0, u0, 0.0, beta, v0, 0.0, 0.0, 1.0);
    k.iter().all(|x| x.is_finite()).then_some(k)
}

/// Pose (axis-angle, t) of the board from H and K.
fn pose_from_h(k: &Matrix3<f64>, h: &Matrix3<f64>) -> [f64; 6] {
    let ki = k.try_inverse().unwrap_or_else(Matrix3::identity);
    let (mut r1, mut r2, mut t) = (ki * h.column(0), ki * h.column(1), ki * h.column(2));
    let s = 1.0 / r1.norm();
    r1 *= s;
    r2 *= s;
    t *= s;
    if t.z < 0.0 {
        r1 = -r1;
        r2 = -r2;
        t = -t;
    }
    let r3 = r1.cross(&r2);
    let m = Matrix3::from_columns(&[r1, r2, r3]);
    let svd = m.svd(true, true);
    let mut r = svd.u.unwrap() * svd.v_t.unwrap();
    if r.determinant() < 0.0 {
        r = -r;
    }
    let aa = nalgebra::Rotation3::from_matrix_unchecked(r).scaled_axis();
    [aa.x, aa.y, aa.z, t.x, t.y, t.z]
}

fn residuals_view(intr: &Intrinsics, pose: &[f64], board: &[V2], img: &[V2], out: &mut [f64]) {
    let r = rot(pose);
    let t = V3::new(pose[3], pose[4], pose[5]);
    for (k, (b, i)) in board.iter().zip(img).enumerate() {
        let pc = r * V3::new(b.x, b.y, 0.0) + t;
        let p = if pc.z > 1e-6 { intr.project(&pc) } else { V2::new(1e6, 1e6) };
        out[2 * k] = p.x - i.x;
        out[2 * k + 1] = p.y - i.y;
    }
}

/// `views`: per view, image corners matching `board` (board coordinates in metres).
pub fn calibrate(board: &[V2], views: &[Vec<V2>], width: u32, height: u32) -> Option<CalibResult> {
    calibrate_with(board, views, width, height, 3)
}

/// `n_dist`: number of radial coefficients to estimate (0..=3), the others stay 0.
pub fn calibrate_with(board: &[V2], views: &[Vec<V2>], width: u32, height: u32, n_dist: usize) -> Option<CalibResult> {
    let hs: Vec<Matrix3<f64>> = views.iter().filter_map(|v| homography(board, v)).collect();
    if hs.len() != views.len() || hs.len() < 3 {
        return None;
    }
    let k0 = zhang_k(&hs)
        .filter(|k| k[(0, 0)] > 0.2 * width as f64 && k[(0, 0)] < 5.0 * width as f64 && (k[(0, 2)] - width as f64 / 2.0).abs() < 0.3 * width as f64)
        .unwrap_or_else(|| {
            let f = 0.6 * width as f64;
            Matrix3::new(f, 0.0, width as f64 / 2.0, 0.0, f, height as f64 / 2.0, 0.0, 0.0, 1.0)
        });
    let mut intr = Intrinsics { fx: k0[(0, 0)], fy: k0[(1, 1)], cx: k0[(0, 2)], cy: k0[(1, 2)], k: [0.0; 3] };
    let mut poses: Vec<[f64; 6]> = hs.iter().map(|h| pose_from_h(&k0, h)).collect();

    let nv = views.len();
    let np = board.len();
    let n_par = 7 + 6 * nv;
    let cost = |intr: &Intrinsics, poses: &[[f64; 6]]| -> f64 {
        let mut r = vec![0.0; 2 * np];
        let mut s = 0.0;
        for (v, p) in views.iter().zip(poses) {
            residuals_view(intr, p, board, v, &mut r);
            s += r.iter().map(|x| x * x).sum::<f64>();
        }
        s
    };
    let mut lambda = 1e-3;
    let mut c = cost(&intr, &poses);
    let mut res = vec![0.0; 2 * np];
    let mut res2 = vec![0.0; 2 * np];
    for _it in 0..100 {
        // normal equations with block-sparse numeric Jacobian
        let mut h = DMatrix::<f64>::zeros(n_par, n_par);
        let mut g = DVector::<f64>::zeros(n_par);
        let ip = intr.to_vec();
        for (vi, (v, pose)) in views.iter().zip(&poses).enumerate() {
            residuals_view(&intr, pose, board, v, &mut res);
            // columns: 7 intrinsics + 6 pose
            let mut j = DMatrix::<f64>::zeros(2 * np, 13);
            for p in 0..13 {
                if (4..7).contains(&p) && p - 4 >= n_dist {
                    continue; // frozen coefficient: zero column
                }
                let mut ip2 = ip;
                let mut pose2 = *pose;
                let eps = if p < 4 { 1e-3 } else if p < 7 { 1e-6 } else { 1e-7 };
                if p < 7 {
                    ip2[p] += eps;
                } else {
                    pose2[p - 7] += eps;
                }
                residuals_view(&Intrinsics::from_slice(&ip2), &pose2, board, v, &mut res2);
                for r in 0..2 * np {
                    j[(r, p)] = (res2[r] - res[r]) / eps;
                }
            }
            let jt = j.transpose();
            let jtj = &jt * &j;
            let rv = DVector::from_column_slice(&res);
            let jtr = &jt * rv;
            let idx = |p: usize| if p < 7 { p } else { 7 + 6 * vi + (p - 7) };
            for a in 0..13 {
                g[idx(a)] += jtr[a];
                for b in 0..13 {
                    h[(idx(a), idx(b))] += jtj[(a, b)];
                }
            }
        }
        let mut improved = false;
        for _ in 0..10 {
            let mut hl = h.clone();
            for d in 0..n_par {
                hl[(d, d)] *= 1.0 + lambda;
                hl[(d, d)] += 1e-12;
            }
            let Some(ch) = hl.cholesky() else {
                lambda *= 10.0;
                continue;
            };
            let delta = ch.solve(&(-&g));
            let mut ip2 = ip;
            for p in 0..7 {
                ip2[p] += delta[p];
            }
            let intr2 = Intrinsics::from_slice(&ip2);
            let poses2: Vec<[f64; 6]> = poses.iter().enumerate().map(|(vi, p)| std::array::from_fn(|k| p[k] + delta[7 + 6 * vi + k])).collect();
            let c2 = cost(&intr2, &poses2);
            if c2 < c {
                let rel = (c - c2) / c;
                intr = intr2;
                poses = poses2;
                c = c2;
                lambda = (lambda * 0.3).max(1e-9);
                improved = rel > 1e-10;
                break;
            }
            lambda *= 10.0;
        }
        if !improved {
            break;
        }
    }
    let per_view_rms = views
        .iter()
        .zip(&poses)
        .map(|(v, p)| {
            residuals_view(&intr, p, board, v, &mut res);
            (res.iter().map(|x| x * x).sum::<f64>() / np as f64).sqrt()
        })
        .collect();
    let view_tilt_deg = poses.iter().map(|p| (rot(p) * V3::z()).z.abs().clamp(0.0, 1.0).acos().to_degrees()).collect();
    let view_dist_m = poses.iter().map(|p| V3::new(p[3], p[4], p[5]).norm()).collect();
    Some(CalibResult { intr, rms_px: (c / (nv * np) as f64).sqrt(), per_view_rms, view_tilt_deg, view_dist_m })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovers_synthetic_camera() {
        let truth = Intrinsics { fx: 420.0, fy: 418.0, cx: 322.0, cy: 176.0, k: [-0.32, 0.12, -0.02] };
        let board: Vec<V2> = (0..6).flat_map(|r| (0..9).map(move |c| V2::new(c as f64 * 0.023, r as f64 * 0.023))).collect();
        let mut views = Vec::new();
        for i in 0..12 {
            let a = i as f64;
            let pose = [0.4 * (a * 0.7).sin(), 0.4 * (a * 1.3).cos(), 0.2 * (a * 0.5).sin(), -0.09 + 0.05 * (a * 0.9).sin(), -0.06 + 0.04 * (a * 1.7).cos(), 0.35 + 0.1 * (a * 0.3).sin()];
            let r = rot(&pose);
            let t = V3::new(pose[3], pose[4], pose[5]);
            views.push(board.iter().map(|b| truth.project(&(r * V3::new(b.x, b.y, 0.0) + t))).collect());
        }
        let res = calibrate(&board, &views, 640, 360).unwrap();
        assert!(res.rms_px < 1e-3, "rms {}", res.rms_px);
        assert!((res.intr.fx - truth.fx).abs() < 0.5 && (res.intr.cx - truth.cx).abs() < 0.5, "{:?}", res.intr);
        assert!((res.intr.k[0] - truth.k[0]).abs() < 0.01, "{:?}", res.intr);
    }
}
