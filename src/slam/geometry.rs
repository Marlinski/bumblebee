//! Multi-view geometry on normalized image coordinates (pinhole, undistorted, z = 1 plane).
//! Pose convention: `Pose` = T_cw (world -> camera), x_c = R x_w + t.

use nalgebra::{Isometry3, Matrix2x6, Matrix3, Matrix4, Matrix6, SMatrix, Point3, Translation3, UnitQuaternion, Vector2, Vector3, Vector6};

pub type Pose = Isometry3<f64>;
pub type V2 = Vector2<f64>;
pub type V3 = Vector3<f64>;

/// Small deterministic RNG (xorshift), so runs are reproducible.
pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed | 1)
    }
    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    pub fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

fn skew(v: &V3) -> Matrix3<f64> {
    Matrix3::new(0.0, -v.z, v.y, v.z, 0.0, -v.x, -v.y, v.x, 0.0)
}

/// Linear 8-point essential matrix from >= 8 correspondences (x2^T E x1 = 0), projected to
/// the essential manifold.
pub fn essential_8pt(p1: &[V2], p2: &[V2]) -> Option<Matrix3<f64>> {
    // Accumulate A^T A (9x9) instead of building A: constant memory.
    let mut ata = SMatrix::<f64, 9, 9>::zeros();
    for (a, b) in p1.iter().zip(p2) {
        let r = SMatrix::<f64, 9, 1>::from_column_slice(&[b.x * a.x, b.x * a.y, b.x, b.y * a.x, b.y * a.y, b.y, a.x, a.y, 1.0]);
        ata += r * r.transpose();
    }
    let eig = ata.symmetric_eigen();
    let (imin, _) = eig.eigenvalues.iter().enumerate().min_by(|a, b| a.1.total_cmp(b.1))?;
    let e = eig.eigenvectors.column(imin);
    let em = Matrix3::new(e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8]);
    let svd = em.svd(true, true);
    let (u, vt) = (svd.u?, svd.v_t?);
    Some(u * Matrix3::from_diagonal(&V3::new(1.0, 1.0, 0.0)) * vt)
}

/// Squared Sampson distance (normalized units).
#[inline]
pub fn sampson(e: &Matrix3<f64>, a: &V2, b: &V2) -> f64 {
    let x1 = V3::new(a.x, a.y, 1.0);
    let x2 = V3::new(b.x, b.y, 1.0);
    let ex1 = e * x1;
    let etx2 = e.transpose() * x2;
    let num = x2.dot(&ex1);
    num * num / (ex1.x * ex1.x + ex1.y * ex1.y + etx2.x * etx2.x + etx2.y * etx2.y + 1e-18)
}

/// RANSAC essential matrix. Returns (E, inlier mask).
pub fn ransac_essential(p1: &[V2], p2: &[V2], thresh: f64, iters: usize, rng: &mut Rng) -> Option<(Matrix3<f64>, Vec<bool>)> {
    let n = p1.len();
    if n < 8 {
        return None;
    }
    let th2 = thresh * thresh;
    let mut best: Option<(Matrix3<f64>, usize)> = None;
    let (mut s1, mut s2) = ([V2::zeros(); 8], [V2::zeros(); 8]);
    for _ in 0..iters {
        for k in 0..8 {
            let i = rng.below(n);
            s1[k] = p1[i];
            s2[k] = p2[i];
        }
        let Some(e) = essential_8pt(&s1, &s2) else { continue };
        let cnt = (0..n).filter(|&i| sampson(&e, &p1[i], &p2[i]) < th2).count();
        if best.as_ref().is_none_or(|b| cnt > b.1) {
            best = Some((e, cnt));
        }
    }
    let (e, _) = best?;
    // refit on all inliers
    let mask: Vec<bool> = (0..n).map(|i| sampson(&e, &p1[i], &p2[i]) < th2).collect();
    let (i1, i2): (Vec<V2>, Vec<V2>) = (0..n).filter(|&i| mask[i]).map(|i| (p1[i], p2[i])).unzip();
    let e = essential_8pt(&i1, &i2).unwrap_or(e);
    let mask: Vec<bool> = (0..n).map(|i| sampson(&e, &p1[i], &p2[i]) < th2).collect();
    Some((e, mask))
}

/// Linear triangulation of a point seen in two views (poses T_cw). Returns world point.
pub fn triangulate(t1: &Pose, t2: &Pose, a: &V2, b: &V2) -> Option<V3> {
    let p = |t: &Pose| t.to_homogeneous().fixed_view::<3, 4>(0, 0).into_owned();
    let (p1, p2) = (p(t1), p(t2));
    let mut m = Matrix4::zeros();
    m.set_row(0, &(p1.row(2) * a.x - p1.row(0)));
    m.set_row(1, &(p1.row(2) * a.y - p1.row(1)));
    m.set_row(2, &(p2.row(2) * b.x - p2.row(0)));
    m.set_row(3, &(p2.row(2) * b.y - p2.row(1)));
    let eig = (m.transpose() * m).symmetric_eigen();
    let (imin, _) = eig.eigenvalues.iter().enumerate().min_by(|x, y| x.1.total_cmp(y.1))?;
    let h = eig.eigenvectors.column(imin);
    if h[3].abs() < 1e-12 {
        return None;
    }
    Some(V3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]))
}

/// Angle (rad) between the two viewing rays of world point `x` from cameras t1, t2.
pub fn parallax(t1: &Pose, t2: &Pose, x: &V3) -> f64 {
    let c1 = t1.inverse().translation.vector;
    let c2 = t2.inverse().translation.vector;
    (x - c1).normalize().dot(&(x - c2).normalize()).clamp(-1.0, 1.0).acos()
}

/// Project world point; None if behind the camera.
#[inline]
pub fn project(t: &Pose, x: &V3) -> Option<(V2, f64)> {
    let pc = t * Point3::from(*x);
    if pc.z <= 1e-6 {
        return None;
    }
    Some((V2::new(pc.x / pc.z, pc.y / pc.z), pc.z))
}

/// Decompose E into (R, t) and pick the solution with most points in front of both cameras.
/// Returns T_c2c1 (unit-norm translation) and the triangulated inlier points (in c1 frame).
pub fn recover_pose(e: &Matrix3<f64>, p1: &[V2], p2: &[V2], mask: &[bool]) -> Option<(Pose, Vec<Option<V3>>)> {
    let svd = e.svd(true, true);
    let (mut u, mut vt) = (svd.u?, svd.v_t?);
    if u.determinant() < 0.0 {
        u = -u;
    }
    if vt.determinant() < 0.0 {
        vt = -vt;
    }
    let w = Matrix3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    let t: V3 = u.column(2).into_owned();
    let mut best: Option<(usize, Pose, Vec<Option<V3>>)> = None;
    for r in [u * w * vt, u * w.transpose() * vt] {
        for tt in [t, -t] {
            let rot = UnitQuaternion::from_matrix(&r);
            let pose2 = Pose::from_parts(Translation3::from(tt), rot);
            let id = Pose::identity();
            let mut pts = vec![None; p1.len()];
            let mut good = 0;
            for i in 0..p1.len() {
                if !mask[i] {
                    continue;
                }
                let Some(x) = triangulate(&id, &pose2, &p1[i], &p2[i]) else { continue };
                if x.z > 0.0 && (pose2 * Point3::from(x)).z > 0.0 {
                    good += 1;
                    pts[i] = Some(x);
                }
            }
            if best.as_ref().is_none_or(|b| good > b.0) {
                best = Some((good, pose2, pts));
            }
        }
    }
    best.map(|(_, p, x)| (p, x))
}

/// Apply a left se(3) increment [omega, v].
pub fn apply_delta(t: &Pose, d: &Vector6<f64>) -> Pose {
    let rot = UnitQuaternion::from_scaled_axis(V3::new(d[0], d[1], d[2]));
    let inc = Pose::from_parts(Translation3::new(d[3], d[4], d[5]), rot);
    inc * t
}

/// Robust motion-only optimization (Gauss-Newton, Huber in pixels).
/// `obs` = (world point, normalized observation, information weight).
/// Returns the optimized pose and per-observation inlier flags.
pub fn optimize_pose(init: &Pose, obs: &[(V3, V2, f64)], focal: f64, huber_px: f64, iters: usize) -> (Pose, Vec<bool>) {
    let mut t = *init;
    let mut inlier = vec![true; obs.len()];
    let chi2_th = (huber_px * 2.0) * (huber_px * 2.0); // outlier gate: 2x huber
    for round in 0..4 {
        for _ in 0..iters {
            let mut h = Matrix6::<f64>::zeros();
            let mut g = Vector6::<f64>::zeros();
            for (k, (x, z, w)) in obs.iter().enumerate() {
                if !inlier[k] {
                    continue;
                }
                let pc = t * Point3::from(*x);
                if pc.z <= 1e-6 {
                    continue;
                }
                let iz = 1.0 / pc.z;
                let e = (V2::new(pc.x * iz, pc.y * iz) - z) * focal;
                let en = e.norm();
                let hw = if en <= huber_px { 1.0 } else { huber_px / en };
                // d(proj)/d(pc) * d(pc)/d(delta), delta = [w, v] left perturbation
                let jp = nalgebra::Matrix2x3::new(iz, 0.0, -pc.x * iz * iz, 0.0, iz, -pc.y * iz * iz) * focal;
                let mut jd = nalgebra::Matrix3x6::zeros();
                jd.fixed_view_mut::<3, 3>(0, 0).copy_from(&(-skew(&pc.coords)));
                jd.fixed_view_mut::<3, 3>(0, 3).copy_from(&Matrix3::identity());
                let j: Matrix2x6<f64> = jp * jd;
                let ww = w * hw;
                h += j.transpose() * j * ww;
                g += j.transpose() * e * ww;
            }
            // Levenberg damping for stability with few/ill-conditioned observations
            for d in 0..6 {
                h[(d, d)] += 1e-6 + h[(d, d)] * 1e-4;
            }
            let Some(chol) = h.cholesky() else { break };
            let d = -chol.solve(&g);
            t = apply_delta(&t, &d);
            if d.norm() < 1e-7 {
                break;
            }
        }
        // re-classify outliers; last round keeps the classification
        let mut n_in = 0;
        for (k, (x, z, _)) in obs.iter().enumerate() {
            inlier[k] = match project(&t, x) {
                Some((p, _)) => ((p - z) * focal).norm_squared() < chi2_th,
                None => false,
            };
            n_in += inlier[k] as usize;
        }
        if round >= 1 && n_in < 10 {
            break;
        }
    }
    (t, inlier)
}

/// Refine a point given observations (pose, normalized obs). Gauss-Newton on 3 dof.
pub fn optimize_point(x0: &V3, obs: &[(Pose, V2)], focal: f64, huber_px: f64) -> V3 {
    let mut x = *x0;
    for _ in 0..5 {
        let mut h = Matrix3::<f64>::zeros();
        let mut g = V3::zeros();
        for (t, z) in obs {
            let pc = t * Point3::from(x);
            if pc.z <= 1e-6 {
                continue;
            }
            let iz = 1.0 / pc.z;
            let e = (V2::new(pc.x * iz, pc.y * iz) - z) * focal;
            let en = e.norm();
            let hw = if en <= huber_px { 1.0 } else { huber_px / en };
            let jp = nalgebra::Matrix2x3::new(iz, 0.0, -pc.x * iz * iz, 0.0, iz, -pc.y * iz * iz) * focal;
            let j = jp * t.rotation.to_rotation_matrix().matrix();
            h += j.transpose() * j * hw;
            g += j.transpose() * e * hw;
        }
        for d in 0..3 {
            h[(d, d)] += 1e-9 + h[(d, d)] * 1e-4;
        }
        let Some(c) = h.cholesky() else { break };
        let d = -c.solve(&g);
        x += d;
        if d.norm() < 1e-8 {
            break;
        }
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene(rng: &mut Rng, n: usize) -> Vec<V3> {
        (0..n)
            .map(|_| {
                let r = |rng: &mut Rng| (rng.next() % 10000) as f64 / 10000.0;
                V3::new(r(rng) * 4.0 - 2.0, r(rng) * 2.0 - 1.0, 2.0 + r(rng) * 3.0)
            })
            .collect()
    }

    #[test]
    fn essential_and_recover() {
        let mut rng = Rng::new(3);
        let pts = scene(&mut rng, 200);
        let t2 = Pose::from_parts(Translation3::new(-0.3, 0.05, 0.02), UnitQuaternion::from_euler_angles(0.02, -0.1, 0.03));
        let id = Pose::identity();
        let (mut p1, mut p2) = (vec![], vec![]);
        for x in &pts {
            p1.push(project(&id, x).unwrap().0);
            p2.push(project(&t2, x).unwrap().0);
        }
        // 20% outliers
        for i in 0..40 {
            p2[i] += V2::new(0.05, -0.04);
        }
        let (e, mask) = ransac_essential(&p1, &p2, 1.5 / 450.0, 200, &mut rng).unwrap();
        let n_in = mask.iter().filter(|&&m| m).count();
        assert!(n_in >= 155 && n_in <= 165, "inliers {n_in}");
        let (pose, _) = recover_pose(&e, &p1, &p2, &mask).unwrap();
        let t_true = t2.translation.vector.normalize();
        assert!((pose.translation.vector - t_true).norm() < 0.02, "{:?}", pose.translation);
        assert!(pose.rotation.angle_to(&t2.rotation) < 0.005);
    }

    #[test]
    fn pose_optimization_converges_with_outliers() {
        let mut rng = Rng::new(9);
        let pts = scene(&mut rng, 150);
        let truth = Pose::from_parts(Translation3::new(0.2, -0.1, 0.3), UnitQuaternion::from_euler_angles(0.05, 0.1, -0.02));
        let mut obs: Vec<(V3, V2, f64)> = pts.iter().map(|x| (*x, project(&truth, x).unwrap().0, 1.0)).collect();
        for o in obs.iter_mut().take(30) {
            o.1 += V2::new(0.03, 0.02);
        }
        let init = Pose::from_parts(Translation3::new(0.1, 0.0, 0.2), UnitQuaternion::from_euler_angles(0.0, 0.05, 0.0));
        let (p, inl) = optimize_pose(&init, &obs, 450.0, 2.0, 10);
        assert!((p.translation.vector - truth.translation.vector).norm() < 1e-3);
        assert_eq!(inl.iter().take(30).filter(|&&b| b).count(), 0);
        assert_eq!(inl.iter().skip(30).filter(|&&b| b).count(), 120);
    }

    #[test]
    fn triangulation() {
        let t1 = Pose::identity();
        let t2 = Pose::from_parts(Translation3::new(-0.5, 0.0, 0.0), UnitQuaternion::identity());
        let x = V3::new(0.3, -0.2, 3.0);
        let y = triangulate(&t1, &t2, &project(&t1, &x).unwrap().0, &project(&t2, &x).unwrap().0).unwrap();
        assert!((x - y).norm() < 1e-9);
    }
}
