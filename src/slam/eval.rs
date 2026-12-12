//! Trajectory evaluation: Umeyama similarity alignment and absolute trajectory error.

use super::geometry::V3;
use nalgebra::{Matrix3, Rotation3};

#[derive(Debug, Clone, Copy)]
pub struct Sim3 {
    pub s: f64,
    pub r: Rotation3<f64>,
    pub t: V3,
}

impl Sim3 {
    pub fn apply(&self, p: &V3) -> V3 {
        self.r * p * self.s + self.t
    }
}

/// Least-squares similarity mapping `src` onto `dst` (Umeyama 1991).
pub fn umeyama(src: &[V3], dst: &[V3]) -> Option<Sim3> {
    let n = src.len();
    if n < 3 || n != dst.len() {
        return None;
    }
    let ms = src.iter().sum::<V3>() / n as f64;
    let md = dst.iter().sum::<V3>() / n as f64;
    let mut cov = Matrix3::zeros();
    let mut var_s = 0.0;
    for (a, b) in src.iter().zip(dst) {
        let (da, db) = (a - ms, b - md);
        cov += db * da.transpose();
        var_s += da.norm_squared();
    }
    cov /= n as f64;
    var_s /= n as f64;
    let svd = cov.svd(true, true);
    let (u, vt) = (svd.u?, svd.v_t?);
    let mut d = Matrix3::identity();
    if (u * vt).determinant() < 0.0 {
        d[(2, 2)] = -1.0;
    }
    let r = u * d * vt;
    let s = (svd.singular_values.component_mul(&d.diagonal())).sum() / var_s.max(1e-12);
    let r = Rotation3::from_matrix_unchecked(r);
    let t = md - r * ms * s;
    Some(Sim3 { s, r, t })
}

/// RMS position error after similarity alignment.
pub fn ate_rmse(est: &[V3], truth: &[V3]) -> Option<(f64, Sim3)> {
    let a = umeyama(est, truth)?;
    let e = est.iter().zip(truth).map(|(p, q)| (a.apply(p) - q).norm_squared()).sum::<f64>() / est.len() as f64;
    Some((e.sqrt(), a))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn umeyama_recovers_similarity() {
        let src: Vec<V3> = (0..20).map(|i| V3::new((i as f64 * 0.7).sin(), (i as f64 * 1.3).cos(), i as f64 * 0.1)).collect();
        let r = Rotation3::from_euler_angles(0.3, -0.2, 1.1);
        let dst: Vec<V3> = src.iter().map(|p| r * p * 2.5 + V3::new(1.0, -2.0, 0.5)).collect();
        let (e, a) = ate_rmse(&src, &dst).unwrap();
        assert!(e < 1e-9 && (a.s - 2.5).abs() < 1e-9);
    }
}
