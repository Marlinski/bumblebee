//! `bumblebee calibrate`: recording directory -> camera file.

use super::detect::find_checkerboard;
use super::pattern::Board;
use super::solve::{calibrate_with, CalibResult};
use crate::camera::Camera;
use crate::slam::features::Gray;
use anyhow::{bail, Context, Result};
use nalgebra::Vector2;
use rayon::prelude::*;
use std::path::{Path, PathBuf};

type V2 = Vector2<f64>;

pub fn run(dir: &Path, square_mm: f64, max_views: usize, n_dist: usize, tilt_deg: f64, out: &Path) -> Result<CalibResult> {
    let img_dir = if dir.join("images").is_dir() { dir.join("images") } else { dir.to_path_buf() };
    let mut files: Vec<PathBuf> = std::fs::read_dir(&img_dir)
        .with_context(|| format!("read {}", img_dir.display()))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "jpg"))
        .collect();
    files.sort();
    let board = Board::default();
    let (nx, ny) = board.inner_corners();
    let t = std::time::Instant::now();
    let dets: Vec<(PathBuf, Vec<V2>)> = files
        .par_iter()
        .filter_map(|f| {
            let img = image::open(f).ok()?.to_rgb8();
            let g = Gray::from_rgb(img.as_raw(), img.width() as usize, img.height() as usize);
            find_checkerboard(&g, nx, ny).map(|d| (f.clone(), d.corners))
        })
        .collect();
    let (w, h) = files.first().and_then(|f| image::image_dimensions(f).ok()).unwrap_or((640, 360));
    println!("checkerboard found in {} / {} frames ({:.1}s)", dets.len(), files.len(), t.elapsed().as_secs_f64());
    if dets.len() < 8 {
        bail!("not enough checkerboard views (need >= 8)");
    }
    // Diverse subset: farthest-point sampling on a descriptor of where/how big/how tilted the
    // board is (centroid, apparent size, side-length ratios = perspective).
    let desc: Vec<[f64; 6]> = dets
        .iter()
        .map(|(_, c)| {
            let cen = c.iter().sum::<V2>() / c.len() as f64;
            let (tl, tr, bl, br) = (c[0], c[nx - 1], c[nx * (ny - 1)], c[nx * ny - 1]);
            let (top, bot, left, right) = ((tr - tl).norm(), (br - bl).norm(), (bl - tl).norm(), (br - tr).norm());
            let size = (top + bot + left + right) / 4.0;
            [cen.x / w as f64, cen.y / h as f64, size / w as f64, (top / bot).ln() * 2.0, (left / right).ln() * 2.0, (tr - tl).y.atan2((tr - tl).x)]
        })
        .collect();
    let mut chosen = vec![0usize];
    let mut dmin: Vec<f64> = desc.iter().map(|d| dist(d, &desc[0])).collect();
    while chosen.len() < max_views.min(dets.len()) {
        let (i, _) = dmin.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap();
        chosen.push(i);
        for (k, d) in desc.iter().enumerate() {
            dmin[k] = dmin[k].min(dist(d, &desc[i]));
        }
    }
    let sq = square_mm / 1000.0;
    let pts: Vec<V2> = (0..ny).flat_map(|r| (0..nx).map(move |c| V2::new(c as f64 * sq, r as f64 * sq))).collect();
    let mut views: Vec<Vec<V2>> = chosen.iter().map(|&i| dets[i].1.clone()).collect();
    let mut res = calibrate_with(&pts, &views, w, h, n_dist).context("calibration failed")?;
    // drop outlier views (bad detection / motion blur) and refit
    let mut sorted = res.per_view_rms.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let lim = (sorted[sorted.len() / 2] * 3.0).max(0.5);
    let keep: Vec<usize> = (0..views.len()).filter(|&i| res.per_view_rms[i] <= lim).collect();
    if keep.len() < views.len() && keep.len() >= 8 {
        println!("dropping {} outlier views (rms > {lim:.2} px)", views.len() - keep.len());
        views = keep.iter().map(|&i| views[i].clone()).collect();
        res = calibrate_with(&pts, &views, w, h, n_dist).context("calibration failed")?;
    }
    let i = res.intr;
    println!(
        "{} views, RMS reprojection error {:.3} px\nfx={:.2} fy={:.2} cx={:.2} cy={:.2} k=[{:.4}, {:.4}, {:.4}]\nhorizontal FOV ~ {:.1} deg",
        views.len(),
        res.rms_px,
        i.fx,
        i.fy,
        i.cx,
        i.cy,
        i.k[0],
        i.k[1],
        i.k[2],
        2.0 * (w as f64 / 2.0 / i.fx).atan().to_degrees()
    );
    let mut tilts = res.view_tilt_deg.clone();
    tilts.sort_by(|a, b| a.total_cmp(b));
    let mut d = res.view_dist_m.clone();
    d.sort_by(|a, b| a.total_cmp(b));
    println!(
        "view tilt: median {:.0} deg, max {:.0} deg | distance {:.2}..{:.2} m",
        tilts[tilts.len() / 2],
        tilts[tilts.len() - 1],
        d[0],
        d[d.len() - 1]
    );
    if tilts[tilts.len() * 3 / 4] < 20.0 {
        println!("WARNING: views are mostly face-on; focal length is poorly constrained. Record more views with the board tilted 30-50 deg.");
    }
    let cam = Camera { width: w, height: h, fx: i.fx, fy: i.fy, cx: i.cx, cy: i.cy, k1: i.k[0], k2: i.k[1], k3: i.k[2], tilt_deg, upside_down: false };
    cam.save(out)?;
    println!("wrote {}", out.display());
    Ok(res)
}

fn dist(a: &[f64; 6], b: &[f64; 6]) -> f64 {
    a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum::<f64>().sqrt()
}
