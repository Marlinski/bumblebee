//! Pinhole camera model shared by the simulator and the SLAM.

use anyhow::{Context, Result};
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// Radial distortion (k1, k2), normalized coordinates. 0 for the simulator.
    pub k1: f64,
    pub k2: f64,
    pub k3: f64,
    /// Camera pitched down from the drone's forward axis, degrees.
    pub tilt_deg: f64,
    /// Camera mounted upside down on the airframe (raw images are rotated 180 degrees).
    pub upside_down: bool,
}

impl Camera {
    /// Pinhole from horizontal field of view.
    pub fn from_hfov(width: u32, height: u32, hfov_deg: f64, tilt_deg: f64) -> Self {
        let fx = (width as f64 / 2.0) / (hfov_deg.to_radians() / 2.0).tan();
        Camera { width, height, fx, fy: fx, cx: width as f64 / 2.0, cy: height as f64 / 2.0, k1: 0.0, k2: 0.0, k3: 0.0, tilt_deg, upside_down: false }
    }

    /// Camera used by the simulator (and as a first guess for the real drone until calibrated).
    pub fn sim_default() -> Self {
        Self::from_hfov(640, 360, 90.0, 15.0)
    }

    /// Pixel -> normalized image coordinates (undistorted).
    pub fn unproject(&self, u: f64, v: f64) -> (f64, f64) {
        let (mut x, mut y) = ((u - self.cx) / self.fx, (v - self.cy) / self.fy);
        if self.k1 != 0.0 || self.k2 != 0.0 || self.k3 != 0.0 {
            // a few fixed-point iterations to invert the radial model
            let (xd, yd) = (x, y);
            for _ in 0..20 {
                let r2 = x * x + y * y;
                let f = self.radial(r2);
                x = xd / f;
                y = yd / f;
            }
        }
        (x, y)
    }

    /// Normalized -> pixel (with distortion).
    pub fn project_normalized(&self, x: f64, y: f64) -> (f64, f64) {
        let f = self.radial(x * x + y * y);
        (self.fx * x * f + self.cx, self.fy * y * f + self.cy)
    }

    #[inline]
    fn radial(&self, r2: f64) -> f64 {
        1.0 + r2 * (self.k1 + r2 * (self.k2 + r2 * self.k3))
    }

    /// Simple `key = value` text format.
    pub fn load(path: &Path) -> Result<Self> {
        let txt = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
        let mut c = Self::sim_default();
        for line in txt.lines() {
            let line = line.split('#').next().unwrap().trim();
            let Some((k, v)) = line.split_once('=') else { continue };
            let v: f64 = v.trim().parse().with_context(|| format!("bad value in {line}"))?;
            match k.trim() {
                "width" => c.width = v as u32,
                "height" => c.height = v as u32,
                "fx" => c.fx = v,
                "fy" => c.fy = v,
                "cx" => c.cx = v,
                "cy" => c.cy = v,
                "k1" => c.k1 = v,
                "k2" => c.k2 = v,
                "k3" => c.k3 = v,
                "tilt_deg" => c.tilt_deg = v,
                "upside_down" => c.upside_down = v != 0.0,
                _ => {}
            }
        }
        Ok(c)
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        let c = self;
        std::fs::write(
            path,
            format!(
                "width = {}\nheight = {}\nfx = {}\nfy = {}\ncx = {}\ncy = {}\nk1 = {}\nk2 = {}\nk3 = {}\ntilt_deg = {}\nupside_down = {}\n",
                c.width, c.height, c.fx, c.fy, c.cx, c.cy, c.k1, c.k2, c.k3, c.tilt_deg, c.upside_down as u8
            ),
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distortion_roundtrip() {
        let mut c = Camera::sim_default();
        c.k1 = -0.25;
        c.k2 = 0.05;
        let (u, v) = c.project_normalized(0.4, -0.2);
        let (x, y) = c.unproject(u, v);
        assert!((x - 0.4).abs() < 1e-4 && (y + 0.2).abs() < 1e-4, "{x} {y}");
    }
}
