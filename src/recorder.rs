//! Saves raw JPEG frames (no re-encoding) + a CSV of timestamps and stick commands.
//! The folder is directly usable by COLMAP / nerfstudio / gsplat for Gaussian splatting.

use crate::protocol::{Sticks, VideoFrame};
use anyhow::Result;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Instant;

pub struct Recorder {
    dir: PathBuf,
    csv: File,
    n: u64,
    t0: Instant,
}

impl Recorder {
    pub fn new(dir: &Path) -> Result<Self> {
        fs::create_dir_all(dir.join("images"))?;
        let mut csv = File::create(dir.join("frames.csv"))?;
        writeln!(csv, "index,t_seconds,frame_id,roll,pitch,throttle,yaw,file")?;
        Ok(Recorder { dir: dir.to_path_buf(), csv, n: 0, t0: Instant::now() })
    }

    pub fn save(&mut self, f: &VideoFrame, sticks: Sticks) -> Result<()> {
        let name = format!("images/frame_{:06}.jpg", self.n);
        fs::write(self.dir.join(&name), &f.jpeg)?;
        writeln!(
            self.csv,
            "{},{:.3},{},{},{},{},{},{}",
            self.n,
            self.t0.elapsed().as_secs_f64(),
            f.frame_id,
            sticks.roll,
            sticks.pitch,
            sticks.throttle,
            sticks.yaw,
            name
        )?;
        self.n += 1;
        Ok(())
    }

    pub fn count(&self) -> u64 {
        self.n
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }
}
