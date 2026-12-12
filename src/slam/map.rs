//! Map data: keyframes, map points, and a uniform grid over keypoints for radius queries.

use super::features::{Descriptor, Keypoint};
use super::geometry::{Pose, V2, V3};

/// Uniform grid over keypoint positions (pixels) for fast radius search.
pub struct Grid {
    cell: f32,
    gw: usize,
    gh: usize,
    cells: Vec<Vec<u32>>,
}

impl Grid {
    pub fn new(kps: &[Keypoint], w: u32, h: u32, cell: f32) -> Self {
        let (gw, gh) = ((w as f32 / cell).ceil() as usize, (h as f32 / cell).ceil() as usize);
        let mut cells = vec![Vec::new(); gw * gh];
        for (i, k) in kps.iter().enumerate() {
            let (cx, cy) = ((k.u / cell) as usize, (k.v / cell) as usize);
            if cx < gw && cy < gh {
                cells[cy * gw + cx].push(i as u32);
            }
        }
        Grid { cell, gw, gh, cells }
    }

    /// Indices of keypoints within `r` px of (u, v) (square window; caller checks exact distance if needed).
    pub fn query(&self, u: f32, v: f32, r: f32, out: &mut Vec<u32>) {
        out.clear();
        let x0 = ((u - r) / self.cell).floor().max(0.0) as usize;
        let y0 = ((v - r) / self.cell).floor().max(0.0) as usize;
        let x1 = (((u + r) / self.cell).floor() as isize).min(self.gw as isize - 1);
        let y1 = (((v + r) / self.cell).floor() as isize).min(self.gh as isize - 1);
        if x1 < 0 || y1 < 0 {
            return;
        }
        for cy in y0..=y1 as usize {
            for cx in x0..=x1 as usize {
                out.extend_from_slice(&self.cells[cy * self.gw + cx]);
            }
        }
    }
}

/// One processed image: features + undistorted normalized coordinates.
pub struct Frame {
    pub id: u64,
    pub kps: Vec<Keypoint>,
    pub desc: Vec<Descriptor>,
    /// Undistorted normalized image coordinates of each keypoint.
    pub xn: Vec<V2>,
    pub grid: Grid,
    pub pose: Pose,
    /// Map point associated with each keypoint.
    pub mp: Vec<Option<u32>>,
}

pub struct KeyFrame {
    pub frame_id: u64,
    pub pose: Pose,
    pub kps: Vec<Keypoint>,
    pub desc: Vec<Descriptor>,
    pub xn: Vec<V2>,
    pub mp: Vec<Option<u32>>,
}

impl KeyFrame {
    pub fn center(&self) -> V3 {
        self.pose.inverse().translation.vector
    }
    pub fn n_tracked(&self, map: &Map) -> usize {
        self.mp.iter().flatten().filter(|&&p| !map.mps[p as usize].bad).count()
    }
}

pub struct MapPoint {
    pub pos: V3,
    pub desc: Descriptor,
    /// (keyframe index, keypoint index)
    pub obs: Vec<(u32, u32)>,
    /// Times predicted visible / actually matched during tracking (quality statistics).
    pub visible: u32,
    pub found: u32,
    pub first_kf: u32,
    pub bad: bool,
    /// Last frame id this point was considered in, to deduplicate local-map collection.
    pub stamp: u64,
}

#[derive(Default)]
pub struct Map {
    pub kfs: Vec<KeyFrame>,
    pub mps: Vec<MapPoint>,
}

impl Map {
    pub fn add_point(&mut self, pos: V3, desc: Descriptor, obs: Vec<(u32, u32)>, first_kf: u32) -> u32 {
        let id = self.mps.len() as u32;
        for &(k, i) in &obs {
            self.kfs[k as usize].mp[i as usize] = Some(id);
        }
        self.mps.push(MapPoint { pos, desc, obs, visible: 1, found: 1, first_kf, bad: false, stamp: 0 });
        id
    }

    /// Remove one observation; the point goes bad when fewer than 2 remain.
    pub fn erase_obs(&mut self, pid: u32, kf: u32) {
        let p = &mut self.mps[pid as usize];
        if let Some(pos) = p.obs.iter().position(|o| o.0 == kf) {
            let (_, kp) = p.obs.swap_remove(pos);
            self.kfs[kf as usize].mp[kp as usize] = None;
        }
        if p.obs.len() < 2 {
            self.set_bad(pid);
        }
    }

    pub fn set_bad(&mut self, pid: u32) {
        let obs = std::mem::take(&mut self.mps[pid as usize].obs);
        for (k, i) in obs {
            if self.kfs[k as usize].mp[i as usize] == Some(pid) {
                self.kfs[k as usize].mp[i as usize] = None;
            }
        }
        self.mps[pid as usize].bad = true;
    }

    pub fn good_points(&self) -> impl Iterator<Item = &MapPoint> {
        self.mps.iter().filter(|p| !p.bad)
    }
}
