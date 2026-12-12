//! Monocular keyframe SLAM front-end + local mapping (single thread, bounded work per frame).
//!
//! - init: two-view essential matrix on a reference frame with enough parallax
//! - tracking: constant-velocity prediction, projection of the local map, guided radius search,
//!   robust motion-only optimization
//! - keyframes: inserted when tracking weakens; new points triangulated against recent
//!   keyframes with an epipolar check; local alternating bundle adjustment; point culling
//! - relocalization when lost: descriptor matching against recent keyframes

use super::features::{extract, hamming, Descriptor, ExtractorConfig, Gray};
use super::geometry::*;
use super::map::{Frame, Grid, KeyFrame, Map};
use crate::camera::Camera;
use nalgebra::Point3;
use std::time::Instant;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Init,
    Tracking,
    Lost,
}

pub struct SlamConfig {
    pub extractor: ExtractorConfig,
    /// Keyframes optimized in local BA.
    pub ba_window: usize,
    /// Keyframes used for local-map tracking.
    pub local_kfs: usize,
    pub huber_px: f64,
    pub min_tracked: usize,
    /// Constant-velocity pose prediction. Off by default: in simulation it made the estimate
    /// lock onto ambiguous matches agreeing with the prediction (rotation over-estimated ~2x
    /// during turns, then lost), while zero-motion prediction + two-stage matching tracks fine.
    pub motion_model: bool,
}

impl Default for SlamConfig {
    fn default() -> Self {
        SlamConfig { extractor: ExtractorConfig::default(), ba_window: 6, local_kfs: 12, huber_px: 2.0, min_tracked: 30, motion_model: false }
    }
}

#[derive(Debug, Clone)]
pub struct FrameResult {
    pub state: State,
    /// T_cw if tracked.
    pub pose: Option<Pose>,
    pub tracked: usize,
    pub new_kf: bool,
    pub ms: f64,
}

pub struct Slam {
    pub cam: Camera,
    pub cfg: SlamConfig,
    pub map: Map,
    pub state: State,
    init_ref: Option<Frame>,
    last: Option<Frame>,
    velocity: Option<Pose>,
    frames_since_kf: usize,
    ref_kf_tracked: usize,
    rng: Rng,
    next_id: u64,
    buf: Vec<u32>,
    /// Unique marker per local-map query (dedup of candidate points).
    query_stamp: u64,
    /// Consecutive well-tracked frames (motion model only trusted after 2).
    streak: usize,
}

const TH_HIGH: u32 = 64;
const TH_LOW: u32 = 50;

impl Slam {
    pub fn new(cam: Camera, cfg: SlamConfig) -> Self {
        Slam {
            cam,
            cfg,
            map: Map::default(),
            state: State::Init,
            init_ref: None,
            last: None,
            velocity: None,
            frames_since_kf: 0,
            ref_kf_tracked: 0,
            rng: Rng::new(7),
            next_id: 0,
            buf: Vec::with_capacity(256),
            query_stamp: 1,
            streak: 0,
        }
    }

    fn focal(&self) -> f64 {
        0.5 * (self.cam.fx + self.cam.fy)
    }

    fn make_frame(&mut self, g: &Gray) -> Frame {
        let f = extract(g, &self.cfg.extractor);
        let xn = f.kps.iter().map(|k| {
            let (x, y) = self.cam.unproject(k.u as f64, k.v as f64);
            V2::new(x, y)
        }).collect();
        let grid = Grid::new(&f.kps, self.cam.width, self.cam.height, 16.0);
        let n = f.kps.len();
        let id = self.next_id;
        self.next_id += 1;
        Frame { id, kps: f.kps, desc: f.desc, xn, grid, pose: Pose::identity(), mp: vec![None; n] }
    }

    pub fn process(&mut self, g: &Gray) -> FrameResult {
        let t0 = Instant::now();
        let mut frame = self.make_frame(g);
        let mut new_kf = false;
        let mut tracked = 0;
        match self.state {
            State::Init => {
                if self.try_init(&mut frame) {
                    self.state = State::Tracking;
                    tracked = frame.mp.iter().flatten().count();
                    new_kf = true;
                }
            }
            State::Tracking => {
                tracked = self.track(&mut frame);
                if tracked < self.cfg.min_tracked {
                    self.state = State::Lost;
                    self.velocity = None;
                    self.last = None; // a stale frame would poison the motion model after relocalization
                } else if self.need_keyframe(tracked) {
                    self.insert_keyframe(&frame);
                    new_kf = true;
                }
            }
            State::Lost => {
                if self.relocalize(&mut frame) {
                    tracked = self.track_local_map(&mut frame, 10.0);
                    if tracked >= self.cfg.min_tracked {
                        self.state = State::Tracking;
                        self.velocity = None;
                    }
                }
            }
        }
        let pose = (self.state == State::Tracking).then_some(frame.pose);
        if self.state == State::Tracking {
            self.streak += 1;
            self.velocity = match &self.last {
                Some(last) if self.streak >= 3 && self.cfg.motion_model => Some(frame.pose * last.pose.inverse()),
                _ => None,
            };
            self.last = Some(frame);
        } else {
            self.streak = 0;
        }
        FrameResult { state: self.state, pose, tracked, new_kf, ms: t0.elapsed().as_secs_f64() * 1000.0 }
    }

    // ---------------------------------------------------------------- init

    fn try_init(&mut self, cur: &mut Frame) -> bool {
        if cur.kps.len() < 150 {
            return false;
        }
        let Some(rf) = self.init_ref.take() else {
            let ph = self.make_frame_like(cur);
            self.init_ref = Some(std::mem::replace(cur, ph));
            return false;
        };
        // window matching ref -> cur
        let mut best_for_cur: Vec<Option<(u32, u32)>> = vec![None; cur.kps.len()]; // (dist, ref idx)
        for (i, k) in rf.kps.iter().enumerate() {
            cur.grid.query(k.u, k.v, 100.0, &mut self.buf);
            let (mut b1, mut b2, mut bi) = (u32::MAX, u32::MAX, 0u32);
            for &j in &self.buf {
                let d = hamming(&rf.desc[i], &cur.desc[j as usize]);
                if d < b1 {
                    b2 = b1;
                    b1 = d;
                    bi = j;
                } else if d < b2 {
                    b2 = d;
                }
            }
            if b1 < TH_LOW && (b1 as f32) < 0.8 * b2 as f32 && best_for_cur[bi as usize].is_none_or(|e| b1 < e.0) {
                best_for_cur[bi as usize] = Some((b1, i as u32));
            }
        }
        let pairs: Vec<(usize, usize)> = best_for_cur.iter().enumerate().filter_map(|(j, e)| e.map(|(_, i)| (i as usize, j))).collect();
        let age = cur.id - rf.id;
        if pairs.len() < 100 {
            if std::env::var_os("SLAM_DEBUG").is_some() {
                eprintln!("  init age {age}: only {} pairs (ref {} kps, cur {})", pairs.len(), rf.kps.len(), cur.kps.len());
            }
            self.keep_or_reset_ref(rf, cur, pairs.len() < 60 || age > 40);
            return false;
        }
        let p1: Vec<V2> = pairs.iter().map(|&(i, _)| rf.xn[i]).collect();
        let p2: Vec<V2> = pairs.iter().map(|&(_, j)| cur.xn[j]).collect();
        let f = self.focal();
        let Some((e, mask)) = ransac_essential(&p1, &p2, 1.5 / f, 200, &mut self.rng) else {
            self.keep_or_reset_ref(rf, cur, age > 40);
            return false;
        };
        let Some((t21, pts)) = recover_pose(&e, &p1, &p2, &mask) else {
            self.keep_or_reset_ref(rf, cur, age > 40);
            return false;
        };
        let id = Pose::identity();
        let mut good: Vec<(usize, usize, V3)> = Vec::new();
        let mut parallaxes = Vec::new();
        let mut dbg_c = [0usize; 3];
        for (k, x) in pts.iter().enumerate() {
            let Some(x) = x else { continue };
            let par = parallax(&id, &t21, x);
            let ok = |t: &Pose, z: &V2| project(t, x).is_some_and(|(p, _)| ((p - z) * f).norm() < 4.0);
            if std::env::var_os("SLAM_DEBUG").is_some() {
                dbg_c[0] += 1;
                if par <= 1.0f64.to_radians() { dbg_c[1] += 1; }
                if !ok(&id, &p1[k]) || !ok(&t21, &p2[k]) { dbg_c[2] += 1; }
            }
            if par > 1.0f64.to_radians() && ok(&id, &p1[k]) && ok(&t21, &p2[k]) {
                good.push((pairs[k].0, pairs[k].1, *x));
                parallaxes.push(par);
            }
        }
        parallaxes.sort_by(|a, b| a.total_cmp(b));
        if std::env::var_os("SLAM_DEBUG").is_some() {
            let med = parallaxes.get(parallaxes.len() / 2).copied().unwrap_or(0.0).to_degrees();
            eprintln!("  init age {age}: pairs {} ransac-inl {} tri {} lowpar {} reproj {} good {} median parallax {med:.2} deg |t|={:.3}", pairs.len(), mask.iter().filter(|&&b| b).count(), dbg_c[0], dbg_c[1], dbg_c[2], good.len(), t21.translation.vector.norm());
        }
        if good.len() < 80 || parallaxes[parallaxes.len() / 2] < 1.5f64.to_radians() {
            self.keep_or_reset_ref(rf, cur, age > 40);
            return false;
        }
        // scale: median depth = 1
        let mut depths: Vec<f64> = good.iter().map(|g| g.2.z).collect();
        depths.sort_by(|a, b| a.total_cmp(b));
        let s = 1.0 / depths[depths.len() / 2];
        let mut t21 = t21;
        t21.translation.vector *= s;
        self.map = Map::default();
        self.map.kfs.push(KeyFrame { frame_id: rf.id, pose: id, kps: rf.kps, desc: rf.desc.clone(), xn: rf.xn, mp: vec![None; rf.desc.len()] });
        cur.pose = t21;
        self.map.kfs.push(KeyFrame { frame_id: cur.id, pose: t21, kps: cur.kps.clone(), desc: cur.desc.clone(), xn: cur.xn.clone(), mp: vec![None; cur.kps.len()] });
        for (i, j, x) in good {
            let pid = self.map.add_point(x * s, cur.desc[j], vec![(0, i as u32), (1, j as u32)], 0);
            let _ = pid;
        }
        self.local_ba(1, 10);
        cur.pose = self.map.kfs[1].pose;
        cur.mp = self.map.kfs[1].mp.clone();
        self.frames_since_kf = 0;
        self.ref_kf_tracked = self.map.kfs[1].n_tracked(&self.map);
        self.velocity = None;
        true
    }

    fn keep_or_reset_ref(&mut self, rf: Frame, cur: &mut Frame, reset: bool) {
        if reset {
            let ph = self.make_frame_like(cur);
            self.init_ref = Some(std::mem::replace(cur, ph));
        } else {
            self.init_ref = Some(rf);
        }
    }

    /// Cheap placeholder used with mem::replace (never processed).
    fn make_frame_like(&self, f: &Frame) -> Frame {
        Frame { id: f.id, kps: Vec::new(), desc: Vec::new(), xn: Vec::new(), grid: Grid::new(&[], self.cam.width, self.cam.height, 16.0), pose: f.pose, mp: Vec::new() }
    }

    // ---------------------------------------------------------------- tracking

    fn track(&mut self, frame: &mut Frame) -> usize {
        let last_pose = self.last.as_ref().map(|l| l.pose).unwrap_or_else(|| self.map.kfs.last().unwrap().pose);
        frame.pose = match self.velocity {
            Some(v) => v * last_pose,
            None => last_pose,
        };
        let pred = frame.pose;
        let n = self.track_local_map(frame, 12.0);
        if std::env::var_os("VEL_DEBUG").is_some() {
            let a = |p: &Pose| (p.rotation * last_pose.rotation.inverse()).angle().to_degrees();
            eprintln!("  vel: pred step {:.2} deg, optimized step {:.2} deg, n={n}", a(&pred), a(&frame.pose));
        }
        if n >= self.cfg.min_tracked {
            return n;
        }
        // retry: no motion model, wider window
        frame.pose = last_pose;
        frame.mp.iter_mut().for_each(|m| *m = None);
        let n2 = self.track_local_map(frame, 35.0);
        if std::env::var_os("SLAM_DEBUG").is_some() {
            eprintln!("  track fail: predicted={n} (vel={}) retry={n2}", self.velocity.is_some());
        }
        n2
    }

    /// Project local map points, radius-search, optimize. Returns inlier count.
    fn track_local_map(&mut self, frame: &mut Frame, radius: f32) -> usize {
        let nk = self.map.kfs.len();
        let first = nk.saturating_sub(self.cfg.local_kfs);
        self.query_stamp += 1;
        let stamp = self.query_stamp;
        let mut cand: Vec<u32> = Vec::new();
        for k in (first..nk).rev() {
            for &pid in self.map.kfs[k].mp.iter().flatten() {
                let p = &mut self.map.mps[pid as usize];
                if !p.bad && p.stamp != stamp {
                    p.stamp = stamp;
                    cand.push(pid);
                }
            }
        }
        let (w, h) = (self.cam.width as f64, self.cam.height as f64);
        let mut best: Vec<Option<(u32, u32)>> = vec![None; frame.kps.len()]; // (dist, pid)
        for round in 0..2 {
            // round 0: search with predicted pose; round 1: after a first optimization, narrow search
            let r = if round == 0 { radius } else { 6.0 };
            if round == 1 {
                best.iter_mut().for_each(|b| *b = None);
            }
            for &pid in &cand {
                let p = &self.map.mps[pid as usize];
                let pc = frame.pose * Point3::from(p.pos);
                if pc.z < 0.05 {
                    continue;
                }
                let (u, v) = self.cam.project_normalized(pc.x / pc.z, pc.y / pc.z);
                if u < 0.0 || v < 0.0 || u >= w || v >= h {
                    continue;
                }
                if round == 0 {
                    self.map.mps[pid as usize].visible += 1;
                }
                frame.grid.query(u as f32, v as f32, r, &mut self.buf);
                let (mut b1, mut b2, mut bi) = (u32::MAX, u32::MAX, 0u32);
                for &j in &self.buf {
                    let k = &frame.kps[j as usize];
                    if (k.u - u as f32).abs() > r || (k.v - v as f32).abs() > r {
                        continue;
                    }
                    let d = hamming(&self.map.mps[pid as usize].desc, &frame.desc[j as usize]);
                    if d < b1 {
                        b2 = b1;
                        b1 = d;
                        bi = j;
                    } else if d < b2 {
                        b2 = d;
                    }
                }
                // round 0 anchors the pose: strict descriptor + ratio so ambiguous matches cannot
                // drag the estimate towards the prediction; round 1 is looser around the refined pose
                let (th, ratio) = if round == 0 { (TH_LOW, 0.8) } else { (TH_HIGH, 0.9) };
                if b1 <= th && (b1 as f32) < ratio * b2 as f32 && best[bi as usize].is_none_or(|e| b1 < e.0) {
                    best[bi as usize] = Some((b1, pid));
                }
            }
            let obs: Vec<(usize, u32)> = best.iter().enumerate().filter_map(|(j, b)| b.map(|(_, pid)| (j, pid))).collect();
            if obs.len() < 10 {
                return 0;
            }
            let data: Vec<(V3, V2, f64)> = obs
                .iter()
                .map(|&(j, pid)| {
                    let s = self.cfg.extractor.scale.powi(frame.kps[j].level as i32) as f64;
                    (self.map.mps[pid as usize].pos, frame.xn[j], 1.0 / (s * s))
                })
                .collect();
            let (pose, inl) = optimize_pose(&frame.pose, &data, self.focal(), self.cfg.huber_px, 8);
            frame.pose = pose;
            frame.mp.iter_mut().for_each(|m| *m = None);
            let mut n = 0;
            for (k, &(j, pid)) in obs.iter().enumerate() {
                if inl[k] {
                    frame.mp[j] = Some(pid);
                    n += 1;
                }
            }
            if round == 1 || n < 10 {
                for pid in frame.mp.iter().flatten() {
                    self.map.mps[*pid as usize].found += 1;
                }
                return n;
            }
        }
        unreachable!()
    }

    fn need_keyframe(&mut self, tracked: usize) -> bool {
        self.frames_since_kf += 1;
        self.frames_since_kf >= 3 && (tracked < (self.ref_kf_tracked as f64 * 0.75) as usize || self.frames_since_kf > 20) && tracked > 40
    }

    // ---------------------------------------------------------------- mapping

    fn insert_keyframe(&mut self, frame: &Frame) {
        let k = self.map.kfs.len() as u32;
        self.map.kfs.push(KeyFrame {
            frame_id: frame.id,
            pose: frame.pose,
            kps: frame.kps.clone(),
            desc: frame.desc.clone(),
            xn: frame.xn.clone(),
            mp: frame.mp.clone(),
        });
        for (i, m) in frame.mp.iter().enumerate() {
            if let Some(pid) = m {
                self.map.mps[*pid as usize].obs.push((k, i as u32));
            }
        }
        let n0 = self.map.mps.len();
        self.triangulate_new(k as usize);
        let created = self.map.mps.len() - n0;
        let good0 = self.map.good_points().count();
        self.local_ba(k as usize, 3);
        let good1 = self.map.good_points().count();
        self.cull_points(k);
        if std::env::var_os("SLAM_DEBUG").is_some() {
            eprintln!(
                "  KF {k}: tracked {} created {created}, BA removed {}, culled {}, total good {}",
                frame.mp.iter().flatten().count(),
                good0 - good1,
                good1 - self.map.good_points().count(),
                self.map.good_points().count()
            );
        }
        self.frames_since_kf = 0;
        self.ref_kf_tracked = self.map.kfs[k as usize].n_tracked(&self.map);
    }

    fn triangulate_new(&mut self, k: usize) {
        let f = self.focal();
        let tk = self.map.kfs[k].pose;
        // median scene depth seen from this keyframe
        let mut depths: Vec<f64> = self.map.kfs[k]
            .mp
            .iter()
            .flatten()
            .filter_map(|&pid| project(&tk, &self.map.mps[pid as usize].pos).map(|(_, z)| z))
            .collect();
        if depths.is_empty() {
            return;
        }
        depths.sort_by(|a, b| a.total_cmp(b));
        let med_depth = depths[depths.len() / 2];
        // Pair with the most recent keyframes that give enough baseline (not just the last 3:
        // during rotations keyframes come in quick succession with almost no translation).
        let ck = self.map.kfs[k].center();
        let partners: Vec<usize> = (k.saturating_sub(12)..k)
            .rev()
            .filter(|&n| (self.map.kfs[n].center() - ck).norm() > 0.02 * med_depth)
            .take(3)
            .collect();
        for n in partners {
            let tn = self.map.kfs[n].pose;
            let tkn = tk * tn.inverse();
            let base = tkn.translation.vector.norm();
            let e = {
                let t = tkn.translation.vector;
                let tx = nalgebra::Matrix3::new(0.0, -t.z, t.y, t.z, 0.0, -t.x, -t.y, t.x, 0.0);
                tx * tkn.rotation.to_rotation_matrix().matrix()
            };
            let free_n: Vec<usize> = (0..self.map.kfs[n].mp.len()).filter(|&j| self.map.kfs[n].mp[j].is_none()).collect();
            let mut taken_n = vec![false; self.map.kfs[n].mp.len()];
            let epi_th = (2.0 / f) * (2.0 / f);
            let mut why = [0usize; 6]; // desc-only, epi, ratio, tri, parallax, reproj
            for i in 0..self.map.kfs[k].mp.len() {
                if self.map.kfs[k].mp[i].is_some() {
                    continue;
                }
                let (di, xi) = (self.map.kfs[k].desc[i], self.map.kfs[k].xn[i]);
                let (mut b1, mut b2, mut bj) = (u32::MAX, u32::MAX, usize::MAX);
                for &j in &free_n {
                    if taken_n[j] {
                        continue;
                    }
                    let d = hamming(&di, &self.map.kfs[n].desc[j]);
                    if d >= TH_LOW || d >= b2 {
                        continue;
                    }
                    if sampson(&e, &self.map.kfs[n].xn[j], &xi) > epi_th {
                        continue;
                    }
                    if d < b1 {
                        b2 = b1;
                        b1 = d;
                        bj = j;
                    } else {
                        b2 = d;
                    }
                }
                if bj == usize::MAX {
                    why[1] += 1;
                    continue;
                }
                if (b1 as f32) >= 0.8 * b2 as f32 {
                    why[2] += 1;
                    continue;
                }
                let xj = self.map.kfs[n].xn[bj];
                let Some(x) = triangulate(&tn, &tk, &xj, &xi) else {
                    why[3] += 1;
                    continue;
                };
                if parallax(&tn, &tk, &x) < 1.0f64.to_radians() {
                    why[4] += 1;
                    continue;
                }
                let ok = |t: &Pose, z: &V2| project(t, &x).is_some_and(|(p, _)| ((p - z) * f).norm() < 3.0);
                if !ok(&tn, &xj) || !ok(&tk, &xi) {
                    why[5] += 1;
                    continue;
                }
                taken_n[bj] = true;
                self.map.add_point(x, di, vec![(n as u32, bj as u32), (k as u32, i as u32)], k as u32);
                why[0] += 1;
            }
            if std::env::var_os("SLAM_DEBUG").is_some() {
                eprintln!("    tri {k}<-{n}: base {base:.3} free_n {} | ok {} no-epi-match {} ratio {} tri {} parallax {} reproj {}", free_n.len(), why[0], why[1], why[2], why[3], why[4], why[5]);
            }
        }
    }

    /// Local bundle adjustment by alternation (structure-only, then motion-only), bounded cost.
    fn local_ba(&mut self, k: usize, iters: usize) {
        let f = self.focal();
        let first = k.saturating_sub(self.cfg.ba_window - 1);
        let mut pts: Vec<u32> = Vec::new();
        let stamp = u64::MAX - k as u64;
        for kk in first..=k {
            for &pid in self.map.kfs[kk].mp.iter().flatten() {
                let p = &mut self.map.mps[pid as usize];
                if !p.bad && p.stamp != stamp {
                    p.stamp = stamp;
                    pts.push(pid);
                }
            }
        }
        for it in 0..iters {
            for &pid in &pts {
                let p = &self.map.mps[pid as usize];
                if p.bad {
                    continue;
                }
                let obs: Vec<(Pose, V2)> = p.obs.iter().map(|&(kf, i)| (self.map.kfs[kf as usize].pose, self.map.kfs[kf as usize].xn[i as usize])).collect();
                let x = optimize_point(&p.pos, &obs, f, self.cfg.huber_px);
                self.map.mps[pid as usize].pos = x;
            }
            for kk in first.max(1)..=k {
                let kf = &self.map.kfs[kk];
                let data: Vec<(V3, V2, f64)> = kf
                    .mp
                    .iter()
                    .enumerate()
                    .filter_map(|(i, m)| m.map(|pid| (i, pid)))
                    .filter(|(_, pid)| !self.map.mps[*pid as usize].bad)
                    .map(|(i, pid)| {
                        let s = self.cfg.extractor.scale.powi(kf.kps[i].level as i32) as f64;
                        (self.map.mps[pid as usize].pos, kf.xn[i], 1.0 / (s * s))
                    })
                    .collect();
                if data.len() < 15 {
                    continue;
                }
                let (pose, _) = optimize_pose(&kf.pose, &data, f, self.cfg.huber_px, 4);
                self.map.kfs[kk].pose = pose;
            }
            if it + 1 == iters {
                // drop outlier observations
                for &pid in &pts {
                    if self.map.mps[pid as usize].bad {
                        continue;
                    }
                    let x = self.map.mps[pid as usize].pos;
                    let bad_obs: Vec<u32> = self.map.mps[pid as usize]
                        .obs
                        .iter()
                        .filter(|&&(kf, i)| {
                            let kf = &self.map.kfs[kf as usize];
                            !project(&kf.pose, &x).is_some_and(|(p, _)| ((p - kf.xn[i as usize]) * f).norm() < 4.0)
                        })
                        .map(|o| o.0)
                        .collect();
                    for kf in bad_obs {
                        if self.map.mps[pid as usize].bad {
                            break;
                        }
                        self.map.erase_obs(pid, kf);
                    }
                }
            }
        }
    }

    fn cull_points(&mut self, k: u32) {
        for pid in 0..self.map.mps.len() {
            let p = &self.map.mps[pid];
            if p.bad || p.first_kf + 3 < k {
                continue;
            }
            let ratio = p.found as f64 / p.visible.max(1) as f64;
            if (p.visible > 6 && ratio < 0.25) || (k >= p.first_kf + 2 && p.obs.len() < 2) {
                self.map.set_bad(pid as u32);
            }
        }
    }

    // ---------------------------------------------------------------- relocalization

    fn relocalize(&mut self, frame: &mut Frame) -> bool {
        let nk = self.map.kfs.len();
        for k in (nk.saturating_sub(40)..nk).rev() {
            let kf = &self.map.kfs[k];
            let mut data: Vec<(V3, V2, f64)> = Vec::new();
            let mut idx: Vec<(usize, u32)> = Vec::new();
            for (i, m) in kf.mp.iter().enumerate() {
                let Some(pid) = m else { continue };
                if self.map.mps[*pid as usize].bad {
                    continue;
                }
                let d0: &Descriptor = &kf.desc[i];
                let (mut b1, mut b2, mut bj) = (u32::MAX, u32::MAX, 0usize);
                for (j, d) in frame.desc.iter().enumerate() {
                    let h = hamming(d0, d);
                    if h < b1 {
                        b2 = b1;
                        b1 = h;
                        bj = j;
                    } else if h < b2 {
                        b2 = h;
                    }
                }
                if b1 < TH_LOW && (b1 as f32) < 0.75 * b2 as f32 {
                    data.push((self.map.mps[*pid as usize].pos, frame.xn[bj], 1.0));
                    idx.push((bj, *pid));
                }
            }
            if data.len() < 25 {
                continue;
            }
            let (pose, inl) = optimize_pose(&kf.pose, &data, self.focal(), self.cfg.huber_px, 10);
            let n = inl.iter().filter(|&&b| b).count();
            if n >= 25 {
                frame.pose = pose;
                return true;
            }
        }
        false
    }

    /// Camera centers of all keyframes (world frame).
    pub fn keyframe_centers(&self) -> Vec<V3> {
        self.map.kfs.iter().map(|k| k.center()).collect()
    }
}
