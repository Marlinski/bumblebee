//! Run the SLAM on a rendered sequence with known ground truth and report accuracy / timing.
//! cargo run --release --example slam_sim [n_frames]
use bumblebee::camera::Camera;
use bumblebee::sim3d::{camera_axes, render, World};
use bumblebee::slam::eval::ate_rmse;
use bumblebee::slam::tracker::{Slam, SlamConfig, State};
use nalgebra::{Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion, Vector3};

/// Ground-truth trajectory at time t (s): (position, yaw).
fn traj(t: f64) -> (Vector3<f64>, f64) {
    if std::env::var_os("TRAJ_ROT").is_some() {
        // sway for init, then rotate in place at 10 deg/s
        let y = if t < 4.0 { 0.25 * (t * std::f64::consts::PI / 2.0).sin() } else { 0.0 };
        let yaw = -0.6 + if t < 4.0 { 0.0 } else { (t - 4.0) * 10f64.to_radians() };
        return (Vector3::new(1.7, 2.0 + y, 1.1), yaw);
    }
    let c = Vector3::new(3.2, 2.0, 1.1);
    if t < 4.0 {
        // side sway in front of the loop start, facing +x
        let y = 0.25 * (t * std::f64::consts::PI / 2.0).sin();
        (Vector3::new(1.7, 2.0 + y, 1.1), -0.6) // same heading as the loop start
    } else {
        // loop around the table, radius 1.4 m, 30 s per lap, looking towards the center + offset
        let a = std::f64::consts::PI + (t - 4.0) * std::f64::consts::TAU / 30.0;
        let p = c + Vector3::new(a.cos() * 1.5, a.sin() * 1.4, 0.0);
        let to_c = c - p;
        (p, to_c.y.atan2(to_c.x) - 0.6)
    }
}

fn main() {
    let n: usize = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(500);
    let fps = 20.0;
    let world = World::living_room();
    let cam = Camera::sim_default();
    let mut mapper = bumblebee::scene::Mapper::new(Slam::new(cam, SlamConfig::default()));
    let mut rgb = vec![0u8; (cam.width * cam.height * 3) as usize];
    let (mut est, mut truth) = (Vec::new(), Vec::new());
    let mut rots: Vec<(usize, nalgebra::UnitQuaternion<f64>, nalgebra::UnitQuaternion<f64>)> = Vec::new();
    let mut times = Vec::new();
    let mut states = [0usize; 3];
    for i in 0..n {
        let t = i as f64 / fps;
        let (p, yaw) = traj(t);
        render(&world, &cam, &p, yaw, &mut rgb);
        // go through JPEG like the real video path
        let mut jpg = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpg, std::env::var("JQ").ok().and_then(|s| s.parse().ok()).unwrap_or(85)).encode(&rgb, cam.width, cam.height, image::ExtendedColorType::Rgb8).unwrap();
        let r = if std::env::var_os("RAW").is_some() {
            mapper.slam.process(&bumblebee::slam::features::Gray::from_rgb(&rgb, cam.width as usize, cam.height as usize))
        } else {
            mapper.feed(&jpg, t).unwrap()
        };
        let slam = &mapper.slam;
        times.push(r.ms);
        states[r.state as usize] += 1;
        if let Some(pose) = r.pose {
            est.push(pose.inverse().translation.vector);
            truth.push(p);
            // true camera orientation R_wc from the renderer's axes
            let (cx, cy, cz) = camera_axes(yaw, cam.tilt_deg);
            let rwc = Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[cx, cy, cz]));
            rots.push((i, UnitQuaternion::from_rotation_matrix(&rwc), pose.inverse().rotation));
        }
        if i % 50 == 0 || (std::env::var_os("V").is_some() && i > 95 && i < 160) {
            let err = r.pose.map(|p| format!("{:.2?}", p.inverse().translation.vector)).unwrap_or_default(); eprintln!("frame {i:4} t={t:5.1}s {:?} tracked={} kfs={} pts={} {:.1}ms kf={} est={err} truth={:.2?}", r.state, r.tracked, slam.map.kfs.len(), slam.map.good_points().count(), r.ms, r.new_kf, p);
        }
    }
    let _ = (camera_axes(0.0, 0.0), Matrix3::<f64>::identity(), Rotation3::<f64>::identity(), Isometry3::<f64>::identity(), Translation3::new(0.0, 0.0, 0.0), UnitQuaternion::<f64>::identity());
    if std::env::var_os("ROT").is_some() && !rots.is_empty() {
        // relative rotation error vs the first tracked frame
        let (_, t0, e0) = rots[0];
        for (i, t, e) in rots.iter().step_by(10) {
            let dt = t0.inverse() * t;
            let de = e0.inverse() * e;
            eprintln!("rot frame {i}: true {:.1} deg, est {:.1} deg, err {:.1} deg", dt.angle().to_degrees(), de.angle().to_degrees(), (dt.inverse() * de).angle().to_degrees());
        }
    }
    let slam = &mapper.slam;
    if let Ok(dir) = std::env::var("SCENE") {
        mapper.scene().save(std::path::Path::new(&dir), &mapper.images).unwrap();
        eprintln!("scene saved to {dir}");
    }
    times.sort_by(|a, b| a.total_cmp(b));
    println!(
        "frames {n}: init {} tracking {} lost {} | time median {:.1} ms, p95 {:.1} ms, max {:.1} ms",
        states[State::Init as usize], states[State::Tracking as usize], states[State::Lost as usize],
        times[n / 2], times[n * 95 / 100], times[n - 1]
    );
    println!("keyframes {}, map points {}", slam.map.kfs.len(), slam.map.good_points().count());
    match ate_rmse(&est, &truth) {
        Some((e, a)) => {
            // map quality: distance of points to the true surfaces, by number of observations
            for min_obs in [2usize, 3, 4] {
                let mut d: Vec<f64> = slam.map.good_points().filter(|p| p.obs.len() >= min_obs).map(|p| world.surface_distance(&a.apply(&p.pos))).collect();
                if d.is_empty() { continue; }
                d.sort_by(|x, y| x.total_cmp(y));
                let within = |t: f64| 100.0 * d.iter().filter(|&&x| x < t).count() as f64 / d.len() as f64;
                println!("points with >= {min_obs} obs: {:6} | median dist to surface {:.3} m | <5cm {:.0}% <15cm {:.0}%", d.len(), d[d.len() / 2], within(0.05), within(0.15));
            }
            if let Ok(path) = std::env::var("EXPORT") {
                // world-aligned map + trajectories as JSON for visualization
                let r = |v: f64| (v * 1000.0).round() / 1000.0;
                let pts: Vec<String> = slam.map.good_points().map(|p| { let q = a.apply(&p.pos); format!("[{},{},{}]", r(q.x), r(q.y), r(q.z)) }).collect();
                let tr: Vec<String> = truth.iter().step_by(3).map(|q| format!("[{},{},{}]", r(q.x), r(q.y), r(q.z))).collect();
                let es: Vec<String> = est.iter().step_by(3).map(|p| { let q = a.apply(p); format!("[{},{},{}]", r(q.x), r(q.y), r(q.z)) }).collect();
                let kfs: Vec<String> = slam.keyframe_centers().iter().map(|p| { let q = a.apply(p); format!("[{},{},{}]", r(q.x), r(q.y), r(q.z)) }).collect();
                std::fs::write(&path, format!("{{\"points\":[{}],\"truth\":[{}],\"est\":[{}],\"kfs\":[{}],\"ate\":{:.4}}}", pts.join(","), tr.join(","), es.join(","), kfs.join(","), e)).unwrap();
            }
            let path: f64 = truth.windows(2).map(|w| (w[1] - w[0]).norm()).sum();
            println!("ATE (sim3-aligned) = {:.3} m over {:.1} m of path ({:.1}%), scale {:.3}", e, path, 100.0 * e / path, a.s);
        }
        None => println!("not enough tracked frames for ATE"),
    }
}
