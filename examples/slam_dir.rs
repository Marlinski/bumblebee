//! Run the SLAM offline on a recording (frames.csv + images/) and report the trajectory.
//! cargo run --release --example slam_dir -- <dir> [camera.txt]
//! Writes <dir>/slam_traj.csv (index,t,state,x,y,z) and <dir>/slam_points.ply.
use bumblebee::camera::Camera;
use bumblebee::slam::features::Gray;
use bumblebee::slam::tracker::{Slam, SlamConfig};
use std::io::Write;
use std::path::Path;

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let dir = Path::new(args.get(1).map(|s| s.as_str()).unwrap_or("captures/tour"));
    let cam = Camera::load(Path::new(args.get(2).map(|s| s.as_str()).unwrap_or("cameras/broadream-foldable.txt")))?;
    let csv = std::fs::read_to_string(dir.join("frames.csv"))?;
    let mut slam = Slam::new(cam, SlamConfig::default());
    let mut out = std::fs::File::create(dir.join("slam_traj.csv"))?;
    writeln!(out, "index,t,state,x,y,z")?;
    let (mut times, mut states, mut traj) = (Vec::new(), [0usize; 3], Vec::new());
    for line in csv.lines().skip(1) {
        let f: Vec<&str> = line.split(',').collect();
        let (idx, t, file) = (f[0], f[1], f[7]);
        let img = image::open(dir.join(file))?.to_rgb8();
        let g = Gray::from_rgb(img.as_raw(), img.width() as usize, img.height() as usize);
        let r = slam.process(&g);
        times.push(r.ms);
        states[r.state as usize] += 1;
        let c = r.pose.map(|p| p.inverse().translation.vector);
        if let Some(c) = c {
            traj.push((idx.parse::<usize>()?, c));
            writeln!(out, "{idx},{t},{:?},{:.4},{:.4},{:.4}", r.state, c.x, c.y, c.z)?;
        } else {
            writeln!(out, "{idx},{t},{:?},,,", r.state)?;
        }
        if idx.parse::<usize>()? % 100 == 0 {
            eprintln!("frame {idx} t={t} {:?} tracked={} kfs={} pts={} {:.1}ms", r.state, r.tracked, slam.map.kfs.len(), slam.map.good_points().count(), r.ms);
        }
    }
    let n = times.len();
    times.sort_by(|a, b| a.total_cmp(b));
    println!("frames {n}: init {} tracking {} lost {} | median {:.1} ms p95 {:.1} ms", states[0], states[1], states[2], times[n / 2], times[n * 95 / 100]);
    println!("keyframes {}, map points {}", slam.map.kfs.len(), slam.map.good_points().count());
    if traj.len() > 2 {
        let path: f64 = traj.windows(2).map(|w| (w[1].1 - w[0].1).norm()).sum();
        let (a, b) = (traj[0], traj[traj.len() - 1]);
        println!(
            "tracked frames {}..{}; path length {:.2} (map units); start-end gap {:.3} = {:.1}% of path",
            a.0, b.0, path, (b.1 - a.1).norm(), 100.0 * (b.1 - a.1).norm() / path
        );
    }
    let mut ply = std::fs::File::create(dir.join("slam_points.ply"))?;
    let pts: Vec<_> = slam.map.good_points().collect();
    writeln!(ply, "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nend_header", pts.len())?;
    for p in pts {
        writeln!(ply, "{} {} {}", p.pos.x, p.pos.y, p.pos.z)?;
    }
    Ok(())
}
