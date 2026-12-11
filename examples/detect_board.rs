//! Dev tool: run checkerboard detection over a recording and report the hit rate.
use bumblebee::calib::detect::find_checkerboard;
use bumblebee::slam::features::Gray;
use rayon::prelude::*;

fn main() {
    let dir = std::env::args().nth(1).expect("dir");
    let step: usize = std::env::args().nth(2).map(|s| s.parse().unwrap()).unwrap_or(5);
    let mut files: Vec<_> = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|e| e == "jpg")).collect();
    files.sort();
    let files: Vec<_> = files.into_iter().step_by(step).collect();
    let t = std::time::Instant::now();
    let res: Vec<_> = files
        .par_iter()
        .map(|f| {
            let img = image::open(f).ok()?.to_rgb8();
            let g = Gray::from_rgb(img.as_raw(), img.width() as usize, img.height() as usize);
            find_checkerboard(&g, 9, 6).map(|d| (f.clone(), d))
        })
        .collect();
    let hits: Vec<_> = res.into_iter().flatten().collect();
    println!("{} / {} frames detected in {:.1}s", hits.len(), files.len(), t.elapsed().as_secs_f64());
    if let Some((f, d)) = hits.get(hits.len() / 2) {
        println!("sample {}: first corners {:?}", f.display(), &d.corners[..3]);
        let mut img = image::open(f).unwrap().to_rgb8();
        for (k, c) in d.corners.iter().enumerate() {
            let col = if k == 0 { [255, 0, 0] } else { [0, 255, 0] };
            for dy in -2i32..=2 {
                for dx in -2i32..=2 {
                    let (x, y) = (c.x as i32 + dx, c.y as i32 + dy);
                    if x >= 0 && y >= 0 && (x as u32) < img.width() && (y as u32) < img.height() {
                        img.put_pixel(x as u32, y as u32, image::Rgb(col));
                    }
                }
            }
        }
        img.save(std::env::args().nth(3).unwrap_or("detect.png".into())).unwrap();
    }
}
