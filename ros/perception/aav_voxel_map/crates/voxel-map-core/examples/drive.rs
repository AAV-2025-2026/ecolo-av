//! A made-up drive through the live map: a 16-beam lidar's 28,800 points a cloud (ground,
//! walls each side, posts), the car on at 2 m/s, 10 clouds a second. Prints the ms a cloud
//! and what the map holds, to measure the design's budget without ROS:
//!
//! `cargo run --release -p voxel-map-core --example drive -- [seconds]`

use std::time::Instant;

use voxel_map_core::{Band, Level, LiveMap, LiveRules, Vec3};

/// One turn of a 16-beam roof lidar at `x` m along a 12 m wide street with posts.
fn turn(x: f64) -> Vec<Vec3> {
    let mut points = Vec::with_capacity(28_800);
    for beam in 0..16 {
        let pitch = (-15.0 + 2.0 * f64::from(beam)).to_radians();
        for step in 0..1800 {
            let yaw = f64::from(step) * std::f64::consts::TAU / 1800.0;
            let (dx, dy, dz) = (
                pitch.cos() * yaw.cos(),
                pitch.cos() * yaw.sin(),
                pitch.sin(),
            );
            // The nearest of: the ground (z 0), a wall at y = +-6, a post every 10 m at y 3.
            let mut best = f64::INFINITY;
            if dz < 0.0 {
                best = best.min(-1.8 / dz);
            }
            if dy.abs() > 1e-6 {
                let t = (6.0 * dy.signum()) / dy;
                if 1.8 + t * dz < 3.0 {
                    best = best.min(t);
                }
            }
            if best.is_finite() && best < 60.0 {
                points.push([x + best * dx, best * dy, 1.8 + best * dz]);
            }
        }
    }
    // Posts: 0.2 m across, every 10 m, 3 m to the left.
    let first = (x / 10.0).floor() * 10.0;
    for k in -3..6 {
        let px = first + f64::from(k) * 10.0;
        for i in 0..40 {
            points.push([px, 3.0, 0.3 + f64::from(i) * 0.04]);
        }
    }
    points
}

fn main() {
    let seconds: u32 = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(60);
    let mut live = LiveMap::new(LiveRules::default());
    let band = Band {
        min_height: 0.3,
        max_height: 2.2,
        range: 30.0,
    };
    let (mut total, mut worst) = (0.0f64, 0.0f64);
    let clouds = seconds * 10;
    let mut cubes = 0;
    for i in 0..clouds {
        let t = f64::from(i) * 0.1;
        let x = 2.0 * t;
        let points = turn(x);
        let start = Instant::now();
        live.add(&points, [x, 0.0, 0.0], [x + 0.9, 0.0, 1.8], t);
        cubes = live
            .cubes(|p| [p[0] - x, p[1], p[2]], |_, _| 0.0, band)
            .len();
        let ms = start.elapsed().as_secs_f64() * 1e3;
        total += ms;
        worst = worst.max(ms);
    }
    println!(
        "{clouds} clouds: {:.2} ms a cloud, worst {worst:.2}; {cubes} cubes; {} blocks",
        total / f64::from(clouds),
        live.map.block_count()
    );
    for level in Level::all() {
        println!("  {level}: {} voxels", live.map.voxels(level).len());
    }
}
