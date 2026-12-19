//! A made-up drive through the live map: a 16-beam lidar's 28,800 points a cloud (ground,
//! walls each side, posts), the car on at 2 m/s, 10 clouds a second. Prints the ms a cloud
//! and what the map holds, and the heap it takes (every allocation counted), to measure
//! the design's budget without ROS:
//!
//! `cargo run --release -p voxel-map-core --example drive -- [seconds]`

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

use voxel_map_core::{Band, Level, LiveMap, LiveRules, Vec3};

/// The system's allocator, counting the bytes held.
struct Counting;

/// Bytes held now.
static HELD: AtomicUsize = AtomicUsize::new(0);

// SAFETY: every call is passed straight to the system's allocator; only counts are added.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        HELD.fetch_add(layout.size(), Ordering::Relaxed);
        // SAFETY: the caller's layout, as GlobalAlloc::alloc asks.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        HELD.fetch_sub(layout.size(), Ordering::Relaxed);
        // SAFETY: allocated by `alloc` above with this layout.
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static COUNTING: Counting = Counting;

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
    let (base, mut most) = (HELD.load(Ordering::Relaxed), 0usize);
    for i in 0..clouds {
        let t = f64::from(i) * 0.1;
        let x = 2.0 * t;
        let points = turn(x);
        let start = Instant::now();
        live.add(&points, [x, 0.0, 0.0], [x + 0.9, 0.0, 1.8], t);
        cubes = live
            .cubes(|p| [p[0] - x, p[1], p[2]], |_, _| 0.0, band)
            .count();
        let ms = start.elapsed().as_secs_f64() * 1e3;
        total += ms;
        worst = worst.max(ms);
        drop(points);
        most = most.max(HELD.load(Ordering::Relaxed).saturating_sub(base));
    }
    println!(
        "{clouds} clouds: {:.2} ms a cloud, worst {worst:.2}; {cubes} cubes; {} blocks",
        total / f64::from(clouds),
        live.map.block_count()
    );
    let mb = |b: usize| b as f64 / 1e6;
    println!(
        "heap: {:.1} MB at the end, {:.1} MB at most (the map, after each cloud)",
        mb(HELD.load(Ordering::Relaxed).saturating_sub(base)),
        mb(most)
    );
    for level in Level::all() {
        println!("  {level}: {} voxels", live.map.voxels(level).len());
    }
}
