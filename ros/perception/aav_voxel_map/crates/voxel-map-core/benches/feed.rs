//! One lidar cloud through the live map, as the node does it (0.7, P4):
//! `cargo bench -p voxel-map-core`.
//!
//! `examples/drive.rs`'s street (a 16-beam roof lidar, 28,800 points a cloud: the ground,
//! walls 6 m each side, a post every 10 m), fed through `Feed` as `voxel_map` feeds it:
//! the road fitted, the points into the map, the rays, the costmap's cubes out. The map is
//! warmed by 5 s of driving first, and the car drives on: each cloud a new one, 0.2 m on.

use std::hint::black_box;

use criterion::{criterion_group, criterion_main, BatchSize, Criterion};
use voxel_map_core::{Feed, LiveRules};
use voxels::{CubeShape, Mount, Point, Pose2};

/// The lidar: 0.9 m ahead of `base_link`, 1.8 m up, level.
const LIDAR: [f64; 3] = [0.9, 0.0, 1.8];

/// One turn of the lidar, in its own frame, with the car at `x` m along the street.
fn turn(x: f64) -> Vec<Point> {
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
            let mut best = f64::INFINITY;
            if dz < 0.0 {
                best = best.min(-LIDAR[2] / dz);
            }
            if dy.abs() > 1e-6 {
                let t = (6.0 * dy.signum()) / dy;
                if LIDAR[2] + t * dz < 3.0 {
                    best = best.min(t);
                }
            }
            if best.is_finite() && best < 60.0 {
                points.push(Point::new(best * dx, best * dy, best * dz));
            }
        }
    }
    let lidar_x = x + LIDAR[0];
    let first = (lidar_x / 10.0).floor() * 10.0;
    for k in -3..6 {
        let px = first + f64::from(k) * 10.0 - lidar_x;
        for i in 0..40 {
            points.push(Point::new(px, 3.0, 0.3 + f64::from(i) * 0.04 - LIDAR[2]));
        }
    }
    points
}

fn feed(c: &mut Criterion) {
    let mount = Mount::new(LIDAR, [0.0, 0.0, 0.0]);
    let mut feed = Feed::new(CubeShape::default(), mount, LiveRules::default());
    let at = |i: u32| {
        let t = f64::from(i) * 0.1;
        (
            Pose2 {
                x: 2.0 * t,
                y: 0.0,
                yaw: 0.0,
            },
            t,
        )
    };
    for i in 0..50 {
        let (pose, t) = at(i);
        feed.add(&turn(pose.x), pose, t);
    }
    // The car drives on, a new cloud each time; making the cloud is not timed.
    let mut i = 50;
    c.bench_function("voxel map, one cloud (28,800 points), street", |b| {
        b.iter_batched(
            || {
                i += 1;
                let (pose, t) = at(i);
                (turn(pose.x), pose, t)
            },
            |(points, pose, t)| {
                black_box(feed.add(&points, pose, t));
                black_box(feed.cubes().len())
            },
            BatchSize::LargeInput,
        )
    });
}

criterion_group!(benches, feed);
criterion_main!(benches);
