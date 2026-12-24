//! `cargo bench -p stands-core merge`: one scan's merge, and its far cast, timed.
//!
//! The design's budget: under 10 ms a scan, on the Orin. A plain loop (no benchmark
//! crate): the median of 50 runs after 5 to warm up. The real scan is a VLP-16's 28,800
//! points on a ring of walls 2-12 m away; the far points are cast in a test scene (the
//! campus is not in git): a street of 40 boxes, as many rays as the roof lidar.

use std::time::{Duration, Instant};

use sim_core::lidar::LidarSpec;
use sim_core::math::{Pose, Rot3, Vec3};
use sim_core::noise::Noise;
use sim_core::scene::{Mesh, Scene};
use stands_core::merge::{cast_far, merge, CutBox, Far, Point, Rules};

fn median(mut runs: Vec<Duration>) -> Duration {
    runs.sort();
    runs[runs.len() / 2]
}

fn time(name: &str, filter: &str, mut f: impl FnMut()) {
    if !name.contains(filter) {
        return;
    }
    for _ in 0..5 {
        f();
    }
    let runs = (0..50)
        .map(|_| {
            let t = Instant::now();
            f();
            t.elapsed()
        })
        .collect();
    let m = median(runs);
    println!(
        "{name}: {:.3} ms a scan (median of 50)",
        m.as_secs_f64() * 1e3
    );
}

fn real_scan() -> Vec<Point> {
    (0..16u16)
        .flat_map(|ring| {
            (0..1800).map(move |step| {
                let a = step as f32 * std::f32::consts::TAU / 1800.0;
                let r = 2.0 + 10.0 * ((step % 97) as f32 / 97.0);
                Point {
                    x: r * a.cos(),
                    y: r * a.sin(),
                    z: -1.5 + f32::from(ring) * 0.1,
                    intensity: 10.0,
                    ring,
                }
            })
        })
        .collect()
}

fn street() -> Scene {
    // Fixed shapes, in the bounding volume tree, as the campus's are.
    let mut triangles = Mesh::plane(400.0, 400.0).triangles;
    let block = Mesh::cuboid(Vec3::new(8.0, 8.0, 10.0));
    for i in 0..20 {
        for side in [-1.0, 1.0] {
            let at = Vec3::new(-100.0 + 10.0 * f64::from(i), side * 12.0, 5.0);
            triangles.extend(block.transformed(&Pose::new(at, Rot3::IDENTITY)).triangles);
        }
    }
    Scene::new(triangles)
}

fn main() {
    // cargo bench passes "--bench" and the filter (here: merge).
    let filter = std::env::args()
        .skip(1)
        .find(|a| !a.starts_with("--"))
        .unwrap_or_default();
    let real = real_scan();
    let rules = Rules::new(
        4.0,
        0.05,
        CutBox::from_flat(&[-3.0, 2.0, -2.0, 3.0, 2.5, 2.0]).expect("a box"),
    )
    .expect("rules");
    let scene = street();
    let lidar = Pose::from_xyz_rpy([0.0, 0.0, 1.5], [0.0; 3]);
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    let mut noise = Noise::new(7);
    let far = cast_far(&LidarSpec::ROOF, &scene, &lidar, &mut noise, threads);
    println!(
        "real points {}, far points cast {}, {threads} threads",
        real.len(),
        far.len()
    );
    time("merge: near/far split", &filter, || {
        let m = merge(
            &real,
            Far::Cast {
                gap: 0.01,
                points: &far,
            },
            &rules,
        );
        std::hint::black_box(m);
    });
    time(
        "merge with cast: the far cast then the split",
        &filter,
        || {
            let far = cast_far(&LidarSpec::ROOF, &scene, &lidar, &mut noise, threads);
            let m = merge(
                &real,
                Far::Cast {
                    gap: 0.01,
                    points: &far,
                },
                &rules,
            );
            std::hint::black_box(m);
        },
    );
}
