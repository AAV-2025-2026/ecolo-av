//! The design's step 2, the golden check: the nine recorded clouds that hold the Rust
//! voxels to the Python (`aav_voxels`' `python_vectors.txt`), each through the map and
//! out as the costmap's band at level 1 (0.25 m), against today's cubes (`voxels::cubes`,
//! the same 0.25 m and the same band over the same fitted road).
//!
//! | Check | Held to |
//! |---|---|
//! | the 0.25 m cells the two mark, all nine clouds together | 95 % the same (Jaccard) |
//! | one cloud in: insert, rays to 15 m, the band | printed, ms (`--nocapture`) |
//!
//! The two differ only at the band's edges: today's cubes test each point's height, the
//! map its voxel's mean.

#[path = "../../../../aav_voxels/crates/voxels/tests/vectors/mod.rs"]
mod vectors;

use std::collections::BTreeSet;
use std::time::Instant;

use voxel_map_core::{Band, Level, Vec3, VoxelMap};
use voxels::{cubes, usable, Point};

fn cell(p: Vec3) -> [i64; 3] {
    #[expect(clippy::cast_possible_truncation, reason = "metres to 0.25 m cells")]
    p.map(|v| (v / 0.25).floor() as i64)
}

#[test]
fn the_maps_band_marks_todays_cubes() {
    let (shape, clouds) = vectors::read(include_str!(
        "../../../../aav_voxels/crates/voxels/tests/python_vectors.txt"
    ));
    let level = Level::new(1).expect("level 1");
    let band = Band {
        min_height: shape.min_height,
        max_height: shape.max_height,
        range: shape.range_max,
    };
    let (mut same, mut either) = (0usize, 0usize);
    for (t, c) in clouds.iter().enumerate() {
        let base: Vec<Point> = c.lidar.iter().map(|p| c.mount.to_base(p)).collect();
        let today = cubes(&base, &shape);
        let start = Instant::now();
        let good: Vec<Vec3> = usable(&base, &shape)
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect();
        let lidar = c.mount.to_base(&Point::new(0.0, 0.0, 0.0));
        let mut map = VoxelMap::default();
        let now = u64::try_from(t).unwrap_or(0);
        map.insert_cloud(&good, [0.0; 3], now);
        map.cast([lidar.x, lidar.y, lidar.z], &good, level, 15.0, now);
        let road = today.road;
        let ours: BTreeSet<[i64; 3]> = map
            .band(level, |p| p, |x, y| road.height(x, y), band)
            .into_iter()
            .map(cell)
            .collect();
        let ms = start.elapsed().as_secs_f64() * 1e3;
        let theirs: BTreeSet<[i64; 3]> = today
            .obstacles
            .iter()
            .map(|p| cell([p.x, p.y, p.z]))
            .collect();
        let both = ours.intersection(&theirs).count();
        let any = ours.union(&theirs).count();
        println!(
            "{:<40} {:>5} points  map {:>4}  today {:>4}  same {:>4}  {ms:.2} ms",
            c.name,
            good.len(),
            ours.len(),
            theirs.len(),
            both
        );
        same += both;
        either += any;
    }
    #[expect(clippy::cast_precision_loss, reason = "a share")]
    let share = same as f64 / either.max(1) as f64;
    println!("the same: {:.1} %", share * 100.0);
    assert!(share >= 0.95, "only {:.1} % the same", share * 100.0);
}
