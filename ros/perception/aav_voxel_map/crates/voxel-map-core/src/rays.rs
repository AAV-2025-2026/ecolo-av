//! Rays: what the lidar saw through. One ray per voxel a cloud hit (not per point), walked
//! voxel by voxel (Amanatides and Woo's traversal). Each voxel any ray of the cloud passes
//! that already holds something gets **one** miss, however many rays pass it (OctoMap's
//! way: a scan's free cells are a set). No record is made for air (the design's Q4).

use std::collections::{HashMap, HashSet};

use crate::grid::{BlockKey, Level, VoxelKey};
use crate::hash::Fx;
use crate::map::VoxelMap;
use crate::Vec3;

impl VoxelMap {
    /// Cast a ray from `origin` (the lidar, in the map's frame) to each voxel at `level`
    /// that holds one of `points`, out to `reach` m. Each voxel the rays pass gets a
    /// miss, at `level` and each level above ([`VoxelMap::miss`]), unless a cloud hit it
    /// at `now` (this cloud: a grazing ray must not wear away the road it lands on). A ray
    /// stops one voxel short of its end. Returns the rays cast.
    pub fn cast(
        &mut self,
        origin: Vec3,
        points: &[Vec3],
        level: Level,
        reach: f64,
        now: u64,
    ) -> usize {
        let ends: HashSet<VoxelKey, Fx> = points
            .iter()
            .filter(|p| distance(**p, origin) <= reach)
            .filter_map(|p| self.grid.voxel_at(*p, level))
            .collect();
        let mut passed: HashSet<VoxelKey, Fx> = HashSet::default();
        // Most steps stay in the block of the last: whether it is held, remembered.
        let mut held: HashMap<BlockKey, bool, Fx> = HashMap::default();
        for end in &ends {
            walk(self, origin, *end, |key| {
                let (block, _) = key.split();
                if *held.entry(block).or_insert_with(|| self.has_block(block)) {
                    passed.insert(key);
                }
            });
        }
        let mut passed: Vec<VoxelKey> = passed.into_iter().collect();
        // In key order: the coarse levels' misses then add up the same every time.
        passed.sort_unstable();
        for key in passed {
            if self.stats(key).is_some_and(|s| s.last_seen != now) {
                self.miss(self.grid.centre(key), level);
            }
        }
        ends.len()
    }
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Each voxel from `origin`'s to `end`'s, `end` not included, in order, to `visit`.
fn walk(map: &VoxelMap, origin: Vec3, end: VoxelKey, mut visit: impl FnMut(VoxelKey)) {
    let Some(start) = map.grid.voxel_at(origin, end.level) else {
        return;
    };
    let size = end.level.voxel();
    let target = map.grid.centre(end);
    let d = [
        target[0] - origin[0],
        target[1] - origin[1],
        target[2] - origin[2],
    ];
    let mut at = start.at;
    let mut step = [0i32; 3];
    let mut t_max = [f64::INFINITY; 3];
    let mut t_delta = [f64::INFINITY; 3];
    for axis in 0..3 {
        if d[axis] == 0.0 {
            continue;
        }
        step[axis] = if d[axis] > 0.0 { 1 } else { -1 };
        let lo = map.grid.origin[axis] + f64::from(at[axis]) * size;
        let boundary = if d[axis] > 0.0 { lo + size } else { lo };
        t_max[axis] = (boundary - origin[axis]) / d[axis];
        t_delta[axis] = size / d[axis].abs();
    }
    // The walk can't take more steps than the voxels between the two ends.
    let limit: u64 = (0..3)
        .map(|a| i64::from(end.at[a]).abs_diff(i64::from(at[a])))
        .sum();
    for _ in 0..limit {
        if at == end.at {
            return;
        }
        visit(VoxelKey {
            level: end.level,
            at,
        });
        let axis = (0..3)
            .min_by(|&a, &b| t_max[a].total_cmp(&t_max[b]))
            .unwrap_or(0);
        at[axis] += step[axis];
        t_max[axis] += t_delta[axis];
    }
}
