//! Rays: what the lidar saw through. One ray per voxel a cloud hit (not per point), walked
//! voxel by voxel (Amanatides and Woo's traversal); each voxel it passes that already holds
//! something gets a miss. No record is made for air (the design's Q4).

use std::collections::BTreeSet;

use crate::grid::{Level, VoxelKey};
use crate::map::VoxelMap;
use crate::Vec3;

impl VoxelMap {
    /// Cast a ray from `origin` (the lidar, in the map's frame) to each voxel at `level`
    /// that holds one of `points`, out to `reach` m. A voxel the ray passes gets a miss, at
    /// `level` and each level above ([`VoxelMap::miss`]), unless a cloud hit it at `now`
    /// (this cloud: a grazing ray must not wear away the road it lands on). The ray stops
    /// one voxel short of its end. Returns the rays cast.
    pub fn cast(
        &mut self,
        origin: Vec3,
        points: &[Vec3],
        level: Level,
        reach: f64,
        now: u64,
    ) -> usize {
        let ends: BTreeSet<VoxelKey> = points
            .iter()
            .filter(|p| distance(**p, origin) <= reach)
            .filter_map(|p| self.grid.voxel_at(*p, level))
            .collect();
        let mut passed: Vec<VoxelKey> = Vec::new();
        for end in &ends {
            passed.clear();
            walk(self, origin, *end, &mut passed);
            for key in &passed {
                if self.stats(*key).is_some_and(|s| s.last_seen != now) {
                    self.miss(self.grid.centre(*key), level);
                }
            }
        }
        ends.len()
    }
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// The voxels from `origin`'s to `end`'s, `end` not included, in order.
fn walk(map: &VoxelMap, origin: Vec3, end: VoxelKey, out: &mut Vec<VoxelKey>) {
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
    let limit: i64 = (0..3)
        .map(|a| i64::from(end.at[a]).abs_diff(i64::from(at[a])))
        .sum::<u64>()
        .try_into()
        .unwrap_or(i64::MAX);
    for _ in 0..limit {
        if at == end.at {
            return;
        }
        out.push(VoxelKey {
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
