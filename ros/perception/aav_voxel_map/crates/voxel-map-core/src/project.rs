//! What the costmap reads: the occupied voxels of one level standing in the obstacle band
//! above the road, moved into `base_link` (the design's 3.9, the costmap row).

use crate::grid::Level;
use crate::map::VoxelMap;
use crate::Vec3;

/// The band a cube must stand in, measured in `base_link`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    /// m above the road: lower (a kerb's height, 0.3 m).
    pub min_height: f64,
    /// m above the road: upper (the roof plus its margin).
    pub max_height: f64,
    /// m from `base_link`, flat: out to here.
    pub range: f64,
}

impl VoxelMap {
    /// Every occupied voxel at `level` whose mean, moved by `to_base` into `base_link`,
    /// stands between the band's heights above `road(x, y)` (the road's height there, in
    /// `base_link`) and within its range. One point a voxel: its mean, in `base_link`; in no
    /// set order. An iterator: the caller keeps them where it likes.
    pub fn band<'a>(
        &'a self,
        level: Level,
        to_base: impl Fn(Vec3) -> Vec3 + 'a,
        road: impl Fn(f64, f64) -> f64 + 'a,
        band: Band,
    ) -> impl Iterator<Item = Vec3> + 'a {
        let range_squared = band.range * band.range;
        self.each(level)
            .filter(|(_, s)| s.occupied())
            .filter_map(|(key, s)| s.mean(self.grid.centre(key)))
            .map(to_base)
            .filter(move |p| {
                let above = p[2] - road(p[0], p[1]);
                p[0] * p[0] + p[1] * p[1] <= range_squared
                    && above >= band.min_height
                    && above <= band.max_height
            })
    }
}
