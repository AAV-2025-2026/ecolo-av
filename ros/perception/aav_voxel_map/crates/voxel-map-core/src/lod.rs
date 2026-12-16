//! The map to look at (the screens): fine near the car, coarse far away. Each ring of
//! distance shows its own level's occupied voxels, so near a 0.25 m cube is a desk's leg
//! and far an 2 m cube is a building's corner, at a few thousand cubes in all.

use crate::grid::Level;
use crate::map::VoxelMap;
use crate::stats::Stats;
use crate::Vec3;

/// m above the road: a voxel whose points' mean plus one spread (their standard deviation
/// in z) stays under this is the road itself, not a thing on it. The screens draw it
/// fainter (15 Dec: the 0.25 m carpet over a flat road).
pub const GROUND_TOP: f64 = 0.15;

/// One voxel the screens show.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LodVoxel {
    /// Its centre, in the map's frame (z: its height above the road).
    pub centre: Vec3,
    /// Its level: its size.
    pub level: Level,
    /// Its points lie flat on the road ([`GROUND_TOP`]).
    pub ground: bool,
}

/// Whether a voxel centred at `c` (z above the road) holds only the road: its points'
/// mean plus one spread under [`GROUND_TOP`]. A voxel with no points is not.
#[must_use]
pub fn lies_flat(stats: &Stats, c: Vec3) -> bool {
    let Some(mean) = stats.mean(c) else {
        return false;
    };
    let spread = stats.covariance().map_or(0.0, |cov| cov[5].max(0.0).sqrt());
    mean[2] + spread < GROUND_TOP
}

/// One ring: `level`'s voxels whose centre is less than `reach` m from the car (flat), and
/// at least the ring inside's reach.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LodRing {
    /// The level shown in this ring.
    pub level: Level,
    /// m from the car (x, y): its outer edge.
    pub reach: f64,
}

/// The screens' rings: 0.25 m to 8 m, 0.5 m to 16 m, 1 m to 32 m, 2 m to 64 m.
#[must_use]
pub fn screen_rings() -> Vec<LodRing> {
    [(1, 8.0), (2, 16.0), (3, 32.0), (4, 64.0)]
        .into_iter()
        .filter_map(|(n, reach)| Level::new(n).map(|level| LodRing { level, reach }))
        .collect()
}

impl VoxelMap {
    /// Each ring's occupied voxels round `car`, in the map's frame.
    pub fn lod<'a>(
        &'a self,
        car: Vec3,
        rings: &'a [LodRing],
    ) -> impl Iterator<Item = LodVoxel> + 'a {
        let mut inner = 0.0;
        rings.iter().flat_map(move |ring| {
            let (from, to) = (inner * inner, ring.reach * ring.reach);
            inner = ring.reach;
            self.each(ring.level)
                .filter(|(_, s)| s.occupied())
                .map(|(key, s)| (self.grid.centre(key), s))
                .filter(move |(c, _)| {
                    let d = (c[0] - car[0]).powi(2) + (c[1] - car[1]).powi(2);
                    d >= from && d < to
                })
                .map(move |(c, s)| LodVoxel {
                    centre: c,
                    level: ring.level,
                    ground: lies_flat(s, c),
                })
        })
    }
}
