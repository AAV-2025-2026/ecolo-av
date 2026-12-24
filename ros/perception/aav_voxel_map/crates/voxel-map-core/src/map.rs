//! The map: hashed blocks; a cloud in by ring, its sums carried up to the coarse levels.

use std::collections::HashMap;

use crate::block::Block;
use crate::fresh::Fresh;
use crate::grid::{BlockKey, Grid, Level, VoxelKey, LEVELS};
use crate::hash::Fx;
use crate::rays::RayScratch;
use crate::stats::Stats;
use crate::Vec3;

/// m from `base_link`: a point this near goes into level 0, then 1, then 2; past the
/// last, not at all.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rings {
    /// m: levels 0, 1 and 2's reach.
    pub reach: [f64; 3],
}

impl Default for Rings {
    /// The design's 12, 32 and 64 m.
    fn default() -> Self {
        Rings {
            reach: [12.0, 32.0, 64.0],
        }
    }
}

impl Rings {
    /// Every point into `level` (0 to 2), however far: a place map's bake.
    #[must_use]
    pub fn only(level: Level) -> Rings {
        let n = usize::from(level.number());
        let mut reach = [-1.0; 3];
        for (i, r) in reach.iter_mut().enumerate() {
            if i >= n {
                *r = f64::INFINITY;
            }
        }
        Rings { reach }
    }

    /// The finest level a point `distance` m from the car goes into, or `None` past them.
    #[must_use]
    pub fn finest(&self, distance: f64) -> Option<Level> {
        let n = self.reach.iter().position(|&r| distance <= r)?;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "a position in a 3-element array"
        )]
        Level::new(n as u8)
    }
}

/// The last ring level: 3 and up are reached only by carrying sums up.
pub(crate) const TOP_RING: Level = match Level::new(2) {
    Some(level) => level,
    None => Level::FINEST,
};

/// The one voxel map: hashed blocks at seven levels.
///
/// Levels 2 to 6 always hold the sums of every point that went in (less what decay
/// halved): each cloud's own sums are added to every level above ([`VoxelMap::insert_cloud`]),
/// never recomputed from the children, so a fine block dropped near the car
/// ([`VoxelMap::forget`]) loses nothing above it, and nothing is counted twice.
#[derive(Debug, Clone, Default)]
pub struct VoxelMap {
    /// Where the grid starts.
    pub grid: Grid,
    /// Which level a point goes into, by its distance.
    pub rings: Rings,
    blocks: HashMap<BlockKey, Block, Fx>,
    /// Each level's fresh sums for the cloud going in; kept, so no cloud allocates them.
    fresh: Vec<Fresh>,
    /// The rays' buffers, kept the same way.
    pub(crate) rays: RayScratch,
}

impl VoxelMap {
    /// An empty map on `grid`.
    #[must_use]
    pub fn new(grid: Grid, rings: Rings) -> Self {
        VoxelMap {
            grid,
            rings,
            blocks: HashMap::default(),
            fresh: Vec::new(),
            rays: RayScratch::default(),
        }
    }

    /// One cloud, `points` in the map's frame, the car at `car`, at `now` ms.
    ///
    /// Each point counts in its ring's level and every level up to 2, and this cloud's
    /// level-2 sums in levels 3-6: each level's sums carried up, each child's moved to its
    /// parent's centre.
    /// A voxel counts one hit per cloud at the ring levels; a parent's hits are its
    /// children's summed. Points past the rings, or not finite, are skipped. Returns how
    /// many points went in.
    pub fn insert_cloud(&mut self, points: &[Vec3], car: Vec3, now: u64) -> usize {
        // This cloud's own sums, by voxel: each point into its ring's level only, then
        // every level's carried up into the next (the parallel-axis rule: the same sums as
        // each point added at every level, a third of the work near the car). Each key's
        // sum takes its points (or children) in the order they came, so a cloud still
        // gives the same bits every time.
        let mut fresh = std::mem::take(&mut self.fresh);
        fresh.resize_with(usize::from(LEVELS), Fresh::default);
        for level in &mut fresh {
            level.clear();
        }
        let mut used = 0;
        for &p in points {
            let distance =
                ((p[0] - car[0]).powi(2) + (p[1] - car[1]).powi(2) + (p[2] - car[2]).powi(2))
                    .sqrt();
            let Some(finest) = self.rings.finest(distance) else {
                continue;
            };
            let Some(key) = self.grid.voxel_at(p, finest) else {
                continue;
            };
            let centre = self.grid.centre(key);
            fresh[usize::from(finest.number())]
                .at(key)
                .add_point(p, centre);
            used += 1;
        }
        for level in Level::all() {
            let n = usize::from(level.number());
            if level <= TOP_RING {
                // One hit a cloud, at the ring levels.
                for stats in fresh[n].sums_mut() {
                    stats.hits = 1;
                    stats.last_seen = now;
                }
            }
            if n + 1 < fresh.len() {
                // Up: the next level's change is this one's, each child moved to its
                // parent's centre.
                let (low, high) = fresh.split_at_mut(n + 1);
                for (key, voxels) in low[n].blocks() {
                    for (index, stats) in voxels {
                        let child = VoxelKey::join(key, *index);
                        if let Some(parent) = child.parent() {
                            let moved = stats.shifted(self.offset(child, parent));
                            high[0].at(parent).merge(&moved);
                        }
                    }
                }
            }
            for (key, voxels) in fresh[n].blocks() {
                let held = self.blocks.entry(key).or_default();
                for (index, stats) in voxels {
                    let sums = held.entry(*index);
                    sums.merge(stats);
                    if level <= TOP_RING {
                        sums.clamp_counts();
                    }
                }
            }
        }
        self.fresh = fresh;
        used
    }

    /// A ray passed through `p`: one miss at `level` and each level above, where a voxel
    /// already holds something (no record is made for air: the design's Q4).
    pub fn miss(&mut self, p: Vec3, level: Level) {
        let mut key = self.grid.voxel_at(p, level);
        while let Some(k) = key {
            let (block, index) = k.split();
            if let Some(stats) = self.blocks.get_mut(&block).and_then(|b| b.get_mut(index)) {
                stats.add_miss(k.level <= TOP_RING);
            }
            key = k.parent();
        }
    }

    /// The sums at `key`, if anything is there.
    #[must_use]
    pub fn stats(&self, key: VoxelKey) -> Option<&Stats> {
        let (block, index) = key.split();
        self.blocks.get(&block)?.get(index)
    }

    /// Every voxel holding something at `level`, in no set order: cheaper than
    /// [`VoxelMap::voxels`] when the order doesn't matter.
    pub fn each(&self, level: Level) -> impl Iterator<Item = (VoxelKey, &Stats)> + '_ {
        self.blocks
            .iter()
            .filter(move |(b, _)| b.level == level)
            .flat_map(|(b, block)| block.iter().map(move |(i, s)| (VoxelKey::join(*b, i), s)))
    }

    /// The block at `key` to change, if held.
    pub(crate) fn block_mut(&mut self, key: BlockKey) -> Option<&mut Block> {
        self.blocks.get_mut(&key)
    }

    /// The block at `key`, if held.
    pub(crate) fn block(&self, key: BlockKey) -> Option<&Block> {
        self.blocks.get(&key)
    }

    /// Every voxel holding something at `level`, in key order.
    #[must_use]
    pub fn voxels(&self, level: Level) -> Vec<(VoxelKey, Stats)> {
        let mut out: Vec<(VoxelKey, Stats)> = self
            .blocks
            .iter()
            .filter(|(b, _)| b.level == level)
            .flat_map(|(b, block)| block.iter().map(move |(i, s)| (VoxelKey::join(*b, i), *s)))
            .collect();
        out.sort_by_key(|(k, _)| *k);
        out
    }

    /// Blocks held, at every level.
    #[must_use]
    pub fn block_count(&self) -> usize {
        self.blocks.len()
    }

    /// Drop, at the ring levels, the blocks wholly outside their ring round `car` (x and y)
    /// and the voxels not hit since `forget_before` ms. The levels above keep their sums.
    /// Returns the blocks dropped.
    pub fn forget(&mut self, car: Vec3, forget_before: u64) -> usize {
        let before = self.blocks.len();
        let (grid, rings) = (self.grid, self.rings);
        self.blocks.retain(|key, block| {
            if key.level > TOP_RING {
                return true;
            }
            let reach = rings.reach[usize::from(key.level.number())];
            let edge = key.level.block();
            // The block's nearest point to the car, along x and along y.
            let gap = |axis: usize| {
                let lo = grid.origin[axis] + f64::from(key.at[axis]) * edge;
                (car[axis] - car[axis].clamp(lo, lo + edge)).abs()
            };
            if gap(0).hypot(gap(1)) > reach {
                return false;
            }
            block.retain(|s| s.last_seen >= forget_before);
            !block.is_empty()
        });
        before - self.blocks.len()
    }

    /// Halve every count and sum at every level (the live map's decay; never a place
    /// map's): `n`, `s` and `ss` scale together, so means and covariances stay.
    pub fn halve(&mut self) {
        for block in self.blocks.values_mut() {
            block.for_each_mut(Stats::halve);
            block.retain(|s| s.n > 0);
        }
        self.blocks.retain(|_, b| !b.is_empty());
    }

    /// Add `stats` (about `key`'s centre) to the voxel at `key`, made if new.
    pub(crate) fn merge(&mut self, key: VoxelKey, stats: &Stats) {
        let (block, index) = key.split();
        self.blocks
            .entry(block)
            .or_default()
            .entry(index)
            .merge(stats);
    }

    /// m: from `parent`'s centre to `child`'s.
    fn offset(&self, child: VoxelKey, parent: VoxelKey) -> Vec3 {
        let (c, p) = (self.grid.centre(child), self.grid.centre(parent));
        [c[0] - p[0], c[1] - p[1], c[2] - p[2]]
    }
}
