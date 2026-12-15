//! The map: hashed blocks; a cloud in by ring, its sums carried up to the coarse levels.

use std::collections::{BTreeMap, HashMap};

use crate::grid::{BlockKey, Grid, Level, VoxelKey};
use crate::hash::Fx;
use crate::stats::Stats;
use crate::Vec3;

/// A block's voxels that hold something: index (x + 8 y + 64 z) to sums. Most of a block
/// is air, so it is sparse; sorted, so a block reads the same every time.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Block {
    /// Index to sums.
    pub voxels: BTreeMap<u16, Stats>,
}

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
const TOP_RING: Level = match Level::new(2) {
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
}

impl VoxelMap {
    /// An empty map on `grid`.
    #[must_use]
    pub fn new(grid: Grid, rings: Rings) -> Self {
        VoxelMap {
            grid,
            rings,
            blocks: HashMap::default(),
        }
    }

    /// One cloud, `points` in the map's frame, the car at `car`, at `now` ms.
    ///
    /// Each point goes into its ring's level and every level up to 2; then this cloud's
    /// level-2 sums are carried up to levels 3-6, each child's moved to its parent's centre.
    /// A voxel counts one hit per cloud at the ring levels; a parent's hits are its
    /// children's summed. Points past the rings, or not finite, are skipped. Returns how
    /// many points went in.
    pub fn insert_cloud(&mut self, points: &[Vec3], car: Vec3, now: u64) -> usize {
        // This cloud's own sums, by voxel, at the ring levels.
        // A hash, not a tree (a third of a cloud's time): each key's sum takes its points
        // in the cloud's order, and the coarse levels below are summed in key order, so a
        // cloud still gives the same bits every time.
        let mut fresh: HashMap<VoxelKey, Stats, Fx> = HashMap::default();
        let mut used = 0;
        for &p in points {
            let distance =
                ((p[0] - car[0]).powi(2) + (p[1] - car[1]).powi(2) + (p[2] - car[2]).powi(2))
                    .sqrt();
            let Some(finest) = self.rings.finest(distance) else {
                continue;
            };
            let mut went = false;
            for level in Level::all().filter(|l| *l >= finest && *l <= TOP_RING) {
                let Some(key) = self.grid.voxel_at(p, level) else {
                    continue;
                };
                let centre = self.grid.centre(key);
                fresh.entry(key).or_default().add_point(p, centre);
                went = true;
            }
            used += usize::from(went);
        }
        let mut carried: BTreeMap<VoxelKey, Stats> = BTreeMap::new();
        for (key, mut stats) in fresh {
            stats.hits = 1;
            stats.last_seen = now;
            self.add(key, &stats);
            if key.level == TOP_RING {
                carried.insert(key, stats);
            }
        }
        // Up: each level's change from the one below, this cloud's only.
        while carried
            .keys()
            .next()
            .is_some_and(|k| k.level.parent().is_some())
        {
            let mut up: BTreeMap<VoxelKey, Stats> = BTreeMap::new();
            for (child, stats) in carried {
                if let Some(parent) = child.parent() {
                    let moved = stats.shifted(self.offset(child, parent));
                    up.entry(parent).or_default().merge(&moved);
                }
            }
            for (key, stats) in &up {
                self.add(*key, stats);
            }
            carried = up;
        }
        used
    }

    /// A ray passed through `p`: one miss at `level` and each level above, where a voxel
    /// already holds something (no record is made for air: the design's Q4).
    pub fn miss(&mut self, p: Vec3, level: Level) {
        let mut key = self.grid.voxel_at(p, level);
        while let Some(k) = key {
            let (block, index) = k.split();
            if let Some(stats) = self
                .blocks
                .get_mut(&block)
                .and_then(|b| b.voxels.get_mut(&index))
            {
                stats.add_miss(k.level <= TOP_RING);
            }
            key = k.parent();
        }
    }

    /// The sums at `key`, if anything is there.
    #[must_use]
    pub fn stats(&self, key: VoxelKey) -> Option<&Stats> {
        let (block, index) = key.split();
        self.blocks.get(&block)?.voxels.get(&index)
    }

    /// Every voxel holding something at `level`, in no set order: cheaper than
    /// [`VoxelMap::voxels`] when the order doesn't matter.
    pub fn each(&self, level: Level) -> impl Iterator<Item = (VoxelKey, &Stats)> + '_ {
        self.blocks
            .iter()
            .filter(move |(b, _)| b.level == level)
            .flat_map(|(b, block)| {
                block
                    .voxels
                    .iter()
                    .map(move |(&i, s)| (VoxelKey::join(*b, i), s))
            })
    }

    /// Whether a block is held.
    pub(crate) fn has_block(&self, key: BlockKey) -> bool {
        self.blocks.contains_key(&key)
    }

    /// Every voxel holding something at `level`, in key order.
    #[must_use]
    pub fn voxels(&self, level: Level) -> Vec<(VoxelKey, Stats)> {
        let mut out: Vec<(VoxelKey, Stats)> = self
            .blocks
            .iter()
            .filter(|(b, _)| b.level == level)
            .flat_map(|(b, block)| {
                block
                    .voxels
                    .iter()
                    .map(move |(&i, s)| (VoxelKey::join(*b, i), *s))
            })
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
            block.voxels.retain(|_, s| s.last_seen >= forget_before);
            !block.voxels.is_empty()
        });
        before - self.blocks.len()
    }

    /// Halve every count and sum at every level (the live map's decay; never a place
    /// map's): `n`, `s` and `ss` scale together, so means and covariances stay.
    pub fn halve(&mut self) {
        for block in self.blocks.values_mut() {
            block.voxels.values_mut().for_each(Stats::halve);
            block.voxels.retain(|_, s| s.n > 0);
        }
        self.blocks.retain(|_, b| !b.voxels.is_empty());
    }

    /// Add `stats` (about `key`'s centre) into the map.
    /// At the ring levels the counts stay inside OctoMap's clamp ([`Stats::clamp_counts`]).
    fn add(&mut self, key: VoxelKey, stats: &Stats) {
        let (block, index) = key.split();
        let held = self
            .blocks
            .entry(block)
            .or_default()
            .voxels
            .entry(index)
            .or_default();
        held.merge(stats);
        if key.level <= TOP_RING {
            held.clamp_counts();
        }
    }

    /// m: from `parent`'s centre to `child`'s.
    fn offset(&self, child: VoxelKey, parent: VoxelKey) -> Vec3 {
        let (c, p) = (self.grid.centre(child), self.grid.centre(parent));
        [c[0] - p[0], c[1] - p[1], c[2] - p[2]]
    }
}
