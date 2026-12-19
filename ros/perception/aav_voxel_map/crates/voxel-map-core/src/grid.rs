//! Levels, the grid and the keys: where a point's voxel and block are.

use std::fmt;

use crate::Vec3;

/// Voxels along a block's edge, at every level.
pub const BLOCK: i32 = 8;

/// How many levels: 0 (0.125 m) to 6 (8 m, a 64 m block).
pub const LEVELS: u8 = 7;

/// m: level 0's voxel.
const FINEST: f64 = 0.125;

/// A level of detail, 0 (finest, 0.125 m) to 6 (8 m voxels, 64 m blocks).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Level(u8);

impl Level {
    /// The finest.
    pub const FINEST: Level = Level(0);
    /// The coarsest: its block is one RavenTiles chunk.
    pub const COARSEST: Level = Level(LEVELS - 1);

    /// Level `n`, or `None` past the coarsest.
    #[must_use]
    pub const fn new(n: u8) -> Option<Level> {
        if n < LEVELS {
            Some(Level(n))
        } else {
            None
        }
    }

    /// Its number, 0 to 6.
    #[must_use]
    pub const fn number(self) -> u8 {
        self.0
    }

    /// m: a voxel's edge.
    #[must_use]
    pub fn voxel(self) -> f64 {
        FINEST * f64::from(1u32 << self.0)
    }

    /// m: a block's edge.
    #[must_use]
    pub fn block(self) -> f64 {
        self.voxel() * f64::from(BLOCK)
    }

    /// The next coarser level, or `None` at the coarsest.
    #[must_use]
    pub const fn parent(self) -> Option<Level> {
        Level::new(self.0 + 1)
    }

    /// Every level, finest first.
    pub fn all() -> impl Iterator<Item = Level> {
        (0..LEVELS).map(Level)
    }
}

impl fmt::Display for Level {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "level {} ({} m)", self.0, self.voxel())
    }
}

/// Where the grid starts: map-chunks' origin (x, y; the campus's is (-900, -900)) and a
/// floor for z, so a 64 m block holds everything from `origin[2]` up.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grid {
    /// m.
    pub origin: Vec3,
}

impl Default for Grid {
    /// The campus's chunk grid; z from the map's zero (a multiple of NDT's 4 m cube, as x and y).
    fn default() -> Self {
        Grid {
            origin: [-900.0, -900.0, 0.0],
        }
    }
}

/// A voxel: its level and whole voxels from the grid's origin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct VoxelKey {
    /// Its level.
    pub level: Level,
    /// Voxels from the origin, along x, y, z.
    pub at: [i32; 3],
}

/// A block: its level and whole blocks from the grid's origin. Level 6's (x, y) is
/// RavenTiles' chunk (i, j) on the same origin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BlockKey {
    /// Its level.
    pub level: Level,
    /// Blocks from the origin, along x, y, z.
    pub at: [i32; 3],
}

impl Grid {
    /// The voxel holding `p` at `level`, or `None` if `p` isn't a finite point, or lies
    /// beyond what an `i32` of voxels reaches.
    #[must_use]
    pub fn voxel_at(&self, p: Vec3, level: Level) -> Option<VoxelKey> {
        let size = level.voxel();
        let mut at = [0i32; 3];
        for ((slot, value), origin) in at.iter_mut().zip(p).zip(self.origin) {
            let index = ((value - origin) / size).floor();
            if !index.is_finite() || index.abs() > f64::from(i32::MAX / 2) {
                return None;
            }
            #[expect(
                clippy::cast_possible_truncation,
                reason = "checked finite and within half of i32 just above"
            )]
            {
                *slot = index as i32;
            }
        }
        Some(VoxelKey { level, at })
    }

    /// m: the centre of `voxel`.
    #[must_use]
    pub fn centre(&self, voxel: VoxelKey) -> Vec3 {
        let size = voxel.level.voxel();
        let mut c = [0.0; 3];
        for ((slot, i), origin) in c.iter_mut().zip(voxel.at).zip(self.origin) {
            *slot = origin + (f64::from(i) + 0.5) * size;
        }
        c
    }
}

impl BlockKey {
    /// The block holding this block's parents (one level coarser), if there is a level
    /// above.
    #[must_use]
    pub fn parent(self) -> Option<BlockKey> {
        Some(BlockKey {
            level: self.level.parent()?,
            at: self.at.map(|i| i.div_euclid(2)),
        })
    }
}

impl VoxelKey {
    /// The block it is in, and its index there (0..512: x + 8 y + 64 z).
    #[must_use]
    pub fn split(self) -> (BlockKey, u16) {
        let block = self.at.map(|i| i.div_euclid(BLOCK));
        let local = self.at.map(|i| i.rem_euclid(BLOCK));
        #[expect(
            clippy::cast_sign_loss,
            clippy::cast_possible_truncation,
            reason = "rem_euclid by 8 is 0..8, so the index is 0..512"
        )]
        let index = (local[0] + BLOCK * local[1] + BLOCK * BLOCK * local[2]) as u16;
        (
            BlockKey {
                level: self.level,
                at: block,
            },
            index,
        )
    }

    /// The voxel at `index` (0..512) of `block`.
    #[must_use]
    pub fn join(block: BlockKey, index: u16) -> VoxelKey {
        let i = i32::from(index);
        let local = [i % BLOCK, (i / BLOCK) % BLOCK, i / (BLOCK * BLOCK)];
        let mut at = [0i32; 3];
        for ((slot, b), l) in at.iter_mut().zip(block.at).zip(local) {
            *slot = b * BLOCK + l;
        }
        VoxelKey {
            level: block.level,
            at,
        }
    }

    /// The voxel one level up holding this one, or `None` at the coarsest.
    #[must_use]
    pub fn parent(self) -> Option<VoxelKey> {
        Some(VoxelKey {
            level: self.level.parent()?,
            at: self.at.map(|i| i.div_euclid(2)),
        })
    }
}
