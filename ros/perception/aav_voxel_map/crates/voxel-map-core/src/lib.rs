//! The one voxel map (TODO 22; `docs/designs/2026-12-14_one-voxel-map.md`). No ROS.
//!
//! ```text
//! level 6: 8 m voxels, a 64 m block = one RavenTiles chunk
//!   ...      every level halves the one above; a block is always 8 x 8 x 8 voxels
//! level 0: 0.125 m voxels, a 1 m block, near the car
//! ```
//!
//! Each voxel keeps **sums** ([`Stats`]): points, their offsets from the voxel's centre
//! and the offsets' products, hits, misses, the lowest and highest point, when last seen.
//! Sums add, so a parent is exact from its eight children ([`Stats::shifted`]): the mean
//! and covariance NDT wants come from any level without the points.
//!
//! A cloud goes in by ring ([`Rings`]): a point near the car into level 0, 1 and 2; further
//! out into 1 and 2, or 2 only. Each cloud's level-2 sums are then added to levels 3-6.
//! Rays from the lidar ([`VoxelMap::cast`]) add misses to what they pass; the costmap
//! reads the occupied voxels in the obstacle band ([`VoxelMap::band`]).

mod block;
mod feed;
pub mod file;
mod fresh;
mod grid;
mod hash;
pub mod level;
mod live;
mod lod;
mod map;
mod project;
mod rays;
pub mod room;
mod stats;

pub use block::Block;
pub use feed::{Far, Feed, FAR_LEVEL};
pub use grid::{BlockKey, Grid, Level, VoxelKey, BLOCK, LEVELS};
pub use live::{Added, LiveMap, LiveRules, Times, COSTMAP_LEVEL};
pub use lod::{lies_flat, screen_rings, LodRing, LodVoxel, GROUND_TOP};
pub use map::{Rings, VoxelMap};
pub use project::Band;
pub use rays::Reach;
pub use room::{bake_room, BakedRoom, RoomPass, Still};
pub use stats::{Stats, HIT_LOG_ODDS, LOG_ODDS_MAX, LOG_ODDS_MIN, MISS_LOG_ODDS};

/// A point or a vector, m: x forward (or east), y left (or north), z up.
pub type Vec3 = [f64; 3];

#[cfg(test)]
mod tests;
