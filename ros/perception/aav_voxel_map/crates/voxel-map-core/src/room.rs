//! A still place baked in passes, in voxels (the Lab's room, a hall): what stood in every
//! pass is the room; a cube on it is no thing (map subtraction).
//!
//! ```text
//! pass 1 ─┐  each: the voxels hit in PASS_SHARE of its clouds or more
//! pass 2 ─┼─▶ kept: the voxels in EVERY pass (people moved between them: let go)
//! pass 3 ─┘   their sums added, carried up to level 6 ─▶ the voxels/ layer
//! ```
//!
//! scene-core's bake does the same on 0.2 m cells in (x, y); this keeps the height, so
//! a person under a table or beside a wall is still a thing.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::io::BufReader;
use std::path::Path;

use crate::file::{self, FileError};
use crate::grid::{Grid, Level, VoxelKey};
use crate::map::{Rings, VoxelMap};
use crate::stats::Stats;
use crate::Vec3;

/// A voxel is in a pass when points fell in it in this share of the pass's clouds or
/// more (scene-core's `PASS_SHARE`).
pub const PASS_SHARE: f64 = 0.3;

/// One still pass being recorded, at one level.
#[derive(Debug, Clone)]
pub struct RoomPass {
    level: Level,
    grid: Grid,
    clouds: u32,
    /// Each voxel: clouds it was hit in, and its sums.
    seen: HashMap<VoxelKey, (u32, Stats)>,
    /// This cloud's voxels (kept to count each once a cloud).
    this_cloud: HashSet<VoxelKey>,
}

impl RoomPass {
    /// A pass of `level`'s voxels on `grid`.
    #[must_use]
    pub fn new(grid: Grid, level: Level) -> Self {
        RoomPass {
            level,
            grid,
            clouds: 0,
            seen: HashMap::new(),
            this_cloud: HashSet::new(),
        }
    }

    /// One cloud's points (in the room's frame).
    pub fn add(&mut self, points: &[Vec3]) {
        self.this_cloud.clear();
        for p in points {
            let Some(key) = self.grid.voxel_at(*p, self.level) else {
                continue;
            };
            let centre = self.grid.centre(key);
            let (clouds, stats) = self.seen.entry(key).or_insert((0, Stats::default()));
            stats.add_point(*p, centre);
            if self.this_cloud.insert(key) {
                *clouds += 1;
                stats.hits = stats.hits.saturating_add(1);
            }
        }
        self.clouds += 1;
    }

    /// Clouds so far.
    #[must_use]
    pub fn clouds(&self) -> u32 {
        self.clouds
    }

    /// The voxels in the pass: hit in [`PASS_SHARE`] of its clouds or more.
    fn kept(&self) -> impl Iterator<Item = (&VoxelKey, &Stats)> + '_ {
        let need = f64::from(self.clouds) * PASS_SHARE;
        self.seen
            .iter()
            .filter(move |(_, (n, _))| f64::from(*n) >= need)
            .map(|(k, (_, s))| (k, s))
    }
}

/// What a room's bake kept.
#[derive(Debug)]
pub struct BakedRoom {
    /// The room: every level, from the passes' level up.
    pub map: VoxelMap,
    /// Voxels at the passes' level in every pass.
    pub still: usize,
    /// Voxels in some pass but not all (people, things moved).
    pub gone: usize,
}

/// The room from its passes: the voxels in every pass, their sums added, carried up.
/// `None` without a pass, or with passes of different levels or grids.
#[must_use]
pub fn bake_room(passes: &[RoomPass]) -> Option<BakedRoom> {
    let first = passes.first()?;
    if passes
        .iter()
        .any(|p| p.level != first.level || p.grid != first.grid || p.clouds == 0)
    {
        return None;
    }
    let mut sums: HashMap<VoxelKey, (usize, Stats)> = HashMap::new();
    for pass in passes {
        for (key, stats) in pass.kept() {
            let (n, s) = sums.entry(*key).or_insert((0, Stats::default()));
            *n += 1;
            s.merge(stats);
        }
    }
    let mut map = VoxelMap::new(first.grid, Rings::only(first.level));
    let (mut still, mut gone) = (0, 0);
    for (key, (n, stats)) in sums {
        if n < passes.len() {
            gone += 1;
            continue;
        }
        still += 1;
        let (mut child, mut s) = (key, stats);
        map.merge(child, &s);
        while let Some(parent) = child.parent() {
            let (c, p) = (map.grid.centre(child), map.grid.centre(parent));
            s = s.shifted([c[0] - p[0], c[1] - p[1], c[2] - p[2]]);
            map.merge(parent, &s);
            child = parent;
        }
    }
    Some(BakedRoom { map, still, gone })
}

/// A baked room's voxels at one level, to drop the cubes on it.
#[derive(Debug, Clone, PartialEq)]
pub struct Still {
    grid: Grid,
    level: Level,
    voxels: HashSet<VoxelKey>,
}

impl Still {
    /// The room's voxels at `level`.
    #[must_use]
    pub fn new(map: &VoxelMap, level: Level) -> Self {
        Still {
            grid: map.grid,
            level,
            voxels: map.each(level).map(|(k, _)| k).collect(),
        }
    }

    /// Every `voxels/*.bin` file in `dir`, at `level`.
    ///
    /// # Errors
    ///
    /// A folder or file that can't be read.
    pub fn load(dir: &Path, grid: Grid, level: Level) -> Result<Self, FileError> {
        let mut voxels = HashSet::new();
        for entry in fs::read_dir(dir)? {
            let path = entry?.path();
            if path.extension().is_none_or(|x| x != "bin") {
                continue;
            }
            let mut r = BufReader::new(fs::File::open(&path)?);
            voxels.extend(
                file::read(&mut r)?
                    .into_iter()
                    .filter(|(k, _)| k.level == level)
                    .map(|(k, _)| k),
            );
        }
        Ok(Still {
            grid,
            level,
            voxels,
        })
    }

    /// Voxels.
    #[must_use]
    pub fn len(&self) -> usize {
        self.voxels.len()
    }

    /// No voxel.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.voxels.is_empty()
    }

    /// The voxels' side, m.
    #[must_use]
    pub fn side(&self) -> f64 {
        self.level.voxel()
    }

    /// `p` is on the room: in one of its voxels, or within `grow` voxels of one (the
    /// lidar wobbles).
    #[must_use]
    pub fn holds(&self, p: Vec3, grow: i32) -> bool {
        let Some(key) = self.grid.voxel_at(p, self.level) else {
            return false;
        };
        let span = -grow..=grow;
        span.clone().any(|dx| {
            span.clone().any(|dy| {
                span.clone().any(|dz| {
                    self.voxels.contains(&VoxelKey {
                        level: self.level,
                        at: [key.at[0] + dx, key.at[1] + dy, key.at[2] + dz],
                    })
                })
            })
        })
    }

    /// The points not on the room, and how many went.
    #[must_use]
    pub fn new_only(&self, points: Vec<Vec3>, grow: i32) -> (Vec<Vec3>, usize) {
        let before = points.len();
        let kept: Vec<Vec3> = points
            .into_iter()
            .filter(|p| !self.holds(*p, grow))
            .collect();
        let dropped = before - kept.len();
        (kept, dropped)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn level1() -> Level {
        Level::new(1).expect("level 1")
    }

    /// A wall at x = 3 (y -2..2, z 0..2) and, in `with_person` clouds, a person at (1, 0).
    fn cloud(with_person: bool, person_at: f64) -> Vec<Vec3> {
        let mut out = Vec::new();
        for j in -8..8 {
            for k in 0..8 {
                out.push([3.1, f64::from(j) * 0.25 + 0.1, f64::from(k) * 0.25 + 0.1]);
            }
        }
        if with_person {
            for k in 0..7 {
                out.push([1.1, person_at, f64::from(k) * 0.25 + 0.1]);
            }
        }
        out
    }

    #[test]
    fn the_wall_stays_a_person_who_moved_goes() {
        let grid = Grid::default();
        let passes: Vec<RoomPass> = [0.1, 1.1, -1.1]
            .iter()
            .map(|&y| {
                let mut pass = RoomPass::new(grid, level1());
                for _ in 0..10 {
                    pass.add(&cloud(true, y));
                }
                pass
            })
            .collect();
        let baked = bake_room(&passes).expect("baked");
        assert_eq!(baked.still, 16 * 8);
        assert_eq!(baked.gone, 3 * 7);
        // Every level carries the same points.
        let points = |l: u8| -> u32 {
            baked
                .map
                .each(Level::new(l).expect("level"))
                .map(|(_, s)| s.n)
                .sum()
        };
        assert_eq!(points(1), 16 * 8 * 30);
        assert_eq!(points(6), points(1));
        let still = Still::new(&baked.map, level1());
        let (kept, dropped) = still.new_only(cloud(true, 0.6), 1);
        assert_eq!(dropped, 16 * 8);
        assert_eq!(kept.len(), 7);
    }

    #[test]
    fn a_rare_voxel_is_no_part_of_a_pass() {
        let grid = Grid::default();
        let mut pass = RoomPass::new(grid, level1());
        for n in 0..10 {
            pass.add(&cloud(n < 2, 0.1));
        }
        let baked = bake_room(&[pass]).expect("baked");
        assert_eq!((baked.still, baked.gone), (16 * 8, 0));
    }

    #[test]
    fn no_pass_no_room() {
        assert!(bake_room(&[]).is_none());
        let empty = RoomPass::new(Grid::default(), level1());
        assert!(bake_room(&[empty]).is_none());
    }
}
