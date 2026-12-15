//! Rays: what the lidar saw through. One ray per voxel a cloud hit (not per point), walked
//! voxel by voxel (Amanatides and Woo's traversal). Each voxel any ray of the cloud passes
//! that already holds something gets **one** miss, however many rays pass it (OctoMap's
//! way: a scan's free cells are a set). No record is made for air (the design's Q4).
//!
//! A ray crosses a block that holds nothing in one jump, not voxel by voxel; the voxels
//! passed are gathered as a bit a voxel in each block (a set, without sorting), and each
//! level above gets its misses counted once per child, as one miss walked up would.

use std::collections::{HashMap, HashSet};

use crate::block::Block;

use crate::grid::{BlockKey, Level, VoxelKey, BLOCK};
use crate::hash::Fx;
use crate::map::{VoxelMap, TOP_RING};
use crate::Vec3;

/// m from the lidar: how far rays go.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reach {
    /// Rays to points out to here, no further.
    pub all: f64,
    /// Within here, a ray to every voxel holding a point; past it, one to each voxel a
    /// level coarser.
    pub every: f64,
}

/// The rays' buffers, kept from cloud to cloud.
#[derive(Debug, Clone, Default)]
pub(crate) struct RayScratch {
    ends: HashSet<VoxelKey, Fx>,
    /// The coarser voxels far rays went to.
    coarse: HashSet<VoxelKey, Fx>,
    /// Each block's voxels some ray passed, a bit a voxel; `at`: each block's place.
    passed: Vec<(BlockKey, [u64; 8])>,
    at: HashMap<BlockKey, usize, Fx>,
    /// Misses for each voxel a level up: one for each child that took one.
    up: Counts,
    next: Counts,
}

/// One block's misses to hand on: its key, a bit for each voxel with some, how many.
type CountBlock = (BlockKey, [u64; 8], Box<[u32; 512]>);

/// Misses to hand on, by block: a bit for each voxel with some, and how many.
#[derive(Debug, Clone, Default)]
struct Counts {
    at: HashMap<BlockKey, usize, Fx>,
    blocks: Vec<CountBlock>,
    used: usize,
}

impl Counts {
    /// Empty again, every buffer kept.
    fn clear(&mut self) {
        for (_, bits, counts) in &mut self.blocks[..self.used] {
            for i in indices(*bits) {
                counts[usize::from(i)] = 0;
            }
            *bits = [0; 8];
        }
        self.at.clear();
        self.used = 0;
    }

    fn is_empty(&self) -> bool {
        self.used == 0
    }

    /// The place of `block`'s counts, made if new.
    fn slot(&mut self, block: BlockKey) -> usize {
        if let Some(&slot) = self.at.get(&block) {
            return slot;
        }
        let slot = self.used;
        if let Some(reused) = self.blocks.get_mut(slot) {
            reused.0 = block;
        } else {
            self.blocks.push((block, [0; 8], Box::new([0; 512])));
        }
        self.used += 1;
        self.at.insert(block, slot);
        slot
    }

    fn add(&mut self, slot: usize, index: u16, n: u32) {
        let (_, bits, counts) = &mut self.blocks[slot];
        let i = usize::from(index);
        bits[i / 64] |= 1 << (i % 64);
        counts[i] = counts[i].saturating_add(n);
    }

    fn blocks(&self) -> &[CountBlock] {
        &self.blocks[..self.used]
    }
}

/// The index of voxel `index` of `block`'s parent, in the parent's block.
fn parent_index(block: BlockKey, index: u16) -> u16 {
    VoxelKey::join(block, index)
        .parent()
        .map_or(0, |p| p.split().1)
}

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
        self.cast_thinned(
            origin,
            points,
            level,
            Reach {
                all: reach,
                every: reach,
            },
            now,
        )
    }

    /// As [`VoxelMap::cast`], with fewer rays far away (the design's LOD): within
    /// `reach.every` m a ray to every voxel at `level` that holds a point; out to
    /// `reach.all`, one to each voxel a level coarser (the first of its points' voxels in
    /// the cloud's order). Far rays to neighbouring voxels pass nearly the same voxels.
    pub fn cast_thinned(
        &mut self,
        origin: Vec3,
        points: &[Vec3],
        level: Level,
        reach: Reach,
        now: u64,
    ) -> usize {
        let mut scratch = std::mem::take(&mut self.rays);
        scratch.ends.clear();
        scratch.coarse.clear();
        scratch.passed.clear();
        scratch.at.clear();
        for p in points {
            let far = distance(*p, origin);
            if far > reach.all {
                continue;
            }
            let Some(key) = self.grid.voxel_at(*p, level) else {
                continue;
            };
            if far > reach.every {
                // One ray to each coarser voxel: the first point's.
                match key.parent() {
                    Some(parent) if !scratch.coarse.insert(parent) => continue,
                    _ => {}
                }
            }
            scratch.ends.insert(key);
        }
        let near = Near::new(self, level, origin, &scratch.ends);
        let (passed, at) = (&mut scratch.passed, &mut scratch.at);
        // Most voxels passed are in the block the last one was in.
        let mut last: Option<(BlockKey, usize)> = None;
        for end in &scratch.ends {
            walk(&near, origin, *end, |block, index| {
                let slot = match last {
                    Some((k, slot)) if k == block => slot,
                    _ => {
                        let slot = *at.entry(block).or_insert_with(|| {
                            passed.push((block, [0; 8]));
                            passed.len() - 1
                        });
                        last = Some((block, slot));
                        slot
                    }
                };
                let i = usize::from(index);
                passed[slot].1[i / 64] |= 1 << (i % 64);
            });
        }
        // The voxels passed: a miss each, unless hit by this cloud; each parent one
        // miss for each such child. A block's children all have their parents in one
        // block, so each level costs one look-up a block, not one a voxel.
        let clamp = level <= TOP_RING;
        scratch.up.clear();
        for (key, bits) in &scratch.passed {
            let Some(block) = self.block_mut(*key) else {
                continue;
            };
            let parents = key.parent().map(|p| scratch.up.slot(p));
            for index in indices(*bits) {
                let Some(stats) = block.get_mut(index) else {
                    continue;
                };
                if stats.last_seen == now {
                    continue;
                }
                stats.add_miss(clamp);
                if let Some(slot) = parents {
                    scratch.up.add(slot, parent_index(*key, index), 1);
                }
            }
        }
        // Up, level by level: each voxel held takes its misses, and hands them on (where
        // nothing is held too, as a miss walked up would).
        while !scratch.up.is_empty() {
            scratch.next.clear();
            for (key, bits, counts) in scratch.up.blocks() {
                let parents = key.parent().map(|p| scratch.next.slot(p));
                let clamp = key.level <= TOP_RING;
                let mut block = self.block_mut(*key);
                for index in indices(*bits) {
                    let n = counts[usize::from(index)];
                    if let Some(stats) = block.as_mut().and_then(|b| b.get_mut(index)) {
                        for _ in 0..n {
                            stats.add_miss(clamp);
                        }
                    }
                    if let Some(slot) = parents {
                        scratch.next.add(slot, parent_index(*key, index), n);
                    }
                }
            }
            std::mem::swap(&mut scratch.up, &mut scratch.next);
        }
        let rays = scratch.ends.len();
        self.rays = scratch;
        rays
    }
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// The set bits of a block's `bits`, as voxel indices.
fn indices(bits: [u64; 8]) -> impl Iterator<Item = u16> {
    (0u16..8).flat_map(move |w| {
        let mut word = bits[usize::from(w)];
        std::iter::from_fn(move || {
            if word == 0 {
                return None;
            }
            #[expect(
                clippy::cast_possible_truncation,
                reason = "trailing_zeros of a u64 is below 64"
            )]
            let bit = word.trailing_zeros() as u16;
            word &= word - 1;
            Some(w * 64 + bit)
        })
    })
}

/// The blocks round the rays, at their level, in a box from the origin's to the ends'
/// farthest: one look-up each per cloud, then each step's block is an index, not a hash.
struct Near<'m> {
    map: &'m VoxelMap,
    level: Level,
    lo: [i32; 3],
    size: [i32; 3],
    /// Each block in the box that holds something.
    blocks: Vec<Option<&'m Block>>,
}

impl<'m> Near<'m> {
    /// The box round `origin` and every end, at `level`.
    fn new(map: &'m VoxelMap, level: Level, origin: Vec3, ends: &HashSet<VoxelKey, Fx>) -> Self {
        let block_of = |at: [i32; 3]| at.map(|i| i.div_euclid(BLOCK));
        let start = map.grid.voxel_at(origin, level).map(|k| block_of(k.at));
        let (mut lo, mut hi) = (start.unwrap_or([0; 3]), start.unwrap_or([-1; 3]));
        for end in ends {
            let b = block_of(end.at);
            if start.is_none() && hi[0] < lo[0] {
                (lo, hi) = (b, b);
            }
            for axis in 0..3 {
                lo[axis] = lo[axis].min(b[axis]);
                hi[axis] = hi[axis].max(b[axis]);
            }
        }
        let size = [0, 1, 2].map(|a| (hi[a] - lo[a] + 1).max(0));
        let count = size.iter().map(|n| n.unsigned_abs() as usize).product();
        let mut blocks = Vec::with_capacity(count);
        for z in 0..size[2] {
            for y in 0..size[1] {
                for x in 0..size[0] {
                    let key = BlockKey {
                        level,
                        at: [lo[0] + x, lo[1] + y, lo[2] + z],
                    };
                    blocks.push(map.block(key).filter(|b| !b.is_empty()));
                }
            }
        }
        Near {
            map,
            level,
            lo,
            size,
            blocks,
        }
    }

    /// The block at `key` if it holds something: from the box, or the map outside it.
    fn block(&self, key: BlockKey) -> Option<&'m Block> {
        let at = [0, 1, 2].map(|a| key.at[a] - self.lo[a]);
        if key.level != self.level || (0..3).any(|a| at[a] < 0 || at[a] >= self.size[a]) {
            return self.map.block(key).filter(|b| !b.is_empty());
        }
        let [x, y, z] = at.map(i32::unsigned_abs).map(|n| n as usize);
        let [sx, sy, _] = self.size.map(i32::unsigned_abs).map(|n| n as usize);
        self.blocks[x + sx * (y + sy * z)]
    }
}

/// Each voxel from `origin`'s to `end`'s, `end` not included, in order, that holds
/// something, to `visit` (its block and index). Amanatides and Woo's walk, the block and
/// the voxel's place in it carried along step by step (no division a step); a block that
/// holds nothing is crossed in one jump.
fn walk(near: &Near<'_>, origin: Vec3, end: VoxelKey, mut visit: impl FnMut(BlockKey, u16)) {
    let map = near.map;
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
    let at = start.at;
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
    // The walk takes one step for each voxel between the two ends, along each axis: it
    // is at `end` when none are left.
    let mut left: u64 = (0..3)
        .map(|a| i64::from(end.at[a]).abs_diff(i64::from(at[a])))
        .sum();
    let (end_block, end_index) = end.split();
    let end_layer = usize::from(end_index) / 64;
    // The block the walk is in, its voxels (None: it holds nothing), and the voxel's
    // place in it, x y z each 0 to 7, and as one index.
    let (mut block, mut index) = VoxelKey {
        level: end.level,
        at,
    }
    .split();
    let mut local = at.map(|i| i.rem_euclid(BLOCK));
    let stride = [1i32, BLOCK, BLOCK * BLOCK];
    let mut voxels = near.block(block);
    while left > 0 {
        // Nothing here (no block, or an empty 8 x 8 layer of it, as most of the air
        // over the road is): out of it in one jump.
        let layer = usize::try_from(local[2]).unwrap_or(0);
        let empty = match voxels {
            None => block != end_block,
            Some(b) => !b.layer_holds(layer) && (block != end_block || layer != end_layer),
        };
        if empty {
            // Along each axis, the steps to the far side of what is empty (the block;
            // along z the layer, if only it is), and when the ray leaves by the nearest.
            let mut out = [0i32; 3];
            let mut t_out = f64::INFINITY;
            for axis in 0..3 {
                out[axis] = match step[axis] {
                    _ if axis == 2 && voxels.is_some() && step[axis] != 0 => 1,
                    1 => BLOCK - local[axis],
                    -1 => local[axis] + 1,
                    _ => continue,
                };
                t_out = t_out.min(t_max[axis] + f64::from(out[axis] - 1) * t_delta[axis]);
            }
            if !t_out.is_finite() || t_out > 1.0 {
                return;
            }
            let mut moved = 0u64;
            let mut at = [0, 1, 2].map(|a| block.at[a] * BLOCK + local[a]);
            for axis in 0..3 {
                if step[axis] == 0 || t_max[axis] > t_out {
                    continue;
                }
                let crossed = ((t_out - t_max[axis]) / t_delta[axis]).floor() + 1.0;
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "clamped to a block's 8 steps just below"
                )]
                let crossed = (crossed as i32).clamp(1, out[axis]);
                at[axis] += step[axis] * crossed;
                t_max[axis] += f64::from(crossed) * t_delta[axis];
                moved += u64::from(crossed.unsigned_abs());
            }
            left = left.saturating_sub(moved);
            let (next, next_index) = VoxelKey {
                level: end.level,
                at,
            }
            .split();
            index = next_index;
            local = at.map(|i| i.rem_euclid(BLOCK));
            if next != block {
                block = next;
                voxels = near.block(block);
            }
            continue;
        }
        if voxels.is_some_and(|b| b.holds(index)) {
            visit(block, index);
        }
        left -= 1;
        let axis = nearest(&t_max);
        t_max[axis] += t_delta[axis];
        local[axis] += step[axis];
        if (0..BLOCK).contains(&local[axis]) {
            index = index.wrapping_add_signed((step[axis] * stride[axis]) as i16);
        } else {
            // Into the next block along this axis.
            local[axis] -= step[axis] * BLOCK;
            block.at[axis] += step[axis];
            index = index.wrapping_add_signed((step[axis] * (1 - BLOCK) * stride[axis]) as i16);
            voxels = near.block(block);
        }
    }
}

/// The axis whose next boundary is nearest (the first, on a tie).
fn nearest(t_max: &[f64; 3]) -> usize {
    // Without branches (the walk's choice is a coin toss for the branch predictor).
    let first = usize::from(t_max[1] < t_max[0]);
    let best = if t_max[1] < t_max[0] {
        t_max[1]
    } else {
        t_max[0]
    };
    if t_max[2] < best {
        2
    } else {
        first
    }
}
