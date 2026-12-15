//! One cloud's own sums, by block, before they go into the map: kept from cloud to cloud
//! (cleared, never freed), so a steady drive allocates nothing here. Points come in scan
//! order, so most land in the block the last one did: that block is kept, and a voxel's
//! place in it is one index (no hashing per point).

use std::collections::HashMap;

use crate::grid::{BlockKey, VoxelKey, BLOCK};
use crate::hash::Fx;
use crate::stats::Stats;

/// Voxels in a block.
const VOXELS: usize = (BLOCK * BLOCK * BLOCK) as usize;

/// One block's fresh voxels: where each one's sums are in the level's list.
#[derive(Debug, Clone)]
struct FreshBlock {
    key: BlockKey,
    /// Each voxel's place in the level's `sums`, plus one; 0: not touched yet.
    slot: Box<[u32; VOXELS]>,
    /// The places of this block's voxels, in the order they were first touched.
    members: Vec<u32>,
}

/// One level's fresh sums, block by block, in the order the blocks were first touched.
/// The sums themselves are in one list for the level (not one a block), so the buffers
/// kept are about one cloud's size, however many blocks it touched.
#[derive(Debug, Clone, Default)]
pub(crate) struct Fresh {
    index: HashMap<BlockKey, usize, Fx>,
    blocks: Vec<FreshBlock>,
    used: usize,
    last: Option<(BlockKey, usize)>,
    sums: Vec<(u16, Stats)>,
}

impl Fresh {
    /// Empty again, every buffer kept.
    pub(crate) fn clear(&mut self) {
        for block in &mut self.blocks[..self.used] {
            for &m in &block.members {
                if let Some((i, _)) = self.sums.get(m as usize) {
                    block.slot[usize::from(*i)] = 0;
                }
            }
            block.members.clear();
        }
        self.sums.clear();
        self.index.clear();
        self.used = 0;
        self.last = None;
    }

    /// The sums at `key`, empty ones first if this cloud hadn't touched it.
    pub(crate) fn at(&mut self, key: VoxelKey) -> &mut Stats {
        let (block, index) = key.split();
        let at = match self.last {
            Some((k, at)) if k == block => at,
            _ => {
                let at = match self.index.get(&block) {
                    Some(&at) => at,
                    None => {
                        let at = self.used;
                        if let Some(reused) = self.blocks.get_mut(at) {
                            reused.key = block;
                        } else {
                            self.blocks.push(FreshBlock {
                                key: block,
                                slot: Box::new([0; VOXELS]),
                                members: Vec::new(),
                            });
                        }
                        self.used += 1;
                        self.index.insert(block, at);
                        at
                    }
                };
                self.last = Some((block, at));
                at
            }
        };
        let fresh = &mut self.blocks[at];
        let i = usize::from(index);
        let mut slot = fresh.slot[i] as usize;
        if slot == 0 {
            self.sums.push((index, Stats::default()));
            slot = self.sums.len();
            #[expect(
                clippy::cast_possible_truncation,
                reason = "a cloud's voxels at one level: far fewer than 4 billion"
            )]
            {
                fresh.slot[i] = slot as u32;
                fresh.members.push((slot - 1) as u32);
            }
        }
        &mut self.sums[slot - 1].1
    }

    /// Each block touched, in the order first touched, with its voxels' (index, sums).
    pub(crate) fn blocks(
        &self,
    ) -> impl Iterator<Item = (BlockKey, impl Iterator<Item = &(u16, Stats)>)> {
        self.blocks[..self.used].iter().map(|b| {
            (
                b.key,
                b.members.iter().filter_map(|&m| self.sums.get(m as usize)),
            )
        })
    }

    /// Every fresh voxel's sums, to change.
    pub(crate) fn sums_mut(&mut self) -> impl Iterator<Item = &mut Stats> {
        self.sums.iter_mut().map(|(_, s)| s)
    }
}
