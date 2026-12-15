//! One block's 8 x 8 x 8 voxels (the design's 3.3): a bit for each voxel that holds
//! something, and the sums, sorted by index while the block is mostly air, then, once
//! a quarter full, a dense array of all 512, so a lookup is one index.

use crate::stats::Stats;

/// Voxels in a block.
const VOXELS: usize = 512;

/// At this many voxels a block's sums go dense (a quarter of 512, the design's).
const DENSE_AT: usize = VOXELS / 4;

/// The sums, by how full the block is.
#[derive(Debug, Clone, PartialEq)]
enum Sums {
    /// Mostly air: `(index, sums)`, sorted by index.
    Sparse(Vec<(u16, Stats)>),
    /// A quarter full or more: every voxel's place; only those in `occupied` mean
    /// anything.
    Dense(Box<[Stats]>),
}

impl Default for Sums {
    fn default() -> Self {
        Sums::Sparse(Vec::new())
    }
}

/// A block's voxels that hold something: index (x + 8 y + 64 z) to sums, read in index
/// order, so a block reads the same every time.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Block {
    /// A bit a voxel: it holds something (the "anything here?" of the design's max rule).
    occupied: [u64; 8],
    sums: Sums,
}

impl Block {
    /// How many voxels hold something.
    #[must_use]
    pub fn len(&self) -> usize {
        self.occupied.iter().map(|w| w.count_ones() as usize).sum()
    }

    /// Whether no voxel holds anything.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.occupied.iter().all(|&w| w == 0)
    }

    /// Whether any voxel of z-layer `z` (0 to 7: an 8 x 8 slice) holds something.
    #[must_use]
    pub fn layer_holds(&self, z: usize) -> bool {
        self.occupied.get(z).is_some_and(|w| *w != 0)
    }

    /// Whether the voxel at `index` holds something.
    #[must_use]
    pub fn holds(&self, index: u16) -> bool {
        let i = usize::from(index);
        i < VOXELS && self.occupied[i / 64] & (1 << (i % 64)) != 0
    }

    /// The sums at `index`, if it holds something.
    #[must_use]
    pub fn get(&self, index: u16) -> Option<&Stats> {
        if !self.holds(index) {
            return None;
        }
        match &self.sums {
            Sums::Sparse(v) => v
                .binary_search_by_key(&index, |(i, _)| *i)
                .ok()
                .map(|k| &v[k].1),
            Sums::Dense(a) => a.get(usize::from(index)),
        }
    }

    /// The sums at `index` to change, if it holds something.
    pub fn get_mut(&mut self, index: u16) -> Option<&mut Stats> {
        if !self.holds(index) {
            return None;
        }
        match &mut self.sums {
            Sums::Sparse(v) => v
                .binary_search_by_key(&index, |(i, _)| *i)
                .ok()
                .map(|k| &mut v[k].1),
            Sums::Dense(a) => a.get_mut(usize::from(index)),
        }
    }

    /// The sums at `index`, empty ones put there first if it held nothing.
    ///
    /// # Panics
    ///
    /// Never for an index below 512, which every `VoxelKey::split` gives.
    pub fn entry(&mut self, index: u16) -> &mut Stats {
        let i = usize::from(index);
        assert!(i < VOXELS, "a voxel index past 511: {index}");
        let held = self.holds(index);
        if !held {
            self.occupied[i / 64] |= 1 << (i % 64);
            if let Sums::Sparse(v) = &mut self.sums {
                if v.len() + 1 >= DENSE_AT {
                    let mut dense = vec![Stats::default(); VOXELS].into_boxed_slice();
                    for (k, s) in v.drain(..) {
                        dense[usize::from(k)] = s;
                    }
                    self.sums = Sums::Dense(dense);
                }
            }
        }
        match &mut self.sums {
            Sums::Sparse(v) => {
                // One search: where it is, or where it goes.
                let at = v.partition_point(|(k, _)| *k < index);
                if !held {
                    v.insert(at, (index, Stats::default()));
                }
                &mut v[at].1
            }
            Sums::Dense(a) => &mut a[i],
        }
    }

    /// Every voxel holding something: (index, sums), in index order.
    pub fn iter(&self) -> impl Iterator<Item = (u16, &Stats)> + '_ {
        let sparse = match &self.sums {
            Sums::Sparse(v) => Some(v.iter().map(|(i, s)| (*i, s))),
            Sums::Dense(_) => None,
        };
        let dense = match &self.sums {
            Sums::Dense(a) => Some(
                self.indices()
                    .filter_map(move |i| a.get(usize::from(i)).map(|s| (i, s))),
            ),
            Sums::Sparse(_) => None,
        };
        sparse
            .into_iter()
            .flatten()
            .chain(dense.into_iter().flatten())
    }

    /// Change every voxel holding something.
    pub fn for_each_mut(&mut self, mut f: impl FnMut(&mut Stats)) {
        match &mut self.sums {
            Sums::Sparse(v) => v.iter_mut().for_each(|(_, s)| f(s)),
            Sums::Dense(a) => {
                for i in indices(self.occupied) {
                    if let Some(s) = a.get_mut(usize::from(i)) {
                        f(s);
                    }
                }
            }
        }
    }

    /// Keep only the voxels `keep` says yes to. A dense block stays dense (it is a
    /// quarter full again soon, by the same road), unless it empties.
    pub fn retain(&mut self, mut keep: impl FnMut(&Stats) -> bool) {
        match &mut self.sums {
            Sums::Sparse(v) => {
                v.retain(|(_, s)| keep(s));
                let mut occupied = [0u64; 8];
                for (i, _) in v.iter() {
                    let i = usize::from(*i);
                    occupied[i / 64] |= 1 << (i % 64);
                }
                self.occupied = occupied;
            }
            Sums::Dense(a) => {
                for i in indices(self.occupied) {
                    let i = usize::from(i);
                    if a.get(i).is_some_and(|s| !keep(s)) {
                        self.occupied[i / 64] &= !(1 << (i % 64));
                        a[i] = Stats::default();
                    }
                }
            }
        }
        if self.is_empty() {
            self.sums = Sums::default();
        }
    }

    /// The indices holding something, in order.
    fn indices(&self) -> impl Iterator<Item = u16> + '_ {
        indices(self.occupied)
    }
}

/// The set bits of `occupied`, as indices, in order.
fn indices(occupied: [u64; 8]) -> impl Iterator<Item = u16> {
    (0u16..8).flat_map(move |w| {
        let mut word = occupied[usize::from(w)];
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

#[cfg(test)]
mod tests {
    use super::*;

    fn with(n: u32) -> Stats {
        Stats {
            n,
            ..Stats::default()
        }
    }

    #[test]
    fn sparse_and_dense_read_the_same() {
        // Odd indices backwards: sparse to 127, then dense from the 128th.
        let mut block = Block::default();
        let indices: Vec<u16> = (0..300u16).rev().filter(|i| i % 2 == 1).collect();
        for (k, &i) in indices.iter().enumerate() {
            block.entry(i).n = u32::from(i);
            assert_eq!(block.len(), k + 1);
            assert_eq!(
                matches!(block.sums, Sums::Dense(_)),
                k + 1 >= DENSE_AT,
                "dense at {}",
                k + 1
            );
            // In index order, whatever the form.
            let read: Vec<u16> = block.iter().map(|(i, _)| i).collect();
            let mut sorted = indices[..=k].to_vec();
            sorted.sort_unstable();
            assert_eq!(read, sorted);
            assert!(block.iter().all(|(i, s)| s.n == u32::from(i)));
        }
        assert_eq!(block.get(3).map(|s| s.n), Some(3));
        assert!(block.get(4).is_none() && block.get(600).is_none());
    }

    #[test]
    fn retain_drops_and_keeps_the_bits_right() {
        for count in [10u16, 200] {
            let mut block = Block::default();
            for i in 0..count {
                *block.entry(i) = with(u32::from(i));
            }
            block.retain(|s| s.n % 3 == 0);
            assert_eq!(block.len(), usize::from(count.div_ceil(3)));
            assert!(block.iter().all(|(i, s)| i % 3 == 0 && s.n == u32::from(i)));
            assert!(!block.holds(1) && block.get_mut(1).is_none());
            block.for_each_mut(|s| s.n += 1);
            assert_eq!(block.get(3).map(|s| s.n), Some(4));
            block.retain(|_| false);
            assert!(block.is_empty() && block.iter().next().is_none());
            assert_eq!(block, Block::default());
        }
    }
}
