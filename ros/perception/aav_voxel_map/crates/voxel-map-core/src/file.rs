//! The `voxels/` layer of RavenTiles (the design's 3.9): one file per 64 m chunk,
//! `voxels/i_j.bin`, every voxel of a place map whose level-6 block is that chunk.
//!
//! ```text
//! b"RTVOX1\n\0"                     8 bytes
//! count                             u32
//! each voxel, 69 bytes:             level u8; x y z i32; n u32; s 3 f32; ss 6 f32;
//!                                   hits u32; misses u32; z_min f32; z_max f32
//! ```
//!
//! Little-endian. The sums as f32: they are about the voxel's centre, so even 8 m voxels
//! of 100,000 points keep their covariance to a few mm² (NDT's floor is 100 mm²), at half
//! the size. `last_seen` is not kept: a place map has no clock.

use std::fmt;
use std::io::{self, Read, Write};

use crate::grid::{Level, VoxelKey, LEVELS};
use crate::map::VoxelMap;
use crate::stats::Stats;

/// The first 8 bytes of every file.
pub const MAGIC: &[u8; 8] = b"RTVOX1\n\0";

/// A RavenTiles chunk: (i, j), as `chunks.yaml`'s grid numbers them.
pub type ChunkKey = (i32, i32);

/// Why a file couldn't be read.
#[derive(Debug)]
pub enum FileError {
    /// Reading failed.
    Io(io::Error),
    /// Not a `voxels/` file (its first bytes).
    NotVoxels,
    /// A voxel's level past the coarsest.
    BadLevel(u8),
}

impl fmt::Display for FileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FileError::Io(e) => write!(f, "{e}"),
            FileError::NotVoxels => write!(f, "not a voxels/ file (no {MAGIC:?} at the start)"),
            FileError::BadLevel(l) => write!(f, "a voxel at level {l}: there are {LEVELS}"),
        }
    }
}

impl std::error::Error for FileError {}

impl From<io::Error> for FileError {
    fn from(e: io::Error) -> Self {
        FileError::Io(e)
    }
}

/// The chunk a voxel lies in: its level-6 block's (x, y).
#[must_use]
pub fn chunk_of(key: VoxelKey) -> ChunkKey {
    let mut block = key;
    while let Some(parent) = block.parent() {
        block = parent;
    }
    let (b, _) = block.split();
    (b.at[0], b.at[1])
}

/// Write `voxels` as one chunk's file.
///
/// # Errors
///
/// The writer's.
pub fn write<'a>(
    to: &mut impl Write,
    voxels: impl ExactSizeIterator<Item = (VoxelKey, &'a Stats)>,
) -> io::Result<()> {
    to.write_all(MAGIC)?;
    let count = u32::try_from(voxels.len())
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "over 4 billion voxels"))?;
    to.write_all(&count.to_le_bytes())?;
    for (key, s) in voxels {
        to.write_all(&[key.level.number()])?;
        for v in key.at {
            to.write_all(&v.to_le_bytes())?;
        }
        to.write_all(&s.n.to_le_bytes())?;
        for v in s.s.iter().chain(&s.ss) {
            to.write_all(&f32le(*v))?;
        }
        to.write_all(&s.hits.to_le_bytes())?;
        to.write_all(&s.misses.to_le_bytes())?;
        to.write_all(&f32le(s.z_min))?;
        to.write_all(&f32le(s.z_max))?;
    }
    Ok(())
}

/// Read one chunk's file: each voxel and its sums.
///
/// # Errors
///
/// [`FileError`]: the reader's, not a `voxels/` file, a bad level.
pub fn read(from: &mut impl Read) -> Result<Vec<(VoxelKey, Stats)>, FileError> {
    let mut magic = [0u8; 8];
    from.read_exact(&mut magic)?;
    if &magic != MAGIC {
        return Err(FileError::NotVoxels);
    }
    let count = u32::from_le_bytes(bytes(from)?);
    let mut out = Vec::with_capacity(usize::try_from(count).unwrap_or(0).min(1 << 24));
    for _ in 0..count {
        let [level] = bytes::<1>(from)?;
        let level = Level::new(level).ok_or(FileError::BadLevel(level))?;
        let mut at = [0i32; 3];
        for v in &mut at {
            *v = i32::from_le_bytes(bytes(from)?);
        }
        let n = u32::from_le_bytes(bytes(from)?);
        let mut sums = [0.0f64; 9];
        for v in &mut sums {
            *v = f64::from(f32::from_le_bytes(bytes(from)?));
        }
        let hits = u32::from_le_bytes(bytes(from)?);
        let misses = u32::from_le_bytes(bytes(from)?);
        let z_min = f64::from(f32::from_le_bytes(bytes(from)?));
        let z_max = f64::from(f32::from_le_bytes(bytes(from)?));
        let [s0, s1, s2, q0, q1, q2, q3, q4, q5] = sums;
        out.push((
            VoxelKey { level, at },
            Stats {
                n,
                s: [s0, s1, s2],
                ss: [q0, q1, q2, q3, q4, q5],
                hits,
                misses,
                z_min,
                z_max,
                last_seen: 0,
            },
        ));
    }
    Ok(out)
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "the file keeps f32: sums about the voxel's centre, heights in metres"
)]
fn f32le(v: f64) -> [u8; 4] {
    (v as f32).to_le_bytes()
}

fn bytes<const N: usize>(from: &mut impl Read) -> io::Result<[u8; N]> {
    let mut b = [0u8; N];
    from.read_exact(&mut b)?;
    Ok(b)
}

impl VoxelMap {
    /// Every voxel of chunk `chunk`, at every level, in key order (a chunk's file).
    #[must_use]
    pub fn chunk(&self, chunk: ChunkKey) -> Vec<(VoxelKey, Stats)> {
        let mut out: Vec<(VoxelKey, Stats)> = Level::all()
            .flat_map(|level| self.each(level))
            .filter(|(key, _)| chunk_of(*key) == chunk)
            .map(|(key, s)| (key, *s))
            .collect();
        out.sort_by_key(|(k, _)| *k);
        out
    }

    /// Put voxels read from a file into the map, their sums added to what is there.
    pub fn load(&mut self, voxels: impl IntoIterator<Item = (VoxelKey, Stats)>) {
        for (key, stats) in voxels {
            self.merge(key, &stats);
        }
    }
}
