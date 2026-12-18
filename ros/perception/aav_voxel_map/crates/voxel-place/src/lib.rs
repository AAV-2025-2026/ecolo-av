//! The place map (the one voxel map's design, 3.7 and 3.9): no ROS.
//!
//! ```text
//! ndt/i_j.pcd ──bake──▶ voxels/i_j.bin ──3 x 3 round the car──▶ VoxelMap (map frame)
//!  (a place's points)    (levels 1-6, sums)                       ├─▶ NDT's cubes: levels 5, 4, 3
//!                                                                 └─▶ (later) the costmap
//! ```
//!
//! A point is baked into level 1 (0.25 m) and carried up, so every level holds the sums
//! of every point (a place map never decays). NDT's 4, 2 and 1 m cubes are levels 5, 4
//! and 3, their mean and covariance from the sums: no points kept, the same curves.

use std::collections::BTreeMap;
use std::fmt;
use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, Write as _};
use std::path::{Path, PathBuf};

use map_chunks::{ChunkKey, Detail, Grid, Point as FlatPoint, Store};
use nalgebra::{Matrix3, Vector3};
use ndt_core::{pcd, CubeMap, MapSettings, MatchSettings, Matcher};
use voxel_map_core::file::{self, FileError};
use voxel_map_core::{BakedRoom, Level, Rings, RoomPass, Stats, VoxelKey, VoxelMap};

/// The layer's folder in a RavenTiles map, beside `ndt/`.
pub const LAYER: &str = "voxels";

/// The level points are baked into: 0.25 m, the costmap's.
pub const BAKE_LEVEL: Level = match Level::new(1) {
    Some(level) => level,
    None => Level::FINEST,
};

/// Why a bake or a load failed.
#[derive(Debug)]
pub enum PlaceError {
    /// A file couldn't be read or written.
    Io(PathBuf, io::Error),
    /// A PCD chunk couldn't be read.
    Pcd(PathBuf, String),
    /// A `voxels/` file couldn't be read.
    Voxels(PathBuf, FileError),
    /// A cube side that is no level (0.125 m times a power of two, up to 8 m).
    NoLevel(f64),
}

impl fmt::Display for PlaceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PlaceError::Io(p, e) => write!(f, "{}: {e}", p.display()),
            PlaceError::Pcd(p, e) => write!(f, "{}: {e}", p.display()),
            PlaceError::Voxels(p, e) => write!(f, "{}: {e}", p.display()),
            PlaceError::NoLevel(side) => {
                write!(
                    f,
                    "a {side} m cube is no level: 0.125 m times 1, 2, 4 ... 64"
                )
            }
        }
    }
}

impl std::error::Error for PlaceError {}

/// A place map's points baked: each into `level` (0 to 2), carried up to level 6.
#[must_use]
pub fn bake(points: &[[f64; 3]], level: Level) -> VoxelMap {
    let mut map = VoxelMap::new(voxel_map_core::Grid::default(), Rings::only(level));
    map.insert_cloud(points, [0.0; 3], 0);
    map
}

/// What a bake did.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Baked {
    /// Chunk files written.
    pub chunks: usize,
    /// Points read.
    pub points: usize,
    /// Voxels written, every level.
    pub voxels: usize,
    /// Bytes written.
    pub bytes: u64,
}

/// Bake every `ndt/i_j.pcd` of the RavenTiles map at `chunks` into `voxels/i_j.bin` (each
/// point into `level`, carried up; the levels from `keep` up written), and
/// list the layer in `chunks.yaml` (`voxels: N` under `layers:`, as `tools/map_cells.py`
/// does: a reader that doesn't know it skips it).
///
/// # Errors
///
/// [`PlaceError`] for a file that can't be read or written.
pub fn bake_ndt(chunks: &Path, level: Level, keep: Level) -> Result<Baked, PlaceError> {
    let from = chunks.join("ndt");
    let to = chunks.join(LAYER);
    fs::create_dir_all(&to).map_err(|e| PlaceError::Io(to.clone(), e))?;
    let mut done = Baked::default();
    let entries = fs::read_dir(&from).map_err(|e| PlaceError::Io(from.clone(), e))?;
    let mut names: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "pcd"))
        .collect();
    names.sort();
    for path in names {
        let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
            continue;
        };
        let file = File::open(&path).map_err(|e| PlaceError::Io(path.clone(), e))?;
        let points: Vec<[f64; 3]> = pcd::read(BufReader::new(file))
            .map_err(|e| PlaceError::Pcd(path.clone(), e.to_string()))?
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect();
        let map = bake(&points, level);
        // A chunk's points make voxels in that chunk only: the grids share their origin. A
        // hall's one ndt.pcd makes every chunk it covers.
        let wrote = write_layer(&map, &to, keep)?;
        done.voxels += wrote.voxels;
        done.bytes += wrote.bytes;
        done.chunks += if stem == "ndt" { wrote.chunks } else { 1 };
        done.points += points.len();
    }
    list_layer(&chunks.join("chunks.yaml"), done.chunks)?;
    Ok(done)
}

/// The finest level a `voxels/` layer keeps: the lowest level in its first file (`voxel-bake`'s
/// `keep`: the campus's is 3). `None` with no file.
///
/// # Errors
///
/// [`PlaceError`] for a folder or file that can't be read.
pub fn kept_level(dir: &Path) -> Result<Option<Level>, PlaceError> {
    let entries = match fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(PlaceError::Io(dir.to_path_buf(), e)),
    };
    let mut files: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "bin"))
        .collect();
    files.sort();
    for path in files {
        let file = File::open(&path).map_err(|e| PlaceError::Io(path.clone(), e))?;
        let voxels = file::read(&mut BufReader::new(file))
            .map_err(|e| PlaceError::Voxels(path.clone(), e))?;
        if let Some(level) = voxels.iter().map(|(k, _)| k.level).min() {
            return Ok(Some(level));
        }
    }
    Ok(None)
}

/// The `voxels/` files (their chunks, `voxels/i_j.bin`) a box of the map frame touches:
/// the voxel map's own 64 m chunks, on its grid ([`voxel_map_core::Grid::default`]), which
/// is the campus's tiles grid; a folder on another grid is cut differently.
#[must_use]
pub fn chunks_over(min: [f64; 2], max: [f64; 2]) -> Vec<file::ChunkKey> {
    let grid = voxel_map_core::Grid::default();
    let chunk = |p: [f64; 2]| {
        grid.voxel_at([p[0], p[1], 0.0], Level::COARSEST)
            .map(file::chunk_of)
    };
    let (Some((i0, j0)), Some((i1, j1))) = (chunk(min), chunk(max)) else {
        return Vec::new();
    };
    (i0..=i1)
        .flat_map(|i| (j0..=j1).map(move |j| (i, j)))
        .collect()
}

/// A `voxels/` chunk's box in the map frame: (min, max).
#[must_use]
pub fn chunk_box(key: file::ChunkKey) -> ([f64; 2], [f64; 2]) {
    let origin = voxel_map_core::Grid::default().origin;
    let side = Level::COARSEST.block();
    let min = [
        origin[0] + f64::from(key.0) * side,
        origin[1] + f64::from(key.1) * side,
    ];
    (min, [min[0] + side, min[1] + side])
}

/// Make `voxels/i_j.bin` again for each chunk of `keys` from `points` (every NDT point of
/// those chunks, more is fine): the map joiner's step 3 (DQ11). `dir` is the `voxels/`
/// folder; every other chunk's file is left as it is. Each old file (and its `.gz`, `.br`)
/// is **removed before** the new one is written, so a file hard-linked to another folder
/// is never written through. A chunk left with no voxels loses its file. `chunks.yaml` is
/// not touched: the caller counts the layer.
///
/// # Errors
///
/// [`PlaceError::Io`] for a file that can't be removed or written.
pub fn rebake_chunks(
    dir: &Path,
    keys: &[file::ChunkKey],
    points: &[[f64; 3]],
    level: Level,
    keep: Level,
) -> Result<Baked, PlaceError> {
    fs::create_dir_all(dir).map_err(|e| PlaceError::Io(dir.to_path_buf(), e))?;
    let mut by = by_chunk(&bake(points, level), keep);
    let mut done = Baked {
        points: points.len(),
        ..Baked::default()
    };
    for &key in keys {
        let out = dir.join(format!("{}_{}.bin", key.0, key.1));
        for path in [out.clone(), packed(&out, "gz"), packed(&out, "br")] {
            match fs::remove_file(&path) {
                Ok(()) => {}
                Err(e) if e.kind() == io::ErrorKind::NotFound => {}
                Err(e) => return Err(PlaceError::Io(path, e)),
            }
        }
        // Only this chunk's voxels: a neighbour's file is never replaced from here.
        let Some(voxels) = by.remove(&key) else {
            continue;
        };
        let mut w = BufWriter::new(File::create(&out).map_err(|e| PlaceError::Io(out.clone(), e))?);
        file::write(&mut w, voxels.iter().map(|(k, s)| (*k, s)))
            .and_then(|()| w.flush())
            .map_err(|e| PlaceError::Io(out.clone(), e))?;
        done.voxels += voxels.len();
        done.bytes += fs::metadata(&out).map_or(0, |m| m.len());
        done.chunks += 1;
    }
    Ok(done)
}

fn packed(path: &Path, ext: &str) -> PathBuf {
    let mut name = path.as_os_str().to_owned();
    name.push(format!(".{ext}"));
    PathBuf::from(name)
}

/// Write `map`'s voxels from level `keep` up into `dir` (a `voxels/` layer), one
/// `i_j.bin` a chunk; a chunk's file is replaced whole. `points` stays 0.
///
/// # Errors
///
/// [`PlaceError::Io`] for a file that can't be written.
pub fn write_layer(map: &VoxelMap, dir: &Path, keep: Level) -> Result<Baked, PlaceError> {
    fs::create_dir_all(dir).map_err(|e| PlaceError::Io(dir.to_path_buf(), e))?;
    let mut done = Baked::default();
    for (key, voxels) in by_chunk(map, keep) {
        let out = dir.join(format!("{}_{}.bin", key.0, key.1));
        let mut w = BufWriter::new(File::create(&out).map_err(|e| PlaceError::Io(out.clone(), e))?);
        file::write(&mut w, voxels.iter().map(|(k, s)| (*k, s)))
            .and_then(|()| w.flush())
            .map_err(|e| PlaceError::Io(out.clone(), e))?;
        done.voxels += voxels.len();
        done.bytes += fs::metadata(&out).map_or(0, |m| m.len());
        done.chunks += 1;
    }
    Ok(done)
}

/// A room's passes baked ([`voxel_map_core::bake_room`]) into `dir`, every level from the
/// passes' up, the old files gone first (a new bake replaces the room). What it kept: still
/// voxels, let go, and the files.
///
/// # Errors
///
/// [`PlaceError::Io`] for a file that can't be removed or written; `Ok(None)` with no
/// pass to bake.
pub fn bake_room(
    passes: &[RoomPass],
    level: Level,
    dir: &Path,
) -> Result<Option<(BakedRoom, Baked)>, PlaceError> {
    let Some(room) = voxel_map_core::bake_room(passes) else {
        return Ok(None);
    };
    if let Ok(old) = fs::read_dir(dir) {
        for path in old.filter_map(Result::ok).map(|e| e.path()) {
            if path.extension().is_some_and(|x| x == "bin") {
                fs::remove_file(&path).map_err(|e| PlaceError::Io(path.clone(), e))?;
            }
        }
    }
    let wrote = write_layer(&room.map, dir, level)?;
    Ok(Some((room, wrote)))
}

/// Every voxel of `map` from level `keep` up, chunk by chunk, each chunk's in key order.
fn by_chunk(map: &VoxelMap, keep: Level) -> BTreeMap<file::ChunkKey, Vec<(VoxelKey, Stats)>> {
    let mut out: BTreeMap<file::ChunkKey, Vec<(VoxelKey, Stats)>> = BTreeMap::new();
    for level in Level::all().filter(|l| *l >= keep) {
        for (key, stats) in map.each(level) {
            out.entry(file::chunk_of(key))
                .or_default()
                .push((key, *stats));
        }
    }
    for voxels in out.values_mut() {
        voxels.sort_by_key(|(k, _)| *k);
    }
    out
}

/// `chunks.yaml`'s `layers:` with `voxels: count` (added, or its number changed).
fn list_layer(yaml: &Path, count: usize) -> Result<(), PlaceError> {
    let Ok(text) = fs::read_to_string(yaml) else {
        // No manifest (a bare folder): nothing to list.
        return Ok(());
    };
    let line = format!("  {LAYER}: {count}");
    let mut lines: Vec<String> = text.lines().map(str::to_owned).collect();
    if let Some(at) = lines
        .iter()
        .position(|l| l.trim_start().starts_with(&format!("{LAYER}:")))
    {
        lines[at] = line;
    } else if let Some(at) = lines.iter().position(|l| l.trim_end() == "layers:") {
        let end = lines[at + 1..]
            .iter()
            .position(|l| !l.starts_with("  "))
            .map_or(lines.len(), |n| at + 1 + n);
        lines.insert(end, line);
    } else {
        lines.push("layers:".into());
        lines.push(line);
    }
    fs::write(yaml, lines.join("\n") + "\n").map_err(|e| PlaceError::Io(yaml.to_path_buf(), e))
}

/// The level whose voxels are `side` m cubes.
///
/// # Errors
///
/// [`PlaceError::NoLevel`] if none is.
pub fn level_for(side: f64) -> Result<Level, PlaceError> {
    Level::all()
        .find(|l| (l.voxel() - side).abs() < 1e-9)
        .ok_or(PlaceError::NoLevel(side))
}

/// NDT's cubes of `side` m from the map's level of that size: each voxel's points, mean
/// and covariance, on NDT's own grid (from 0, not the map's origin: they line up, the
/// origin being a whole number of cubes away).
///
/// # Errors
///
/// [`PlaceError::NoLevel`] for a side that is no level, or a grid that doesn't line up.
pub fn ndt_cubes(map: &VoxelMap, side: f64, settings: &MapSettings) -> Result<CubeMap, PlaceError> {
    let level = level_for(side)?;
    let shift = map.grid.origin.map(|o| o / side);
    if shift.iter().any(|s| (s - s.round()).abs() > 1e-9) {
        return Err(PlaceError::NoLevel(side));
    }
    #[expect(
        clippy::cast_possible_truncation,
        reason = "a whole number of cubes, checked just above; the origin is near 0"
    )]
    let shift = shift.map(|s| s.round() as i32);
    let curves = map.each(level).filter_map(|(key, s)| {
        let mean = s.mean(map.grid.centre(key))?;
        let c = s.covariance()?;
        let covariance = Matrix3::new(c[0], c[1], c[2], c[1], c[3], c[4], c[2], c[4], c[5]);
        let at = [0, 1, 2].map(|a| key.at[a] + shift[a]);
        Some((
            at,
            usize::try_from(s.n).unwrap_or(usize::MAX),
            Vector3::new(mean[0], mean[1], mean[2]),
            covariance,
        ))
    });
    Ok(CubeMap::from_curves(side, curves, settings))
}

/// NDT's matcher on the map: a cube map for each side (biggest first, as `cubes:=`).
///
/// # Errors
///
/// [`PlaceError::NoLevel`] for a side that is no level.
pub fn matcher(
    map: &VoxelMap,
    sides: &[f64],
    settings: impl Fn(f64) -> MapSettings,
    matching: MatchSettings,
) -> Result<Matcher, PlaceError> {
    let maps = sides
        .iter()
        .map(|&side| ndt_cubes(map, side, &settings(side)))
        .collect::<Result<Vec<_>, _>>()?;
    Matcher::from_maps(maps, matching).map_err(|_| PlaceError::NoLevel(f64::NAN))
}

/// The `voxels/` chunks round the car: the 3 x 3, read as the car crosses a chunk's edge.
#[derive(Debug)]
pub struct ChunkedVoxels {
    dir: PathBuf,
    grid: Grid,
    store: Store<Vec<(VoxelKey, Stats)>>,
}

impl ChunkedVoxels {
    /// The layer at `dir` (`.../chunks/voxels`) on `grid`, nothing loaded yet.
    #[must_use]
    pub fn new(dir: &Path, grid: Grid) -> Self {
        Self {
            dir: dir.to_path_buf(),
            grid,
            store: Store::new(),
        }
    }

    /// Load the 3 x 3 chunks round `car` (x, y in the map frame); true if they changed.
    ///
    /// # Errors
    ///
    /// [`PlaceError`] for a chunk's file that can't be read (a missing one is empty).
    pub fn update(&mut self, car: [f64; 2]) -> Result<bool, PlaceError> {
        let want: BTreeMap<ChunkKey, Detail> =
            map_chunks::wanted(&self.grid, FlatPoint::new(car[0], car[1]), &[], 0.0)
                .into_keys()
                .map(|key| (key, Detail::Fine))
                .collect();
        let dir = &self.dir;
        let changes = self.store.update(&want, |key, _| read_chunk(dir, key))?;
        Ok(!(changes.loaded.is_empty() && changes.dropped.is_empty()))
    }

    /// The loaded chunks as one map.
    #[must_use]
    pub fn map(&self) -> VoxelMap {
        let mut map = VoxelMap::new(voxel_map_core::Grid::default(), Rings::only(BAKE_LEVEL));
        for (key, _) in self.store.loaded() {
            if let Some((_, voxels)) = self.store.get(key) {
                map.load(voxels.iter().copied());
            }
        }
        map
    }

    /// The chunks loaded.
    pub fn loaded(&self) -> impl Iterator<Item = ChunkKey> + '_ {
        self.store.loaded().map(|(key, _)| key)
    }
}

/// One chunk's voxels: none if it has no file.
fn read_chunk(dir: &Path, key: ChunkKey) -> Result<Vec<(VoxelKey, Stats)>, PlaceError> {
    let path = dir.join(format!("{}_{}.bin", key.i, key.j));
    match File::open(&path) {
        Ok(f) => file::read(&mut BufReader::new(f)).map_err(|e| PlaceError::Voxels(path, e)),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(Vec::new()),
        Err(e) => Err(PlaceError::Io(path, e)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ndt_core::Point;

    /// A room's walls and floor, points every 5 cm.
    fn room() -> Vec<[f64; 3]> {
        let mut points = Vec::new();
        for i in 0..200 {
            for j in 0..40 {
                let (a, b) = (f64::from(i) * 0.05, f64::from(j) * 0.05);
                points.push([a, 0.02 * b, 0.0]); // floor, gently sloped
                points.push([a, 6.0, b]); // a wall along x
                points.push([0.0, a * 0.6, b]); // a wall along y
            }
        }
        points
    }

    #[test]
    fn ndt_cubes_from_the_map_equal_those_from_the_points() {
        let points = room();
        let map = bake(&points, BAKE_LEVEL);
        let nalg: Vec<Point> = points
            .iter()
            .map(|p| Point::new(p[0], p[1], p[2]))
            .collect();
        for side in [4.0, 2.0, 1.0] {
            let settings = MapSettings::with_cube(side);
            let from_points = CubeMap::build(&nalg, &settings).expect("cubes");
            let from_map = ndt_cubes(&map, side, &settings).expect("a level");
            assert_eq!(from_map.len(), from_points.len(), "{side} m");
            for p in &nalg {
                let (a, b) = (from_points.get(p), from_map.get(p));
                match (a, b) {
                    (Some(a), Some(b)) => {
                        assert_eq!(a.points, b.points);
                        assert!((a.mean - b.mean).norm() < 1e-9, "{side} m mean");
                        assert!(
                            (a.covariance - b.covariance).norm() < 1e-9,
                            "{side} m covariance"
                        );
                    }
                    (None, None) => {}
                    _ => panic!("{side} m: a cube in one map only at {p:?}"),
                }
            }
        }
        assert!(matches!(level_for(3.0), Err(PlaceError::NoLevel(_))));
    }

    /// A fresh folder under the system's temp folder.
    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("voxel-place-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("a temp folder");
        dir
    }

    fn write_pcd(path: &Path, points: &[[f64; 3]]) {
        let points: Vec<Point> = points
            .iter()
            .map(|p| Point::new(p[0], p[1], p[2]))
            .collect();
        let mut bytes = Vec::new();
        pcd::write(&mut bytes, &points).expect("pcd");
        fs::create_dir_all(path.parent().expect("a folder")).expect("ndt/");
        fs::write(path, bytes).expect("written");
    }

    #[test]
    fn a_chunk_baked_again_alone_never_through_a_hard_link() {
        // Chunk (0, 0) starts at the campus origin, -900 m.
        let at = |p: [f64; 3]| [p[0] - 880.0, p[1] - 880.0, p[2]];
        let room: Vec<[f64; 3]> = room().into_iter().map(at).collect();
        assert_eq!(chunks_over([-880.0, -880.0], [-870.0, -870.0]), [(0, 0)]);
        assert_eq!(
            chunks_over([-840.0, -880.0], [-830.0, -870.0]),
            [(0, 0), (1, 0)]
        );
        assert_eq!(chunk_box((1, 0)), ([-836.0, -900.0], [-772.0, -836.0]));
        let dir = scratch("rebake");
        let (old, new) = (dir.join("old"), dir.join("new"));
        write_pcd(&old.join("ndt/0_0.pcd"), &room);
        write_pcd(&old.join("ndt/1_0.pcd"), &[[-820.0, -880.0, 1.0]]);
        let keep = Level::new(3).expect("level 3");
        bake_ndt(&old, BAKE_LEVEL, keep).expect("baked");
        assert_eq!(kept_level(&old.join(LAYER)).expect("read"), Some(keep));
        // The new folder: hard links, then its chunk (0, 0) changed.
        for sub in ["ndt", LAYER] {
            fs::create_dir_all(new.join(sub)).expect("folder");
            for e in fs::read_dir(old.join(sub))
                .expect("listed")
                .filter_map(Result::ok)
            {
                fs::hard_link(e.path(), new.join(sub).join(e.file_name())).expect("linked");
            }
        }
        let before = fs::read(old.join(LAYER).join("0_0.bin")).expect("old voxels");
        let half: Vec<[f64; 3]> = room.iter().copied().step_by(2).collect();
        // Given the points of both chunks, only (0, 0) is written.
        let mut given = half.clone();
        given.push([-820.0, -880.0, 1.0]);
        let done =
            rebake_chunks(&new.join(LAYER), &[(0, 0)], &given, BAKE_LEVEL, keep).expect("rebaked");
        assert_eq!(done.chunks, 1);
        // The old folder's file is as it was; the new one is the half's own bake.
        assert_eq!(
            fs::read(old.join(LAYER).join("0_0.bin")).expect("old"),
            before
        );
        let mut fresh = Vec::new();
        let by = by_chunk(&bake(&half, BAKE_LEVEL), keep);
        let mine = by.get(&(0, 0)).expect("voxels");
        file::write(&mut fresh, mine.iter().map(|(k, s)| (*k, s))).expect("bytes");
        assert_eq!(
            fs::read(new.join(LAYER).join("0_0.bin")).expect("new"),
            fresh
        );
        // The chunk beside is still the same file.
        assert_eq!(
            fs::read(new.join(LAYER).join("1_0.bin")).expect("beside"),
            fs::read(old.join(LAYER).join("1_0.bin")).expect("beside")
        );
        // A chunk with no points left loses its voxels.
        rebake_chunks(&new.join(LAYER), &[(1, 0)], &half, BAKE_LEVEL, keep).expect("rebaked");
        assert!(!new.join(LAYER).join("1_0.bin").exists());
        assert!(old.join(LAYER).join("1_0.bin").exists());
        let _ = fs::remove_dir_all(&dir);
    }
}
