//! The map joiner: one area's map from drives put into a **new** copy of the tiles, inside
//! the area's footprint only (`docs/designs/2026-12-15_map-joiner.md`, `docs/map-tiles.md`).
//!
//! ```text
//!  maps/campus/chunks-6/ ──hard links──▶ maps/campus/chunks-7/   (a NEW folder)
//!  the area's map (map-area):                  │ inside the footprint only:
//!    ndt.pcd       ─────────────────────────▶  ├── ndt/      the drives' points; the guess
//!                                              │             kept where the drives saw nothing
//!    map2d.pgm/.yaml ───────────────────────▶  ├── fine/, coarse/   the drives' 2D map
//!    labels.yaml (source: person) ──────────▶  ├── objects/  added, source: passes
//!                                              ├── cells/    the changed chunks' removed:
//!                                              │             remade by map_cells.py --chunks
//!                                              ├── voxels/   the changed chunks' made again
//!                                              │             from the new ndt/ (voxel-place)
//!                                              └── chunks.yaml   a joined: record added
//! ```
//!
//! | Rule | Why |
//! |---|---|
//! | first lined up on the areas already joined round it ([`lineup`]); refused over 2 m, 3° or a 0.3 m fit | GPS can be metres off; the guess is no reference |
//! | every file is a hard link to the folder joined from; a changed file is unlinked first | the folder it came from is never written; a join costs megabytes |
//! | a guessed point inside the footprint goes only where the drives **saw** ([`AreaMap::saw`]) | no hole where a parked van hid a wall |
//! | the seam: both kept 1 m each side of the outline when the fit is under 0.1 m, else a hard cut | no hole in NDT, and no doubled wall |
//! | a second join of an area replaces the first's points and `source: passes` objects there | the newest drives win |
//! | the `.gz`/`.br` beside a changed or removed file go | `tools/views_assets.py` makes them again |
//! | the folder is written as `.<name>.part`, then renamed | no reader sees half a join |

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::fmt;
use std::fs::{self, File};
use std::io;
use std::path::{Path, PathBuf};

use map_chunks::files::{read_chunk, write_chunk, LoadedMap};
use map_chunks::{ChunkKey, Detail, Grid, OccupancyChunk, Point, UNKNOWN};
use serde::{Deserialize, Serialize};

use crate::items::{cut_objects, map_yaml, ObjectsFile, ITEMS_VERSION};
use crate::manifest::FILE;
use crate::write::yaml;
use crate::{Layer, Manifest, Object, ObjectClass, ObjectSource, TileError};

pub mod footprint;
pub mod lineup;

pub use footprint::{Footprint, Shape, WIDEN_M};
pub use lineup::{line_up, LineUp, LinedUp, OnGuess};

/// The seam's half width (m): with a good fit, both maps are kept this far each side of
/// the footprint's outline.
pub const SEAM_M: f64 = 1.0;

/// The fit (m) under which the seam keeps both maps; over it, the cut is hard.
pub const SEAM_FIT_M: f64 = 0.1;

/// The side (m) of the columns the drives' points mark as seen ([`AreaMap::saw`]).
pub const SEEN_COLUMN_M: f64 = 1.0;

/// The approval file a join's folder gets later (the editor's Approve): never copied.
pub use crate::link::APPROVAL;

/// Why a join couldn't be made.
#[derive(Debug)]
pub enum JoinError {
    /// The tiles couldn't be read or written.
    Tiles(TileError),
    /// A file couldn't be read or written.
    Io(PathBuf, io::Error),
    /// A file isn't what it should be.
    Bad(PathBuf, String),
    /// The folder to write is already there: a join never writes over one.
    Exists(PathBuf),
    /// The area map doesn't line up on the joined areas round it: nothing written.
    Refused(String),
}

impl fmt::Display for JoinError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Tiles(e) => write!(f, "{e}"),
            Self::Io(path, e) => write!(f, "{}: {e}", path.display()),
            Self::Bad(path, why) => write!(f, "{}: {why}", path.display()),
            Self::Exists(path) => write!(
                f,
                "{} is there already: a join never writes over a folder",
                path.display()
            ),
            Self::Refused(why) => write!(f, "refused, nothing written: {why}"),
        }
    }
}

impl std::error::Error for JoinError {}

impl From<TileError> for JoinError {
    fn from(e: TileError) -> Self {
        Self::Tiles(e)
    }
}

fn io_at(path: &Path) -> impl FnOnce(io::Error) -> JoinError + '_ {
    move |e| JoinError::Io(path.to_path_buf(), e)
}

/// A move in the map frame: turned by `yaw_deg` about `about`, then slid by `x_m`, `y_m`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Moved {
    /// m.
    pub x_m: f64,
    /// m.
    pub y_m: f64,
    /// Degrees, counter-clockwise.
    pub yaw_deg: f64,
    /// The point it turns about (m, map frame): the area's middle, so a turn doesn't swing
    /// an area far from the map's origin by metres.
    pub about: [f64; 2],
}

impl Moved {
    /// No move.
    #[must_use]
    pub fn none(about: Point) -> Self {
        Self {
            x_m: 0.0,
            y_m: 0.0,
            yaw_deg: 0.0,
            about: [about.x, about.y],
        }
    }

    /// How far it slides (m).
    #[must_use]
    pub fn distance(&self) -> f64 {
        self.x_m.hypot(self.y_m)
    }

    /// Where `p` goes.
    #[must_use]
    pub fn apply(&self, p: Point) -> Point {
        let (s, c) = self.yaw_deg.to_radians().sin_cos();
        let (u, v) = (p.x - self.about[0], p.y - self.about[1]);
        Point::new(
            self.about[0] + self.x_m + c * u - s * v,
            self.about[1] + self.y_m + s * u + c * v,
        )
    }

    /// Where a point that went to `p` came from.
    #[must_use]
    pub fn undo(&self, p: Point) -> Point {
        let (s, c) = self.yaw_deg.to_radians().sin_cos();
        let (u, v) = (
            p.x - self.about[0] - self.x_m,
            p.y - self.about[1] - self.y_m,
        );
        Point::new(self.about[0] + c * u + s * v, self.about[1] - s * u + c * v)
    }

    /// A 3D point moved (its height kept).
    #[must_use]
    pub fn apply_3d(&self, p: &ndt_core::Point) -> ndt_core::Point {
        let q = self.apply(Point::new(p.x, p.y));
        ndt_core::Point::new(q.x, q.y, p.z)
    }

    /// Rounded for the record: millimetres and thousandths of a degree.
    #[must_use]
    pub fn rounded(&self) -> Self {
        let r = |v: f64, k: f64| (v * k).round() / k;
        Self {
            x_m: r(self.x_m, 1e3),
            y_m: r(self.y_m, 1e3),
            yaw_deg: r(self.yaw_deg, 1e3),
            about: self.about.map(|v| r(v, 1e3)),
        }
    }
}

/// One join, as `chunks.yaml`'s `joined:` keeps it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Joined {
    /// The area's id (`lot:P4`, `road:<name>:<n>`).
    pub area: String,
    /// The drives its map was made from (their folder names).
    #[serde(default)]
    pub drives: Vec<String>,
    /// Its footprint: where this join changed the map (a later join lines up on it).
    pub footprint: Footprint,
    /// What it was lined up on: the joined areas round it, or GPS alone.
    #[serde(default)]
    pub lined_up: LinedUp,
    /// The move applied to the area's map before the cut (none with GPS alone).
    pub moved: Moved,
    /// The mean distance (m) from the moved points to the joined areas' round it, when
    /// it was lined up on them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fit_m: Option<f64>,
    /// With GPS alone: NDT's match onto the OpenStreetMap guess, recorded, **not applied**
    /// (the join view's yellow warning).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on_guess: Option<OnGuess>,
    /// When it was joined (UTC, `2026-12-21T15:02Z`).
    pub baked: String,
    /// The folder it was joined into (its name).
    pub from: String,
}

/// What a label is, as `labels.yaml` says (map-edit's `labels.rs`; the fields a join reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LabelSource {
    /// A person drew it or relabelled it in the editor: checked.
    #[default]
    Person,
    /// The camera's detector: not checked.
    Camera,
    /// Occupancy across passes (`map-area`): not checked.
    Passes,
}

/// A label's box.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct Region {
    /// Its middle (m).
    pub centre_m: [f64; 2],
    /// Its sides (m).
    pub size_m: [f64; 2],
    /// Its turn (rad).
    #[serde(default)]
    pub yaw_rad: f64,
}

/// A label's heights.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct Band {
    /// m.
    pub min_m: f64,
    /// m.
    pub max_m: f64,
}

/// One label of `labels.yaml`.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Label {
    /// What it is.
    pub class: ObjectClass,
    /// Where.
    pub region: Region,
    /// Which heights.
    #[serde(default)]
    pub band: Option<Band>,
    /// Who made it.
    #[serde(default)]
    pub source: LabelSource,
}

impl Label {
    /// Its box's corners.
    #[must_use]
    pub fn corners(&self) -> [Point; 4] {
        let r = &self.region;
        let (s, c) = r.yaw_rad.sin_cos();
        let (hx, hy) = (r.size_m[0] / 2.0, r.size_m[1] / 2.0);
        [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
            .map(|(u, v)| Point::new(r.centre_m[0] + c * u - s * v, r.centre_m[1] + s * u + c * v))
    }
}

#[derive(Debug, Deserialize)]
struct LabelsFile {
    #[serde(default)]
    labels: Vec<Label>,
}

#[derive(Debug, Default, Deserialize)]
struct NdtYaml {
    #[serde(default)]
    drives: Vec<PathBuf>,
}

/// One area's map, as `map-area` writes it (`tools/map_area.py`), in the map frame.
#[derive(Debug, Clone)]
pub struct AreaMap {
    points: Vec<ndt_core::Point>,
    map2d: LoadedMap,
    labels: Vec<Label>,
    drives: Vec<String>,
}

impl AreaMap {
    /// Read `ndt.pcd`, `map2d.yaml` (and its `.pgm`), `labels.yaml` (if there) and the
    /// drives' names from `ndt.yaml` (if there).
    ///
    /// # Errors
    ///
    /// [`JoinError`]: a file missing or not what it should be.
    pub fn read(dir: &Path) -> Result<Self, JoinError> {
        let pcd = dir.join("ndt.pcd");
        let file = File::open(&pcd).map_err(io_at(&pcd))?;
        let points = ndt_core::pcd::read(io::BufReader::new(file))
            .map_err(|e| JoinError::Bad(pcd.clone(), e.to_string()))?;
        let map2d = map_chunks::files::read_map(&dir.join("map2d.yaml"))
            .map_err(|e| JoinError::Bad(dir.join("map2d.yaml"), e.to_string()))?;
        let labels = match read_optional(&dir.join("labels.yaml"))? {
            Some(text) => {
                map_yaml::<LabelsFile>(&text)
                    .map_err(|e| JoinError::Bad(dir.join("labels.yaml"), e.to_string()))?
                    .labels
            }
            None => Vec::new(),
        };
        let drives = match read_optional(&dir.join("ndt.yaml"))? {
            Some(text) => map_yaml::<NdtYaml>(&text)
                .map_err(|e| JoinError::Bad(dir.join("ndt.yaml"), e.to_string()))?
                .drives
                .iter()
                .filter_map(|d| d.file_name()?.to_str().map(str::to_owned))
                .collect(),
            None => Vec::new(),
        };
        Ok(Self {
            points,
            map2d,
            labels,
            drives,
        })
    }

    /// NDT's points.
    #[must_use]
    pub fn points(&self) -> &[ndt_core::Point] {
        &self.points
    }

    /// The labels.
    #[must_use]
    pub fn labels(&self) -> &[Label] {
        &self.labels
    }

    /// The drives it was made from.
    #[must_use]
    pub fn drives(&self) -> &[String] {
        &self.drives
    }

    /// The 2D map's cell under `p` (in the area map's own frame): `None` outside it.
    #[must_use]
    pub fn cell_at(&self, p: Point) -> Option<i8> {
        let m = &self.map2d;
        let res = m.yaml.resolution;
        let col = ((p.x - m.yaml.origin[0]) / res).floor();
        let row = ((p.y - m.yaml.origin[1]) / res).floor();
        let inside = |v: f64, n: usize| v >= 0.0 && v < n as f64;
        (inside(col, m.width) && inside(row, m.height))
            .then(|| m.data[row as usize * m.width + col as usize])
    }

    /// Did the drives **see** the column at `p` (in the area map's own frame)? Yes if the
    /// 2D map's cell there is known (taken, or free: a ray went through it), or if one of
    /// NDT's points stands in its [`SEEN_COLUMN_M`] column (heights the 2D map's band
    /// leaves out). Where they saw nothing, the guess stays.
    #[must_use]
    pub fn saw(&self, columns: &HashSet<(i64, i64)>, p: Point) -> bool {
        columns.contains(&column(p)) || self.cell_at(p).is_some_and(|v| v != UNKNOWN)
    }

    /// The columns NDT's points stand in, for [`AreaMap::saw`].
    #[must_use]
    pub fn columns(&self) -> HashSet<(i64, i64)> {
        self.points
            .iter()
            .map(|p| column(Point::new(p.x, p.y)))
            .collect()
    }
}

fn column(p: Point) -> (i64, i64) {
    (
        (p.x / SEEN_COLUMN_M).floor() as i64,
        (p.y / SEEN_COLUMN_M).floor() as i64,
    )
}

fn read_optional(path: &Path) -> Result<Option<String>, JoinError> {
    match fs::read_to_string(path) {
        Ok(text) => Ok(Some(text)),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(JoinError::Io(path.to_path_buf(), e)),
    }
}

/// A join to make.
#[derive(Debug)]
pub struct Join<'a> {
    /// The tiles joined from (never written).
    pub source: &'a Path,
    /// The new folder (must not be there).
    pub out: &'a Path,
    /// The area's id.
    pub area: &'a str,
    /// Its footprint.
    pub footprint: &'a Footprint,
    /// Its map.
    pub map: &'a AreaMap,
    /// When (UTC), for the record ([`utc_stamp`]).
    pub baked: String,
}

/// What a join did.
#[derive(Debug, Clone)]
pub struct Report {
    /// The record added to `chunks.yaml`.
    pub record: Joined,
    /// Each layer's folder and how many of its files were written or removed.
    pub changed: BTreeMap<String, usize>,
    /// The chunks whose `cells/` file was removed: `map_cells.py --chunks` remakes them.
    pub cells_to_remake: BTreeSet<ChunkKey>,
    /// The `voxels/` files made again from the new `ndt/` (or removed, left empty): the
    /// voxel map's own chunks (`voxels/i_j.bin`).
    pub voxels_remade: BTreeSet<(i32, i32)>,
}

/// The folder a join writes, beside the tiles: `chunks-<n+1>`, `n` the highest already
/// there (none: `chunks-1`).
///
/// # Errors
///
/// [`JoinError::Io`] if the tiles' folder can't be found or its parent read.
pub fn next_folder(tiles: &Path) -> Result<PathBuf, JoinError> {
    let real = tiles.canonicalize().map_err(io_at(tiles))?;
    let parent = real
        .parent()
        .ok_or_else(|| JoinError::Bad(real.clone(), "no folder above it".into()))?;
    let highest = fs::read_dir(parent)
        .map_err(io_at(parent))?
        .filter_map(Result::ok)
        .filter_map(|e| {
            e.file_name()
                .to_str()?
                .strip_prefix("chunks-")?
                .parse::<u32>()
                .ok()
        })
        .max();
    Ok(parent.join(format!("chunks-{}", highest.map_or(1, |n| n + 1))))
}

/// Seconds since 1970 as `2026-12-21T15:02Z` (UTC).
#[must_use]
pub fn utc_stamp(seconds: u64) -> String {
    let days = (seconds / 86_400) as i64;
    let minutes = (seconds % 86_400) / 60;
    // Howard Hinnant's days-to-civil.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}Z",
        minutes / 60,
        minutes % 60
    )
}

/// Make the join: the new folder, written whole, then renamed into place.
///
/// # Errors
///
/// [`JoinError`]: the folder is there already, or a file can't be read or written.
pub fn join(job: &Join<'_>) -> Result<Report, JoinError> {
    if job.out.exists() {
        return Err(JoinError::Exists(job.out.to_path_buf()));
    }
    let source = job.source.canonicalize().map_err(io_at(job.source))?;
    let mut manifest = Manifest::read(&source)?;
    // Line up first: a refusal writes nothing.
    let earlier: Vec<&Footprint> = manifest.joined.iter().map(|j| &j.footprint).collect();
    let round = ring_points(&source, &manifest.grid, job.footprint)?;
    let lined =
        line_up(job.footprint, &earlier, &round, &job.map.points).map_err(JoinError::Refused)?;
    let (moved, fit, lined_up, on_guess) = match lined {
        LineUp::Joined { moved, fit_m } => (moved, Some(fit_m), LinedUp::JoinedAreas, None),
        LineUp::Gps { on_guess } => (
            Moved::none(job.footprint.middle()),
            None,
            LinedUp::Gps,
            on_guess.map(|g| OnGuess {
                moved: g.moved.rounded(),
                fit_m: (g.fit_m * 1e3).round() / 1e3,
            }),
        ),
    };
    let name = job
        .out
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| JoinError::Bad(job.out.to_path_buf(), "no folder name".into()))?;
    let part = job.out.with_file_name(format!(".{name}.part"));
    if part.exists() {
        fs::remove_dir_all(&part).map_err(io_at(&part))?;
    }
    let made = (|| {
        link_tree(&source, &part, true)?;
        let mut out = Out {
            dir: part.clone(),
            changed: BTreeMap::new(),
        };
        let cut = Cut {
            grid: manifest.grid,
            footprint: job.footprint,
            map: job.map,
            moved,
            seam: fit.is_some_and(|f| f < SEAM_FIT_M),
        };
        let ndt_changed = if manifest.has(Layer::Ndt) {
            cut.ndt(&mut out)?
        } else {
            BTreeSet::new()
        };
        for detail in [Detail::Fine, Detail::Coarse] {
            if manifest.has(layer_of(detail)) {
                cut.costmap(&mut out, detail)?;
            }
        }
        cut.objects(&mut out)?;
        let mut cells_to_remake = BTreeSet::new();
        if part.join("cells").is_dir() {
            for &key in &ndt_changed {
                if out.remove("cells", &part.join("cells").join(format!("{key}.bin")))? {
                    cells_to_remake.insert(key);
                }
            }
        }
        let voxels_remade = if part.join(voxel_place::LAYER).is_dir() {
            remake_voxels(&part, &manifest.grid, &ndt_changed, &mut out)?
        } else {
            BTreeSet::new()
        };
        recount(&mut manifest, &part, &out.changed);
        let record = Joined {
            area: job.area.to_owned(),
            drives: job.map.drives.clone(),
            footprint: job.footprint.clone(),
            lined_up,
            moved: moved.rounded(),
            fit_m: fit.map(|f| (f * 1e3).round() / 1e3),
            on_guess,
            baked: job.baked.clone(),
            from: source
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or_default()
                .to_owned(),
        };
        manifest.joined.push(record.clone());
        manifest.write(&part)?;
        Ok(Report {
            record,
            changed: out.changed,
            cells_to_remake,
            voxels_remade,
        })
    })();
    match made {
        Ok(report) => {
            fs::rename(&part, job.out).map_err(io_at(job.out))?;
            Ok(report)
        }
        Err(e) => {
            let _ = fs::remove_dir_all(&part);
            Err(e)
        }
    }
}

/// The tiles' NDT points in the chunks the ring round the footprint reaches.
fn ring_points(
    dir: &Path,
    grid: &Grid,
    footprint: &Footprint,
) -> Result<Vec<ndt_core::Point>, JoinError> {
    let mut points = Vec::new();
    for key in footprint.chunks_within(grid, lineup::RING_M) {
        let path = Layer::Ndt.path(dir, key);
        match File::open(&path) {
            Ok(file) => points.extend(
                ndt_core::pcd::read(io::BufReader::new(file))
                    .map_err(|e| JoinError::Bad(path.clone(), e.to_string()))?,
            ),
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(JoinError::Io(path, e)),
        }
    }
    Ok(points)
}

/// `voxels/` (DQ11): the voxel map's chunks the changed NDT chunks touch, made again from
/// every NDT point of the new folder over them (voxel-bake's library, at the finest level
/// the layer keeps). Its chunks are the voxel map's own (the campus's grid); on another
/// grid one may straddle two of the tiles' chunks, so the points come from each tile under it.
fn remake_voxels(
    dir: &Path,
    grid: &Grid,
    ndt_changed: &BTreeSet<ChunkKey>,
    out: &mut Out,
) -> Result<BTreeSet<(i32, i32)>, JoinError> {
    // A hair inside a chunk's far edge: on the same grid, a chunk touches only its own.
    const INSIDE_M: f64 = 1e-6;
    let layer = dir.join(voxel_place::LAYER);
    let bad = |e: voxel_place::PlaceError| JoinError::Bad(layer.clone(), e.to_string());
    let keep = voxel_place::kept_level(&layer)
        .map_err(bad)?
        .unwrap_or(voxel_place::BAKE_LEVEL);
    let size = grid.size();
    let targets: BTreeSet<(i32, i32)> = ndt_changed
        .iter()
        .flat_map(|&key| {
            let c = grid.corner(key);
            voxel_place::chunks_over([c.x, c.y], [c.x + size - INSIDE_M, c.y + size - INSIDE_M])
        })
        .collect();
    if targets.is_empty() {
        return Ok(targets);
    }
    let sources: BTreeSet<ChunkKey> = targets
        .iter()
        .flat_map(|&key| {
            let (min, max) = voxel_place::chunk_box(key);
            let (a, b) = (
                grid.key_at(Point::new(min[0], min[1])),
                grid.key_at(Point::new(max[0] - INSIDE_M, max[1] - INSIDE_M)),
            );
            (a.i..=b.i).flat_map(move |i| (a.j..=b.j).map(move |j| ChunkKey::new(i, j)))
        })
        .collect();
    let mut points = Vec::new();
    for key in sources {
        let path = Layer::Ndt.path(dir, key);
        match File::open(&path) {
            Ok(file) => points.extend(
                ndt_core::pcd::read(io::BufReader::new(file))
                    .map_err(|e| JoinError::Bad(path.clone(), e.to_string()))?
                    .iter()
                    .map(|p| [p.x, p.y, p.z]),
            ),
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(JoinError::Io(path, e)),
        }
    }
    let keys: Vec<(i32, i32)> = targets.iter().copied().collect();
    voxel_place::rebake_chunks(&layer, &keys, &points, voxel_place::BAKE_LEVEL, keep)
        .map_err(bad)?;
    for _ in &keys {
        out.count(voxel_place::LAYER);
    }
    Ok(targets)
}

fn layer_of(detail: Detail) -> Layer {
    match detail {
        Detail::Fine => Layer::Fine,
        Detail::Coarse => Layer::Coarse,
    }
}

/// Every file of `from` hard-linked into `to`, folder by folder; at the top, not the
/// manifest (written afresh), an approval (a new join is not approved) nor a lane save's
/// `edits.yaml` (the join's own record says what it was made from).
fn link_tree(from: &Path, to: &Path, top: bool) -> Result<(), JoinError> {
    fs::create_dir_all(to).map_err(io_at(to))?;
    for entry in fs::read_dir(from).map_err(io_at(from))? {
        let entry = entry.map_err(io_at(from))?;
        let name = entry.file_name();
        if top && (name == FILE || name == APPROVAL || name == crate::link::EDITS) {
            continue;
        }
        let (src, dst) = (entry.path(), to.join(&name));
        if entry.file_type().map_err(io_at(&src))?.is_dir() {
            link_tree(&src, &dst, false)?;
        } else {
            fs::hard_link(&src, &dst).map_err(io_at(&dst))?;
        }
    }
    Ok(())
}

/// The new folder's writer: a file is unlinked before it is written (never written
/// through a hard link), and its stale `.gz`/`.br` go with it.
struct Out {
    dir: PathBuf,
    changed: BTreeMap<String, usize>,
}

impl Out {
    fn unlink(path: &Path) -> Result<bool, JoinError> {
        for packed in ["gz", "br"] {
            let mut name = path.as_os_str().to_owned();
            name.push(format!(".{packed}"));
            match fs::remove_file(PathBuf::from(&name)) {
                Ok(()) => {}
                Err(e) if e.kind() == io::ErrorKind::NotFound => {}
                Err(e) => return Err(JoinError::Io(name.into(), e)),
            }
        }
        match fs::remove_file(path) {
            Ok(()) => Ok(true),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(false),
            Err(e) => Err(JoinError::Io(path.to_path_buf(), e)),
        }
    }

    fn count(&mut self, layer: &str) {
        *self.changed.entry(layer.to_owned()).or_default() += 1;
    }

    /// Write a chunk file afresh.
    fn put(&mut self, layer: &str, path: &Path, bytes: &[u8]) -> Result<(), JoinError> {
        Self::unlink(path)?;
        if let Some(folder) = path.parent() {
            fs::create_dir_all(folder).map_err(io_at(folder))?;
        }
        fs::write(path, bytes).map_err(io_at(path))?;
        self.count(layer);
        Ok(())
    }

    /// Remove a chunk file; whether it was there.
    fn remove(&mut self, layer: &str, path: &Path) -> Result<bool, JoinError> {
        let was = Self::unlink(path)?;
        if was {
            self.count(layer);
        }
        Ok(was)
    }
}

/// What the cut needs.
struct Cut<'a> {
    grid: Grid,
    footprint: &'a Footprint,
    map: &'a AreaMap,
    moved: Moved,
    seam: bool,
}

impl Cut<'_> {
    /// `ndt/`: returns the chunks whose file changed.
    fn ndt(&self, out: &mut Out) -> Result<BTreeSet<ChunkKey>, JoinError> {
        let flat = |p: &ndt_core::Point| Point::new(p.x, p.y);
        let columns = self.map.columns();
        let add_within = if self.seam { SEAM_M } else { 0.0 };
        let adds: Vec<ndt_core::Point> = self
            .map
            .points
            .iter()
            .map(|p| self.moved.apply_3d(p))
            .filter(|p| self.footprint.reach(flat(p)) <= add_within)
            .collect();
        let mut adds = ndt_core::chunks::split(&adds, &self.grid);
        let mut changed = BTreeSet::new();
        for key in self.footprint.chunks_within(&self.grid, SEAM_M) {
            let path = Layer::Ndt.path(&out.dir, key);
            let old = match File::open(&path) {
                Ok(file) => ndt_core::pcd::read(io::BufReader::new(file))
                    .map_err(|e| JoinError::Bad(path.clone(), e.to_string()))?,
                Err(e) if e.kind() == io::ErrorKind::NotFound => Vec::new(),
                Err(e) => return Err(JoinError::Io(path, e)),
            };
            let added = adds.remove(&key).unwrap_or_default();
            let mut kept: Vec<ndt_core::Point> = old
                .iter()
                .filter(|p| {
                    let reach = self.footprint.reach(flat(p));
                    reach > 0.0
                        || (self.seam && reach > -SEAM_M)
                        || !self.map.saw(&columns, self.moved.undo(flat(p)))
                })
                .copied()
                .collect();
            if added.is_empty() && kept.len() == old.len() {
                continue;
            }
            kept.extend(added);
            if kept.is_empty() {
                out.remove(Layer::Ndt.dir(), &path)?;
            } else {
                let mut bytes = Vec::new();
                ndt_core::pcd::write(&mut bytes, &kept).map_err(io_at(&path))?;
                out.put(Layer::Ndt.dir(), &path, &bytes)?;
            }
            changed.insert(key);
        }
        Ok(changed)
    }

    /// `fine/` or `coarse/`: the area's 2D map inside the footprint, each chunk cell the
    /// worst of the area's cells whose (moved) middles fall in it, as `chunk-map` cuts;
    /// a cell none fell in takes the area's cell under its middle. Where the area's map is
    /// unknown the old cell stays.
    fn costmap(&self, out: &mut Out, detail: Detail) -> Result<(), JoinError> {
        let grid = &self.grid;
        let m = &self.map.map2d;
        let res = m.yaml.resolution;
        let mut overlay: BTreeMap<ChunkKey, OccupancyChunk> = BTreeMap::new();
        for (index, &value) in m.data.iter().enumerate() {
            if value == UNKNOWN {
                continue;
            }
            let (col, row) = ((index % m.width) as f64, (index / m.width) as f64);
            let middle = self.moved.apply(Point::new(
                m.yaml.origin[0] + (col + 0.5) * res,
                m.yaml.origin[1] + (row + 0.5) * res,
            ));
            if !self.footprint.contains(middle) {
                continue;
            }
            let key = grid.key_at(middle);
            overlay
                .entry(key)
                .or_insert_with(|| OccupancyChunk::unknown(grid, key, detail))
                .mark(grid, middle, value);
        }
        // A chunk cell no middle fell in (the area's cells bigger than it, or turned past
        // it): the area's cell under its own middle, so the cut leaves no gaps.
        let side = grid.cells_per_side(detail);
        let cell = detail.cell();
        for key in self.footprint.chunks_within(grid, 0.0) {
            let corner = grid.corner(key);
            let chunk = overlay
                .entry(key)
                .or_insert_with(|| OccupancyChunk::unknown(grid, key, detail));
            for index in 0..side * side {
                if chunk.cells()[index] != UNKNOWN {
                    continue;
                }
                let middle = Point::new(
                    corner.x + ((index % side) as f64 + 0.5) * cell,
                    corner.y + ((index / side) as f64 + 0.5) * cell,
                );
                if !self.footprint.contains(middle) {
                    continue;
                }
                if let Some(value) = self.map.cell_at(self.moved.undo(middle)) {
                    if value != UNKNOWN {
                        chunk.mark(grid, middle, value);
                    }
                }
            }
        }
        let layer = layer_of(detail);
        for (key, over) in overlay {
            let old = read_chunk(&out.dir, grid, key, detail)
                .map_err(|e| JoinError::Bad(layer.path(&out.dir, key), e.to_string()))?
                .unwrap_or_else(|| OccupancyChunk::unknown(grid, key, detail));
            let cells = old
                .cells()
                .iter()
                .zip(over.cells())
                .map(|(&was, &now)| if now == UNKNOWN { was } else { now })
                .collect();
            let Some(new) = OccupancyChunk::from_cells(grid, key, detail, cells) else {
                continue;
            };
            if new == old {
                continue;
            }
            let path = layer.path(&out.dir, key);
            Out::unlink(&path)?;
            let folder = map_chunks::files::detail_dir(&out.dir, detail);
            fs::create_dir_all(&folder).map_err(io_at(&folder))?;
            write_chunk(&out.dir, &new).map_err(|e| JoinError::Bad(path, e.to_string()))?;
            out.count(layer.dir());
        }
        Ok(())
    }

    /// `objects/`: the labels a person checked, inside the footprint, added as
    /// `source: passes`, numbered on from the folder's highest id; an older join's
    /// `source: passes` objects there go.
    fn objects(&self, out: &mut Out) -> Result<(), JoinError> {
        let folder = out.dir.join(Layer::Objects.dir());
        let mut files: BTreeMap<ChunkKey, Vec<Object>> = BTreeMap::new();
        if folder.is_dir() {
            for entry in fs::read_dir(&folder).map_err(io_at(&folder))? {
                let path = entry.map_err(io_at(&folder))?.path();
                let Some(key) = path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .and_then(|n| n.strip_suffix(".yaml"))
                    .and_then(crate::parse_key)
                else {
                    continue;
                };
                let text = fs::read_to_string(&path).map_err(io_at(&path))?;
                let file: ObjectsFile =
                    map_yaml(&text).map_err(|e| JoinError::Bad(path.clone(), e.to_string()))?;
                files.insert(key, file.objects);
            }
        }
        let highest = files.values().flatten().map(|o| o.id).max().unwrap_or(0);
        let gone: BTreeSet<u64> = files
            .values()
            .flatten()
            .filter(|o| o.source == ObjectSource::Passes && self.footprint.contains(middle(o)))
            .map(|o| o.id)
            .collect();
        let new: Vec<Object> = self
            .map
            .labels
            .iter()
            .filter(|l| l.source == LabelSource::Person)
            .filter(|l| {
                let [x, y] = l.region.centre_m;
                self.footprint.contains(self.moved.apply(Point::new(x, y)))
            })
            .zip(highest + 1..)
            .map(|(l, id)| Object {
                id,
                class: l.class,
                ring: l
                    .corners()
                    .map(|p| {
                        let q = self.moved.apply(p);
                        [q.x, q.y]
                    })
                    .to_vec(),
                height_m: None,
                band_m: l.band.map(|b| [b.min_m, b.max_m]),
                source: ObjectSource::Passes,
            })
            .collect();
        if gone.is_empty() && new.is_empty() {
            return Ok(());
        }
        let mut added = cut_objects(&self.grid, &new);
        let affected: BTreeSet<ChunkKey> = files
            .iter()
            .filter(|(_, objects)| objects.iter().any(|o| gone.contains(&o.id)))
            .map(|(&key, _)| key)
            .chain(added.keys().copied())
            .collect();
        for key in affected {
            let mut objects: Vec<Object> = files
                .remove(&key)
                .unwrap_or_default()
                .into_iter()
                .filter(|o| !gone.contains(&o.id))
                .collect();
            objects.extend(added.remove(&key).unwrap_or_default());
            let path = Layer::Objects.path(&out.dir, key);
            if objects.is_empty() {
                out.remove(Layer::Objects.dir(), &path)?;
            } else {
                let file = ObjectsFile {
                    version: ITEMS_VERSION,
                    objects,
                };
                let text = yaml("The static objects touching this chunk", &file)
                    .map_err(|why| JoinError::Bad(path.clone(), why))?;
                out.put(Layer::Objects.dir(), &path, text.as_bytes())?;
            }
        }
        Ok(())
    }
}

/// An object's middle: the mean of its outline's points.
fn middle(o: &Object) -> Point {
    let n = o.ring.len().max(1) as f64;
    let (x, y) = o
        .ring
        .iter()
        .fold((0.0, 0.0), |(x, y), [px, py]| (x + px, y + py));
    Point::new(x / n, y / n)
}

/// The manifest's count for each layer whose files changed, counted again.
fn recount(manifest: &mut Manifest, dir: &Path, changed: &BTreeMap<String, usize>) {
    for name in changed.keys() {
        let folder = dir.join(name);
        match Layer::named(name) {
            Some(layer) => {
                let n = count_files(&folder, |f| f.ends_with(&format!(".{}", layer.extension())));
                manifest.layers.insert(layer, n);
            }
            None => {
                let n = count_files(&folder, |f| !f.ends_with(".gz") && !f.ends_with(".br"));
                manifest.skipped.insert(name.clone(), n);
            }
        }
    }
}

fn count_files(dir: &Path, wanted: impl Fn(&str) -> bool) -> usize {
    fs::read_dir(dir).map_or(0, |entries| {
        entries
            .filter_map(Result::ok)
            .filter(|e| e.file_name().to_str().is_some_and(&wanted))
            .count()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_move_and_its_undo() {
        let m = Moved {
            x_m: 1.0,
            y_m: -0.5,
            yaw_deg: 2.0,
            about: [100.0, 50.0],
        };
        let p = Point::new(110.0, 47.0);
        let back = m.undo(m.apply(p));
        assert!((back.x - p.x).abs() < 1e-9 && (back.y - p.y).abs() < 1e-9);
        // About its own point, a turn alone doesn't move that point.
        let turn = Moved {
            x_m: 0.0,
            y_m: 0.0,
            yaw_deg: 30.0,
            about: [100.0, 50.0],
        };
        assert_eq!(turn.apply(Point::new(100.0, 50.0)), Point::new(100.0, 50.0));
    }

    #[test]
    fn a_stamp_in_utc() {
        assert_eq!(utc_stamp(0), "1970-01-01T00:00Z");
        // 2026-12-21 15:02 UTC.
        assert_eq!(utc_stamp(1_797_865_320), "2026-12-21T15:02Z");
        assert_eq!(utc_stamp(951_782_400), "2000-02-29T00:00Z");
    }
}
