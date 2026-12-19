//! The lane layer: our own lane map, one YAML file per tile in a tiles folder's
//! `lanemap/` (the lane-map design, `docs/designs/2026-12-03_lane-map.md`).
//!
//! ```text
//!  <tiles>/chunks.yaml   layers.lanemap: how many files; next_id: the next new id
//!  <tiles>/lanemap/3_2.yaml
//!    version: 1
//!    lines: [{id, paint, points}]            solid, dashed, kerb, none
//!    lanes: [{id, left, right, reversed, next, left_lane, right_lane, opposite,
//!             dead_end, speed, stop, gives_way_to, road, kind}]
//!    stops: [{id, lanes, points}]
//! ```
//!
//! Lines, lanes and stop lines share **one id space**. Each item is written once, in its
//! **home tile**: the tile of its first point (a lane's: its `left` line's first stored
//! point). Nothing is cut at a tile's edge. A reader loads every file at start-up
//! ([`LaneLayer::load`]), and refuses a folder that is missing a file or has a bad one.
//!
//! The writer's rules (a diff shows one change per edit):
//!
//! | Rule | |
//! |---|---|
//! | order | lines, lanes, stops; each by id |
//! | keys | in the order of the design's table; a field at its default is left out |
//! | lines and stop lines | flow style, one a line |
//! | numbers | 3 decimals (1 mm), always a decimal point: at 1 cm three campus joins lost their pairing across the lane, their centre moved 6-12 cm |
//! | text | `road` and `kind` in double quotes (JSON's escapes) |

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

use serde::Deserialize;

use crate::{
    centre_line, Id, Lanelet, LaneletMap, Line, LineKind, Point, Rule, RuleKind, Segment, Sides,
};

/// The version of one tile's file this crate reads and writes.
pub const FILE_VERSION: u32 = 1;
/// The layer's folder in a tiles folder.
pub const FOLDER: &str = "lanemap";
/// The tiles folder's manifest.
pub const MANIFEST: &str = "chunks.yaml";

/// How a line is painted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Paint {
    /// A solid line: a lane change never crosses it.
    Solid,
    /// A dashed line: a lane change may cross it.
    Dashed,
    /// A kerb: never crossed, a hard bound.
    Kerb,
    /// No paint: a join through a junction; crossed freely.
    None,
}

impl Paint {
    /// Its word in the file.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Solid => "solid",
            Self::Dashed => "dashed",
            Self::Kerb => "kerb",
            Self::None => "none",
        }
    }

    /// The routing model's kind of line.
    #[must_use]
    pub fn kind(self) -> LineKind {
        match self {
            Self::Solid => LineKind::Paint { dashed: false },
            Self::Dashed => LineKind::Paint { dashed: true },
            Self::Kerb => LineKind::Curb,
            Self::None => LineKind::Virtual,
        }
    }

    /// The paint of a Lanelet2 line (a stop line or another kind: solid).
    #[must_use]
    pub fn of(kind: &LineKind) -> Self {
        match kind {
            LineKind::Paint { dashed: true } => Self::Dashed,
            LineKind::Curb => Self::Kerb,
            LineKind::Virtual => Self::None,
            LineKind::Paint { dashed: false } | LineKind::StopLine | LineKind::Other(_) => {
                Self::Solid
            }
        }
    }

    /// A soft bound (a pass may cross it), not a kerb.
    #[must_use]
    pub fn soft(self) -> bool {
        self != Self::Kerb
    }
}

/// A line: a lane's bound.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LineItem {
    /// Its id (the layer's one id space).
    pub id: Id,
    /// How it is painted.
    pub paint: Paint,
    /// Its points, map frame, m.
    pub points: Vec<[f64; 2]>,
}

/// A lane: one stretch of one lane, between two lines.
#[derive(Debug, Clone, PartialEq, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaneItem {
    /// Its id.
    pub id: Id,
    /// Its left line, as driven.
    pub left: Id,
    /// Its right line, as driven.
    pub right: Id,
    /// Driven from both lines' last points to their first.
    #[serde(default)]
    pub reversed: bool,
    /// The lanes that follow it.
    #[serde(default)]
    pub next: Vec<Id>,
    /// The lane on its left going the same way.
    #[serde(default)]
    pub left_lane: Option<Id>,
    /// The lane on its right going the same way.
    #[serde(default)]
    pub right_lane: Option<Id>,
    /// The lane beside it going the other way.
    #[serde(default)]
    pub opposite: Option<Id>,
    /// Ends with no `next` on purpose.
    #[serde(default)]
    pub dead_end: bool,
    /// m/s; none: the planner's own limit.
    #[serde(default)]
    pub speed: Option<f64>,
    /// The stop line at its end.
    #[serde(default)]
    pub stop: Option<Id>,
    /// The lanes it waits for at its end (stored, not used yet).
    #[serde(default)]
    pub gives_way_to: Vec<Id>,
    /// The street's name.
    #[serde(default)]
    pub road: Option<String>,
    /// OpenStreetMap's `highway=` value, or `parking_aisle` for a lot's aisle
    /// ([`crate::PARKING_AISLE`]).
    #[serde(default)]
    pub kind: Option<String>,
}

impl LaneItem {
    /// Is it a lane along a parking lot's aisle ([`crate::PARKING_AISLE`])?
    #[must_use]
    pub fn is_parking_aisle(&self) -> bool {
        self.kind.as_deref() == Some(crate::PARKING_AISLE)
    }
}

/// A stop line.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StopItem {
    /// Its id.
    pub id: Id,
    /// The lanes that stop there.
    pub lanes: Vec<Id>,
    /// Its points, map frame, m.
    pub points: Vec<[f64; 2]>,
}

/// One file, as written.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    version: u32,
    #[serde(default)]
    lines: Vec<LineItem>,
    #[serde(default)]
    lanes: Vec<LaneItem>,
    #[serde(default)]
    stops: Vec<StopItem>,
}

/// The whole lane layer (or one tile's part of it). Items are kept as read, in id order
/// once [`LaneLayer::sort`]ed; an id read twice stays twice, for the validator to find.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct LaneLayer {
    /// The lines.
    pub lines: Vec<LineItem>,
    /// The lanes.
    pub lanes: Vec<LaneItem>,
    /// The stop lines.
    pub stops: Vec<StopItem>,
}

/// Why a lane layer couldn't be read, or a folder's was refused.
#[derive(Debug, Clone, PartialEq)]
pub enum LayerError {
    /// A file couldn't be read or written.
    Io(PathBuf, String),
    /// A file isn't a lane layer file: the reader's words (with its line).
    Parse(PathBuf, String),
    /// A file's version is not one this reads.
    Version(PathBuf, u32),
    /// The folder has no lane layer: `layers.lanemap` is missing or 0 in `chunks.yaml`.
    NoLayer(PathBuf),
    /// `chunks.yaml` lists a different number of files than `lanemap/` holds.
    Count {
        /// The folder.
        dir: PathBuf,
        /// The number `layers.lanemap` says.
        listed: usize,
        /// The files there.
        found: usize,
    },
    /// The validator found errors: the map is refused.
    Invalid(Vec<String>),
}

impl fmt::Display for LayerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(path, e) => write!(f, "{}: {e}", path.display()),
            Self::Parse(path, e) => write!(f, "{}: not a lane layer file: {e}", path.display()),
            Self::Version(path, v) => write!(
                f,
                "{}: version {v}: this reads version {FILE_VERSION}",
                path.display()
            ),
            Self::NoLayer(dir) => write!(
                f,
                "{}: no lane layer (layers.lanemap is missing or 0 in chunks.yaml): \
                 made before the lane layer, or rewritten by an old writer; make it again \
                 (pixi run campus, or tile-layers --lanemap)",
                dir.display()
            ),
            Self::Count { dir, listed, found } => write!(
                f,
                "{}: chunks.yaml lists {listed} lane layer files, lanemap/ holds {found}: \
                 a tile missing or extra",
                dir.display()
            ),
            Self::Invalid(errors) => {
                write!(f, "the lane layer has {} errors: ", errors.len())?;
                f.write_str(&errors.join("; "))
            }
        }
    }
}

impl std::error::Error for LayerError {}

/// The part of `chunks.yaml` the lane layer needs.
#[derive(Debug, Deserialize)]
struct ManifestPart {
    origin: [f64; 2],
    size: f64,
    #[serde(default)]
    layers: BTreeMap<String, usize>,
    #[serde(default)]
    next_id: Option<Id>,
}

/// A tiles folder's grid and lane layer numbers, from its `chunks.yaml`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grid {
    /// Tile (0, 0)'s lower-left corner, m.
    pub origin: [f64; 2],
    /// A tile's side, m.
    pub size: f64,
}

impl Grid {
    /// The tile holding `p`: (east, north) in tiles from the origin.
    #[must_use]
    pub fn key(&self, p: [f64; 2]) -> (i32, i32) {
        (
            ((p[0] - self.origin[0]) / self.size).floor() as i32,
            ((p[1] - self.origin[1]) / self.size).floor() as i32,
        )
    }
}

/// A tile's file name: `i_j.yaml`.
#[must_use]
pub fn file_name(key: (i32, i32)) -> String {
    format!("{}_{}.yaml", key.0, key.1)
}

impl LaneLayer {
    /// Read one file's text.
    ///
    /// # Errors
    ///
    /// [`LayerError::Parse`] or [`LayerError::Version`], naming `path`.
    pub fn from_yaml(text: &str, path: &Path) -> Result<Self, LayerError> {
        let file: File = serde_saphyr::from_str(text)
            .map_err(|e| LayerError::Parse(path.to_path_buf(), e.to_string()))?;
        if file.version != FILE_VERSION {
            return Err(LayerError::Version(path.to_path_buf(), file.version));
        }
        Ok(Self {
            lines: file.lines,
            lanes: file.lanes,
            stops: file.stops,
        })
    }

    /// Add another part's items (a tile's) to this one.
    pub fn extend(&mut self, other: Self) {
        self.lines.extend(other.lines);
        self.lanes.extend(other.lanes);
        self.stops.extend(other.stops);
    }

    /// Put each kind in id order.
    pub fn sort(&mut self) {
        self.lines.sort_by_key(|l| l.id);
        self.lanes.sort_by_key(|l| l.id);
        self.stops.sort_by_key(|s| s.id);
    }

    /// Every id, of any kind.
    pub fn ids(&self) -> impl Iterator<Item = Id> + '_ {
        self.lines
            .iter()
            .map(|l| l.id)
            .chain(self.lanes.iter().map(|l| l.id))
            .chain(self.stops.iter().map(|s| s.id))
    }

    /// The smallest id above every id used: a new item's.
    #[must_use]
    pub fn next_free_id(&self) -> Id {
        self.ids().max().map_or(1, |m| m + 1)
    }

    /// The line `id`.
    #[must_use]
    pub fn line(&self, id: Id) -> Option<&LineItem> {
        self.lines.iter().find(|l| l.id == id)
    }

    /// The lane `id`.
    #[must_use]
    pub fn lane(&self, id: Id) -> Option<&LaneItem> {
        self.lanes.iter().find(|l| l.id == id)
    }

    /// The text of one file holding every item (the writer's rules above).
    #[must_use]
    pub fn to_yaml(&self) -> String {
        let mut sorted = self.clone();
        sorted.sort();
        let mut out = String::from(
            "# The lane layer (lanelet-map; docs/map-tiles.md): lines, lanes, stop lines.\n",
        );
        out.push_str(&format!("version: {FILE_VERSION}\n"));
        let list = |out: &mut String, name: &str, empty: bool| {
            out.push_str(name);
            out.push_str(if empty { ": []\n" } else { ":\n" });
        };
        list(&mut out, "lines", sorted.lines.is_empty());
        for l in &sorted.lines {
            out.push_str(&format!(
                "- {{id: {}, paint: {}, points: {}}}\n",
                l.id,
                l.paint.word(),
                points(&l.points)
            ));
        }
        list(&mut out, "lanes", sorted.lanes.is_empty());
        for l in &sorted.lanes {
            out.push_str(&lane_yaml(l));
        }
        list(&mut out, "stops", sorted.stops.is_empty());
        for s in &sorted.stops {
            out.push_str(&format!(
                "- {{id: {}, lanes: {}, points: {}}}\n",
                s.id,
                ids(&s.lanes),
                points(&s.points)
            ));
        }
        out
    }

    /// An item's home tile: its first point's (a lane's: its `left` line's first stored
    /// point). `None` for a lane whose left line isn't there, or an item with no points.
    fn home_of_line(&self, id: Id, grid: &Grid) -> Option<(i32, i32)> {
        self.line(id)?.points.first().map(|p| grid.key(*p))
    }

    /// The layer cut into tiles: each item in its home tile, whole. An item with no home
    /// (no points; a lane whose left line is missing) goes to tile (0, 0), so nothing is
    /// lost and the validator still sees it.
    #[must_use]
    pub fn tiles(&self, grid: &Grid) -> BTreeMap<(i32, i32), LaneLayer> {
        let mut out: BTreeMap<(i32, i32), LaneLayer> = BTreeMap::new();
        let first = |pts: &[[f64; 2]]| pts.first().map(|p| grid.key(*p));
        for l in &self.lines {
            let key = first(&l.points).unwrap_or((0, 0));
            out.entry(key).or_default().lines.push(l.clone());
        }
        for l in &self.lanes {
            let key = self.home_of_line(l.left, grid).unwrap_or((0, 0));
            out.entry(key).or_default().lanes.push(l.clone());
        }
        for s in &self.stops {
            let key = first(&s.points).unwrap_or((0, 0));
            out.entry(key).or_default().stops.push(s.clone());
        }
        out
    }

    /// Read every file of a tiles folder's `lanemap/`, after checking `chunks.yaml` lists
    /// the layer and as many files. Not validated: see [`LaneLayer::load_checked`].
    ///
    /// # Errors
    ///
    /// [`LayerError`]: no manifest, no layer, a file missing or extra, a bad file.
    pub fn load(dir: &Path) -> Result<(Self, Grid), LayerError> {
        let (grid, listed, _) = read_manifest(dir)?;
        if listed == 0 {
            return Err(LayerError::NoLayer(dir.to_path_buf()));
        }
        let folder = dir.join(FOLDER);
        let mut names: Vec<PathBuf> = fs::read_dir(&folder)
            .map_err(|e| LayerError::Io(folder.clone(), e.to_string()))?
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "yaml"))
            .collect();
        names.sort();
        if names.len() != listed {
            return Err(LayerError::Count {
                dir: dir.to_path_buf(),
                listed,
                found: names.len(),
            });
        }
        let mut layer = Self::default();
        for path in names {
            let text = fs::read_to_string(&path)
                .map_err(|e| LayerError::Io(path.clone(), e.to_string()))?;
            layer.extend(Self::from_yaml(&text, &path)?);
        }
        layer.sort();
        Ok((layer, grid))
    }

    /// [`LaneLayer::load`], then the validator: refused on any error; the warnings with it.
    ///
    /// # Errors
    ///
    /// As [`LaneLayer::load`], or [`LayerError::Invalid`] with the validator's errors.
    pub fn load_checked(
        dir: &Path,
        checks: &crate::Checks,
    ) -> Result<(Self, crate::Report), LayerError> {
        let (layer, _) = Self::load(dir)?;
        let report = crate::validate::validate(&layer, checks);
        if report.errors().next().is_some() {
            return Err(LayerError::Invalid(
                report.errors().map(ToString::to_string).collect(),
            ));
        }
        Ok((layer, report))
    }

    /// Write the layer into a tiles folder's `lanemap/`, one file per home tile, the
    /// folder replaced whole. Returns how many files. `chunks.yaml` is the caller's
    /// (map-tiles' writer sets `layers.lanemap` and `next_id`).
    ///
    /// # Errors
    ///
    /// [`LayerError::Io`] if a file can't be written.
    pub fn write_folder(&self, dir: &Path, grid: &Grid) -> Result<usize, LayerError> {
        let folder = dir.join(FOLDER);
        if folder.exists() {
            fs::remove_dir_all(&folder)
                .map_err(|e| LayerError::Io(folder.clone(), e.to_string()))?;
        }
        fs::create_dir_all(&folder).map_err(|e| LayerError::Io(folder.clone(), e.to_string()))?;
        let tiles = self.tiles(grid);
        for (key, part) in &tiles {
            let path = folder.join(file_name(*key));
            fs::write(&path, part.to_yaml()).map_err(|e| LayerError::Io(path, e.to_string()))?;
        }
        Ok(tiles.len())
    }

    /// The routing model: lines, lanes (a `reversed` one's lines read last point to
    /// first, so its centre runs the way it is driven), stop lines as stop signs' rules,
    /// `next` as the followers, `left_lane` and `right_lane` over a crossable line as the
    /// lanes a car may change into. Links to ids that aren't there are left out (the
    /// validator reports them).
    #[must_use]
    pub fn map(&self) -> LaneletMap {
        let pts = |p: &[[f64; 2]]| p.iter().map(|q| Point::new(q[0], q[1])).collect::<Vec<_>>();
        let mut lines: BTreeMap<Id, Line> = self
            .lines
            .iter()
            .map(|l| {
                (
                    l.id,
                    Line {
                        id: l.id,
                        nodes: Vec::new(),
                        points: pts(&l.points),
                        kind: l.paint.kind(),
                        subtype: None,
                    },
                )
            })
            .collect();
        let mut rules = BTreeMap::new();
        let mut stops_of: BTreeMap<Id, BTreeSet<Id>> = BTreeMap::new();
        for s in &self.stops {
            lines.insert(
                s.id,
                Line {
                    id: s.id,
                    nodes: Vec::new(),
                    points: pts(&s.points),
                    kind: LineKind::StopLine,
                    subtype: None,
                },
            );
            rules.insert(
                s.id,
                Rule {
                    id: s.id,
                    kind: RuleKind::Sign("stop".to_string()),
                    stop_lines: vec![s.id],
                    right_of_way: Vec::new(),
                    yields: Vec::new(),
                },
            );
            for lane in &s.lanes {
                stops_of.entry(*lane).or_default().insert(s.id);
            }
        }
        for l in &self.lanes {
            if let Some(stop) = l.stop.filter(|s| rules.contains_key(s)) {
                stops_of.entry(l.id).or_default().insert(stop);
            }
        }
        let lane_ids: BTreeSet<Id> = self.lanes.iter().map(|l| l.id).collect();
        let mut lanelets = BTreeMap::new();
        let mut next = BTreeMap::new();
        let mut beside = BTreeMap::new();
        let mut sides = BTreeMap::new();
        for l in &self.lanes {
            let (Some(left), Some(right)) = (lines.get(&l.left), lines.get(&l.right)) else {
                continue;
            };
            let driven = |line: &Line| {
                let mut p = line.points.clone();
                if l.reversed {
                    p.reverse();
                }
                p
            };
            let centre = centre_line(&driven(left), &driven(right));
            lanelets.insert(
                l.id,
                Lanelet {
                    id: l.id,
                    left: l.left,
                    right: l.right,
                    centre,
                    speed_limit: l.speed,
                    rules: stops_of
                        .get(&l.id)
                        .map(|s| s.iter().copied().collect())
                        .unwrap_or_default(),
                    road: l.road.clone(),
                    kind: l.kind.clone(),
                },
            );
            let known = |id: &Id| lane_ids.contains(id) && *id != l.id;
            next.insert(
                l.id,
                l.next.iter().copied().filter(known).collect::<Vec<_>>(),
            );
            let crossable = |line: Id| lines.get(&line).is_some_and(|line| line.kind.crossable());
            let mut changes = Vec::new();
            if let Some(b) = l.left_lane.filter(known) {
                if crossable(l.left) {
                    changes.push(b);
                }
            }
            if let Some(b) = l.right_lane.filter(known) {
                if crossable(l.right) {
                    changes.push(b);
                }
            }
            beside.insert(l.id, changes);
            sides.insert(
                l.id,
                Sides {
                    left_lane: l.left_lane.filter(known),
                    right_lane: l.right_lane.filter(known),
                    opposite: l.opposite.filter(known),
                },
            );
        }
        let index = rstar::RTree::bulk_load(Segment::of(&lanelets));
        let mut map = LaneletMap {
            lines,
            lanelets,
            rules,
            next,
            beside,
            index,
            sides,
        };
        map.inset_at_kerbs();
        map
    }
}

/// Read a tiles folder's `chunks.yaml`: its grid, `layers.lanemap` (0 if missing), `next_id`.
///
/// # Errors
///
/// [`LayerError::Io`] or [`LayerError::Parse`].
pub fn read_manifest(dir: &Path) -> Result<(Grid, usize, Option<Id>), LayerError> {
    let path = dir.join(MANIFEST);
    let text =
        fs::read_to_string(&path).map_err(|e| LayerError::Io(path.clone(), e.to_string()))?;
    let part: ManifestPart =
        serde_saphyr::from_str(&text).map_err(|e| LayerError::Parse(path, e.to_string()))?;
    Ok((
        Grid {
            origin: part.origin,
            size: part.size,
        },
        part.layers.get(FOLDER).copied().unwrap_or(0),
        part.next_id,
    ))
}

/// A number as the writer writes it: 3 decimals, always a decimal point, no `-0.0`.
fn number(v: f64) -> String {
    let r = (v * 1000.0).round() / 1000.0;
    let r = if r == 0.0 { 0.0 } else { r };
    if r.fract() == 0.0 {
        format!("{r:.1}")
    } else {
        format!("{r}")
    }
}

fn points(p: &[[f64; 2]]) -> String {
    let inner: Vec<String> = p
        .iter()
        .map(|q| format!("[{}, {}]", number(q[0]), number(q[1])))
        .collect();
    format!("[{}]", inner.join(", "))
}

fn ids(v: &[Id]) -> String {
    let inner: Vec<String> = v.iter().map(ToString::to_string).collect();
    format!("[{}]", inner.join(", "))
}

fn quoted(text: &str) -> String {
    serde_json::to_string(text).unwrap_or_else(|_| "\"\"".to_string())
}

fn lane_yaml(l: &LaneItem) -> String {
    let mut out = format!("- id: {}\n  left: {}\n  right: {}\n", l.id, l.left, l.right);
    let mut key = |k: &str, v: String| out.push_str(&format!("  {k}: {v}\n"));
    if l.reversed {
        key("reversed", "true".into());
    }
    if !l.next.is_empty() {
        key("next", ids(&l.next));
    }
    if let Some(v) = l.left_lane {
        key("left_lane", v.to_string());
    }
    if let Some(v) = l.right_lane {
        key("right_lane", v.to_string());
    }
    if let Some(v) = l.opposite {
        key("opposite", v.to_string());
    }
    if l.dead_end {
        key("dead_end", "true".into());
    }
    if let Some(v) = l.speed {
        key("speed", number(v));
    }
    if let Some(v) = l.stop {
        key("stop", v.to_string());
    }
    if !l.gives_way_to.is_empty() {
        key("gives_way_to", ids(&l.gives_way_to));
    }
    if let Some(v) = l.road.as_deref().filter(|v| !v.is_empty()) {
        key("road", quoted(v));
    }
    if let Some(v) = l.kind.as_deref().filter(|v| !v.is_empty()) {
        key("kind", quoted(v));
    }
    out
}
