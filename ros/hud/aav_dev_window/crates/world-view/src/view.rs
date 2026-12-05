//! The views in a browser (the digital twin, step 8, feature `web`): what they draw, built
//! from a [`ViewFeed`]. No Bevy, no ROS, no file reads, no `rayon`: the feed brings the
//! frames (`/ws/views`) and the files (`/views/assets/`), and [`ViewModel`] keeps what to
//! draw. The Bevy app (`aav_web_views`) only draws the model.
//!
//! ```text
//! ViewFeed (the browser's WebSocket and HTTP, or a recording) ──drain──▶ ViewModel ──▶ the three views
//!        ▲                                                                  │
//!        └────────────── fetch(path): the files the model wants ────────────┘
//! ```
//!
//! The files, under `aav_web --views-assets DIR` (the campus world, `maps/campus`):
//!
//! | Path | What |
//! |---|---|
//! | `chunks/chunks.yaml` | the chunks' grid: `origin`, `size` |
//! | `chunks/coarse/<i>_<j>.pgm` | each coarse chunk's saved map (1 m cells), those within [`CHUNK_REACH`] of the car |
//! | `chunks/objects/<i>_<j>.yaml` | each chunk's static objects, the same chunks: the buildings, the MAP view's blocks ([`map_look`]) |
//! | `campus.osm` | the lane map (Lanelet2) |
//! | `campus.sdf` | the campus world, as Ravensim reads it ([`SCENE_FILE`]): its shapes, looks and light |
//! | `meshes/<name>.obj`, `textures/<name>.png` | each shape's mesh and picture, as `campus.sdf` names them (its bumps, `textures/<name>_n.png`, only with [`ViewModel::bumps`]: else made from the picture) |
//! | `lanes.yaml` | the painted roads and stop lines: the road paint ([`PAINT_FILE`]) |
//! | `sizes.json` | `aav_web`'s list of each file's size on the wire, for the loading screen ([`crate::loading`]) |
//!
//! The world's files are asked for shape by shape, the roads first and the trees last
//! ([`crate::loading::load_order`]); [`ViewModel::progress`] says how far they have got.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use std::path::{Path, PathBuf};

use camera_core::SimWorld;
use serde::Deserialize;
use views_wire::{Car, Frame, Other, Pose, Thing, Voxel};

use crate::loading::{self, Group, Progress};
use crate::{lanes, map_look};

/// The chunks' grid file.
pub const GRID_FILE: &str = "chunks/chunks.yaml";
/// The lane map.
pub const LANES_FILE: &str = "campus.osm";
/// The campus world, as Ravensim draws it: the views draw its shapes with Ravensim's look
/// (`world-look`). Its meshes are about 14 MB gzipped and its pictures 11 MB, the trees
/// and the grass included (Ben, 5 Dec: "look like Ravensim with snow and grass").
pub const SCENE_FILE: &str = "campus.sdf";
/// The lane map's painted roads and stop lines (`tools/campus_world.py`): the road paint
/// the views draw (`camera_core::paint`), 36 KB.
pub const PAINT_FILE: &str = "lanes.yaml";
/// How far from the car the map's chunks are fetched, m.
pub const CHUNK_REACH: f64 = 200.0;
/// The world's files asked for at once, at most: the browser's own limit a host.
pub const IN_FLIGHT: usize = 6;
/// The world's files come but not yet drawn, at most (bytes, as they come): no more are
/// asked for while the drawing is behind. It keeps the browser's memory down when the
/// network is faster than the drawing (Safari ended the page at 1 GB, 5 Dec).
pub const HOLD_BYTES: usize = 96_000_000;
/// The longest the car is carried on past its last pose, s: then it waits.
pub const CARRY_ON: f64 = 0.3;

/// The link to `aav_web`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Link {
    /// Not open yet.
    #[default]
    Connecting,
    /// Open: frames come.
    Open,
    /// Closed, and why; the feed tries again.
    Closed(String),
}

/// One piece of news from a feed.
#[derive(Clone, Debug, PartialEq)]
pub enum ViewNews {
    /// A frame from `/ws/views`.
    Frame(Frame),
    /// The link opened or closed.
    Link(Link),
    /// A file asked for with [`ViewFeed::fetch`]: its bytes, or why not.
    File {
        path: String,
        bytes: Result<Vec<u8>, String>,
    },
}

/// Where the views' data comes from: the browser's WebSocket and HTTP, or a recording.
pub trait ViewFeed {
    /// A short label for the screen: "LIVE" or "RECORDED".
    fn label(&self) -> &'static str;

    /// Everything that arrived since the last call. Never blocks.
    fn drain(&mut self) -> Vec<ViewNews>;

    /// Ask for a file under `/views/assets/`; its bytes come back through [`Self::drain`].
    fn fetch(&mut self, path: &str);
}

/// The chunks' grid (`chunks/chunks.yaml`): where chunk (0, 0) starts and each chunk's side.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
pub struct ChunkGrid {
    /// m, chunk (0, 0)'s lower-left corner.
    pub origin: [f64; 2],
    /// m, a chunk's side.
    pub size: f64,
}

impl ChunkGrid {
    /// From `chunks.yaml`'s text.
    ///
    /// # Errors
    ///
    /// The YAML doesn't read, or the size isn't above 0.
    pub fn from_yaml(text: &str) -> Result<Self, String> {
        let grid: Self = serde_yaml_ng::from_str(text).map_err(|e| e.to_string())?;
        if grid.size > 0.0 && grid.size.is_finite() {
            Ok(grid)
        } else {
            Err(format!("chunks.yaml: size {}", grid.size))
        }
    }

    /// The chunk a point is in.
    #[must_use]
    pub fn key_at(&self, p: [f64; 2]) -> (i32, i32) {
        (
            ((p[0] - self.origin[0]) / self.size).floor() as i32,
            ((p[1] - self.origin[1]) / self.size).floor() as i32,
        )
    }

    /// A chunk's lower-left corner.
    #[must_use]
    pub fn corner(&self, (i, j): (i32, i32)) -> [f64; 2] {
        [
            self.origin[0] + f64::from(i) * self.size,
            self.origin[1] + f64::from(j) * self.size,
        ]
    }

    /// Every chunk within `reach` of a point (by its square), nearest first.
    #[must_use]
    pub fn near(&self, p: [f64; 2], reach: f64) -> Vec<(i32, i32)> {
        let (ci, cj) = self.key_at(p);
        let n = (reach / self.size).ceil() as i32;
        let mut keys: Vec<(i32, i32)> = (-n..=n)
            .flat_map(|di| (-n..=n).map(move |dj| (ci + di, cj + dj)))
            .filter(|&k| {
                let [x, y] = self.corner(k);
                let dx = (p[0] - p[0].clamp(x, x + self.size)).abs();
                let dy = (p[1] - p[1].clamp(y, y + self.size)).abs();
                dx.hypot(dy) <= reach
            })
            .collect();
        keys.sort_by_key(|&(i, j)| (i - ci).pow(2) + (j - cj).pow(2));
        keys
    }

    /// A coarse chunk's file, as `chunk-map` names it.
    #[must_use]
    pub fn coarse_file((i, j): (i32, i32)) -> String {
        format!("chunks/coarse/{i}_{j}.pgm")
    }

    /// A chunk's static objects (RavenTiles' `objects/`): the map's buildings.
    #[must_use]
    pub fn objects_file((i, j): (i32, i32)) -> String {
        format!("chunks/objects/{i}_{j}.yaml")
    }
}

/// One coarse chunk's saved map: grey levels, the top (north) row first, as the `.pgm`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Chunk {
    /// Cells along a side.
    pub side: u32,
    /// `side × side` grey levels: 0 occupied, 254 free, others unknown.
    pub grey: Vec<u8>,
}

/// A binary 8-bit `.pgm` (P5): its width, height and pixels, top row first.
///
/// # Errors
///
/// Not a P5 with an 8-bit maximum, or too short.
pub fn read_pgm(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>), String> {
    let mut fields = Vec::new();
    let mut at = 0;
    while fields.len() < 4 {
        while at < bytes.len() && (bytes[at].is_ascii_whitespace() || bytes[at] == b'#') {
            if bytes[at] == b'#' {
                while at < bytes.len() && bytes[at] != b'\n' {
                    at += 1;
                }
            } else {
                at += 1;
            }
        }
        let start = at;
        while at < bytes.len() && !bytes[at].is_ascii_whitespace() {
            at += 1;
        }
        if start == at {
            return Err("a short header".to_owned());
        }
        fields.push(String::from_utf8_lossy(&bytes[start..at]).into_owned());
    }
    // One white space byte, then the pixels.
    at += 1;
    if fields[0] != "P5" {
        return Err(format!("{}, not P5", fields[0]));
    }
    let number = |s: &str| s.parse::<u32>().map_err(|e| format!("{s}: {e}"));
    let (width, height, max) = (
        number(&fields[1])?,
        number(&fields[2])?,
        number(&fields[3])?,
    );
    if max > 255 {
        return Err(format!("maxval {max}: not 8-bit"));
    }
    let n = width as usize * height as usize;
    let pixels = bytes
        .get(at..at + n)
        .ok_or_else(|| format!("{} pixels, not {n}", bytes.len().saturating_sub(at)))?;
    Ok((width, height, pixels.to_vec()))
}

/// How many times each part of the model has changed: the drawing rebuilds a part only
/// when its count moves.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Changes {
    pub plan: u64,
    pub things: u64,
    pub voxels: u64,
    pub chunks: u64,
    pub lanes: u64,
    pub scene: u64,
    pub buildings: u64,
}

/// What the views draw: the latest of each frame, and the files read so far.
#[derive(Debug, Default)]
pub struct ViewModel {
    /// The car's last pose, and when it came (the feed's seconds).
    pub car: Option<(Pose, f64)>,
    /// Which car the feed follows (`aav_web`'s `car` frame; the screens in the browser,
    /// step 2): its name, colour, kind and domain. `None` from an older `aav_web`.
    pub selected: Option<Car>,
    /// `/plan`, a point every 0.5 m.
    pub plan: Vec<[f64; 2]>,
    /// The things near the car.
    pub things: Vec<Thing>,
    /// The other virtual cars this car's Ravensim holds (the digital twin).
    pub others: Vec<Other>,
    /// The cubes, nearest first.
    pub voxels: Vec<Voxel>,
    /// The link to `aav_web`.
    pub link: Link,
    /// The chunks' grid, once read.
    pub grid: Option<ChunkGrid>,
    /// Each coarse chunk read, by key; a chunk with no file is left out.
    pub chunks: BTreeMap<(i32, i32), Chunk>,
    /// The lane map's lines.
    pub lanes: Vec<lanes::Drawn>,
    /// The buildings near the car (the chunks' `objects/`), by id: the MAP view's blocks.
    pub buildings: BTreeMap<u64, map_look::Building>,
    /// The campus world ([`SCENE_FILE`]), once read: what to draw, and which files.
    pub scene: Option<SimWorld>,
    /// Its files come so far (meshes, pictures), by path: the drawing takes them.
    pub scene_files: BTreeMap<PathBuf, Vec<u8>>,
    /// Its files that wouldn't come: the drawing leaves their shapes out.
    pub scene_missing: BTreeSet<PathBuf>,
    /// Its shapes drawn (or left out) so far, by index: the drawing says.
    pub drawn: BTreeSet<usize>,
    /// Its files come so far (or that won't), with their bytes (the loading screen's count).
    pub scene_arrived: BTreeMap<PathBuf, u64>,
    /// Each file's size on the wire ([`loading::SIZES_FILE`]), once read; empty when
    /// `aav_web` has no list (an older one, or a plain file server).
    pub sizes: Option<BTreeMap<String, u64>>,
    /// Why the campus world didn't come (`campus.sdf`), if it didn't.
    pub no_campus: Option<String>,
    /// Fetch the shapes' bumps (normal maps) too: 33 MB more on the campus, so off unless
    /// asked for (the page's `#bumps`); without, the drawing makes them from the pictures.
    pub bumps: bool,
    /// The road paint ([`PAINT_FILE`]), once it has come (empty: it didn't, or has none).
    pub markings: Option<Vec<camera_core::paint::Marking>>,
    /// What changed, for the drawing.
    pub changes: Changes,
    /// Frames heard (the screen's counter).
    pub frames: u64,
    /// The files that wouldn't read (a missing chunk isn't one: nothing is known there).
    pub errors: Vec<String>,
    asked: BTreeSet<String>,
}

impl ViewModel {
    /// Everything new from the feed in, then the files now wanted asked for. `now`: the
    /// feed's clock, seconds.
    pub fn pump(&mut self, feed: &mut dyn ViewFeed, now: f64) {
        for news in feed.drain() {
            self.apply(news, now);
        }
        for path in self.wanted() {
            feed.fetch(&path);
        }
    }

    /// One piece of news.
    pub fn apply(&mut self, news: ViewNews, now: f64) {
        match news {
            ViewNews::Frame(frame) => {
                self.frames += 1;
                match frame {
                    Frame::Pose(p) => self.car = Some((p, now)),
                    Frame::Plan(p) => {
                        self.plan = p.xy;
                        self.changes.plan += 1;
                    }
                    Frame::Things(t) => {
                        self.things = t.list;
                        self.changes.things += 1;
                    }
                    Frame::Voxels(v) => {
                        self.voxels = v;
                        self.changes.voxels += 1;
                    }
                    Frame::Others(o) => self.others = o.list,
                    Frame::Car(c) => self.follow(c),
                }
            }
            ViewNews::Link(link) => self.link = link,
            ViewNews::File { path, bytes } => self.file(&path, bytes),
        }
    }

    /// A `car` frame: another car than the one followed so far forgets that car's pose,
    /// plan, things, cubes and others (the map's files stay: they are the campus's).
    fn follow(&mut self, car: Car) {
        let switched = self.selected.as_ref().is_some_and(|old| old.id != car.id);
        if switched {
            self.forget_car();
        }
        self.selected = Some(car);
    }

    /// Forgets what the followed car sent: before another car's frames come.
    pub fn forget_car(&mut self) {
        self.car = None;
        self.plan.clear();
        self.things.clear();
        self.others.clear();
        self.voxels.clear();
        self.changes.plan += 1;
        self.changes.things += 1;
        self.changes.voxels += 1;
    }

    fn file(&mut self, path: &str, bytes: Result<Vec<u8>, String>) {
        let key = |p: &str| {
            p.split_once('_')
                .and_then(|(i, j)| Some((i.parse::<i32>().ok()?, j.parse::<i32>().ok()?)))
        };
        let chunk = path
            .strip_prefix("chunks/coarse/")
            .and_then(|p| p.strip_suffix(".pgm"))
            .and_then(key);
        let objects = path
            .strip_prefix("chunks/objects/")
            .and_then(|p| p.strip_suffix(".yaml"))
            .and_then(key);
        if objects.is_some() {
            // No file: nothing stands there.
            if let Ok(bytes) = bytes {
                match map_look::buildings_from_yaml(&String::from_utf8_lossy(&bytes)) {
                    Ok(found) => {
                        for b in found {
                            self.buildings.insert(b.id, b);
                        }
                        self.changes.buildings += 1;
                    }
                    Err(why) => self.errors.push(format!("{path}: {why}")),
                }
            }
            return;
        }
        let bytes = match (bytes, chunk) {
            (Ok(b), _) => b,
            // No file: nothing is known there (chunk-map writes only chunks with something).
            (Err(_), Some(_)) => return,
            (Err(why), None) => {
                if path == loading::SIZES_FILE {
                    // No list: the loading screen counts files.
                    self.sizes = Some(BTreeMap::new());
                    return;
                }
                if path == SCENE_FILE {
                    self.no_campus = Some(why.clone());
                }
                if path == PAINT_FILE {
                    self.markings = Some(Vec::new());
                    self.changes.scene += 1;
                }
                if self.scene_paths().iter().any(|p| p == Path::new(path)) {
                    self.scene_missing.insert(PathBuf::from(path));
                    self.scene_arrived.insert(PathBuf::from(path), 0);
                    self.changes.scene += 1;
                }
                self.errors.push(format!("{path}: {why}"));
                return;
            }
        };
        let text = || String::from_utf8_lossy(&bytes).into_owned();
        let read: Result<(), String> = if let Some(key) = chunk {
            read_pgm(&bytes).and_then(|(w, h, grey)| {
                if w != h {
                    return Err(format!("{w} x {h}: not square"));
                }
                self.chunks.insert(key, Chunk { side: w, grey });
                self.changes.chunks += 1;
                Ok(())
            })
        } else if path == GRID_FILE {
            ChunkGrid::from_yaml(&text()).map(|g| self.grid = Some(g))
        } else if path == LANES_FILE {
            lanes::drawn(&text()).map(|l| {
                self.lanes = l;
                self.changes.lanes += 1;
            })
        } else if path == PAINT_FILE {
            let marks = camera_core::paint::from_lanes_yaml(&text());
            self.markings = Some(marks.clone().unwrap_or_default());
            self.changes.scene += 1;
            marks.map(|_| ())
        } else if path == loading::SIZES_FILE {
            let sizes = loading::read_sizes(&text());
            self.sizes = Some(sizes.clone().unwrap_or_default());
            sizes.map(|_| ())
        } else if path == SCENE_FILE {
            SimWorld::drawn_from_sdf(&text()).map(|mut world| {
                if !self.bumps {
                    for shape in &mut world.shapes {
                        shape.look.normal_map = None;
                    }
                }
                self.scene = Some(world);
                self.changes.scene += 1;
            })
        } else if self.scene_paths().iter().any(|p| p == Path::new(path)) {
            self.scene_arrived
                .insert(PathBuf::from(path), bytes.len() as u64);
            self.scene_files.insert(PathBuf::from(path), bytes);
            self.changes.scene += 1;
            Ok(())
        } else {
            Err("not a file the views read".to_owned())
        };
        if let Err(why) = read {
            self.errors.push(format!("{path}: {why}"));
        }
    }

    /// The campus world's shapes in the order they load ([`loading::load_order`]): the
    /// roads first, the trees last. Indices into its `shapes`.
    #[must_use]
    pub fn load_order(&self) -> Vec<usize> {
        self.scene.as_ref().map_or_else(Vec::new, |world| {
            loading::load_order(world.shapes.iter().map(|s| s.name.as_str()))
        })
    }

    /// Every file the campus world's shapes draw with, shape by shape in the load order
    /// (each mesh beside its pictures, so a shape is ready as soon as possible); none
    /// before the world file is read.
    #[must_use]
    pub fn scene_paths(&self) -> Vec<PathBuf> {
        let Some(world) = &self.scene else {
            return Vec::new();
        };
        let mut seen = BTreeSet::new();
        self.load_order()
            .into_iter()
            .map(|i| &world.shapes[i])
            .filter(|s| !self.painted_over(s))
            .flat_map(|s| {
                let mesh = match &s.geometry {
                    camera_core::Geometry::Mesh { file, .. } => Some(file.clone()),
                    _ => None,
                };
                // The water's map (`camera_core::water`) after its picture: an older world
                // has none, and the water is drawn without it.
                mesh.into_iter()
                    .chain(s.look.texture.iter().cloned())
                    .chain(s.look.normal_map.iter().cloned())
                    .chain(camera_core::water::map_path(s))
            })
            .filter(|p| seen.insert(p.clone()))
            .collect()
    }

    /// The world's files the drawing is done with: those of the shapes in `drawn` that no
    /// shape still to draw uses, except the meshes of shapes `keep` says are read again at
    /// the end (the lawn's, the Christmas lights'). Letting them go keeps the browser's
    /// memory down (Safari ended the page at 1 GB, 5 Dec).
    #[must_use]
    pub fn files_done_with(
        &self,
        drawn: &BTreeSet<usize>,
        keep: impl Fn(&camera_core::Shape) -> bool,
    ) -> Vec<PathBuf> {
        let Some(world) = &self.scene else {
            return Vec::new();
        };
        let files = |s: &camera_core::Shape, meshes: bool| {
            let mesh = match &s.geometry {
                camera_core::Geometry::Mesh { file, .. } if meshes => Some(file.clone()),
                _ => None,
            };
            mesh.into_iter()
                .chain(s.look.texture.iter().cloned())
                .chain(s.look.normal_map.iter().cloned())
                .chain(camera_core::water::map_path(s))
                .collect::<Vec<_>>()
        };
        let mut still: BTreeSet<PathBuf> = BTreeSet::new();
        for (i, shape) in world.shapes.iter().enumerate() {
            if !drawn.contains(&i) {
                still.extend(files(shape, true));
            } else if keep(shape) {
                if let camera_core::Geometry::Mesh { file, .. } = &shape.geometry {
                    still.insert(file.clone());
                }
            }
        }
        let mut done: Vec<PathBuf> = drawn
            .iter()
            .filter_map(|&i| world.shapes.get(i))
            .flat_map(|s| files(s, true))
            .filter(|p| !still.contains(p) && self.scene_files.contains_key(p))
            .collect();
        done.sort();
        done.dedup();
        done
    }

    /// How far the campus has loaded, for the loading screen. `drawn`: the shapes drawn
    /// or left out so far, by index; `done`: the lawn and the lights too.
    #[must_use]
    pub fn progress(&self, drawn: &BTreeSet<usize>, done: bool) -> Progress {
        let paths = self.scene_paths();
        let wire = |p: &PathBuf, raw: u64| {
            self.sizes
                .as_ref()
                .and_then(|s| s.get(p.to_string_lossy().as_ref()))
                .copied()
                .unwrap_or(raw)
        };
        let arrived: Vec<(&PathBuf, u64)> = paths
            .iter()
            .filter_map(|p| self.scene_arrived.get(p).map(|&raw| (p, raw)))
            .collect();
        let bytes_done = arrived.iter().map(|(p, raw)| wire(p, *raw)).sum();
        // The whole only when every file is on the list (and the list has come).
        let total = self.sizes.as_ref().and_then(|sizes| {
            paths
                .iter()
                .map(|p| sizes.get(p.to_string_lossy().as_ref()).copied())
                .sum::<Option<u64>>()
        });
        let shapes = self.scene.as_ref().map_or(&[][..], |w| &w.shapes[..]);
        let waiting = shapes
            .iter()
            .enumerate()
            .filter(|(i, _)| !drawn.contains(i))
            .map(|(_, s)| Group::of(&s.name));
        let ground = shapes
            .iter()
            .enumerate()
            .filter(|(_, s)| Group::of(&s.name) == Group::Roads)
            .all(|(i, _)| drawn.contains(&i))
            && self.scene.is_some();
        let mut progress = Progress {
            files: (arrived.len(), paths.len()),
            bytes: (bytes_done, total),
            shapes: (drawn.len(), shapes.len()),
            ground,
            done,
            no_campus: self.no_campus.clone(),
            ..Progress::default()
        };
        progress.set_groups(waiting);
        progress
    }

    /// Whether a shape is the world's own road paint, which the lane map's paint replaces
    /// (its files never fetched: 0.6 MB on the campus).
    #[must_use]
    pub fn painted_over(&self, shape: &camera_core::Shape) -> bool {
        self.markings.as_ref().is_some_and(|m| !m.is_empty())
            && camera_core::paint::replaces(&shape.name)
    }

    /// Whether every file a shape draws with has come (or won't).
    #[must_use]
    pub fn shape_ready(&self, shape: &camera_core::Shape) -> bool {
        if self.painted_over(shape) {
            return true;
        }
        let mesh = match &shape.geometry {
            camera_core::Geometry::Mesh { file, .. } => Some(file),
            _ => None,
        };
        let water_map = camera_core::water::map_path(shape);
        mesh.into_iter()
            .chain(shape.look.texture.iter())
            .chain(shape.look.normal_map.iter())
            .chain(water_map.iter())
            .all(|p| self.scene_files.contains_key(p) || self.scene_missing.contains(p))
    }

    /// Whether any file a shape draws with won't come: the drawing leaves it out.
    #[must_use]
    pub fn shape_missing(&self, shape: &camera_core::Shape) -> bool {
        let mesh = match &shape.geometry {
            camera_core::Geometry::Mesh { file, .. } => Some(file),
            _ => None,
        };
        mesh.into_iter()
            .chain(shape.look.texture.iter())
            .chain(shape.look.normal_map.iter())
            .any(|p| self.scene_missing.contains(p))
    }

    /// The files wanted and not yet asked for: the grid, the lanes and the campus world at
    /// once, then its shapes' files; the chunks near the car once the grid and the car are
    /// known.
    pub fn wanted(&mut self) -> Vec<String> {
        // The campus world and its paint first (they decide what else comes), the map's
        // lanes and grid after them.
        let mut want: Vec<String> = [
            loading::SIZES_FILE,
            SCENE_FILE,
            PAINT_FILE,
            GRID_FILE,
            LANES_FILE,
        ]
        .into_iter()
        .map(str::to_owned)
        .collect();
        if let (Some(grid), Some((car, _))) = (self.grid, self.car) {
            let near = grid.near([car.x, car.y], CHUNK_REACH);
            want.extend(near.iter().copied().map(ChunkGrid::coarse_file));
            want.extend(near.into_iter().map(ChunkGrid::objects_file));
        }
        want.retain(|p| self.asked.insert(p.clone()));
        // The world's files once the paint has come (it says which are left out), in the
        // load order, a few at a time: at most IN_FLIGHT asked and not come, and none while
        // HOLD_BYTES have come and wait to be drawn.
        if self.markings.is_some() {
            let paths = self.scene_paths();
            let asked = |p: &PathBuf| self.asked.contains(p.to_string_lossy().as_ref());
            let mut in_flight = paths
                .iter()
                .filter(|p| asked(p) && !self.scene_arrived.contains_key(*p))
                .count();
            let held = self.waiting_bytes();
            let next: Vec<String> = paths
                .iter()
                .filter(|p| !asked(p))
                .take_while(|_| {
                    in_flight += 1;
                    in_flight <= IN_FLIGHT && held < HOLD_BYTES
                })
                .map(|p| p.to_string_lossy().into_owned())
                .collect();
            for p in &next {
                self.asked.insert(p.clone());
            }
            want.extend(next);
        }
        want
    }

    /// The bytes of the world's files come and waiting for their shapes to be drawn.
    fn waiting_bytes(&self) -> usize {
        let Some(world) = &self.scene else {
            return 0;
        };
        let mut waiting: BTreeSet<&PathBuf> = BTreeSet::new();
        for (i, s) in world.shapes.iter().enumerate() {
            if self.drawn.contains(&i) {
                continue;
            }
            if let camera_core::Geometry::Mesh { file, .. } = &s.geometry {
                waiting.insert(file);
            }
            waiting.extend(s.look.texture.iter());
            waiting.extend(s.look.normal_map.iter());
        }
        waiting
            .into_iter()
            .filter_map(|p| self.scene_files.get(p))
            .map(Vec::len)
            .sum()
    }

    /// The car now: its last pose carried on along its heading at its speed, for at most
    /// [`CARRY_ON`] seconds (so 10 Hz poses move smoothly, and a lost link stops it).
    #[must_use]
    pub fn car_now(&self, now: f64) -> Option<Pose> {
        let (p, at) = self.car?;
        let dt = (now - at).clamp(0.0, CARRY_ON);
        Some(Pose {
            x: p.x + p.v * dt * p.yaw.cos(),
            y: p.y + p.v * dt * p.yaw.sin(),
            ..p
        })
    }
}

/// A recorded feed: frames and files given beforehand, handed out as a live one would.
/// The tests build the scene from it; with no `aav_web` it is a demo.
#[derive(Debug, Default)]
pub struct Recorded {
    frames: VecDeque<Frame>,
    files: BTreeMap<String, Vec<u8>>,
    answers: Vec<ViewNews>,
    /// Every path asked for, in order.
    pub asked: Vec<String>,
}

impl Recorded {
    /// A recording of these frames, with these files to hand out.
    #[must_use]
    pub fn new(frames: Vec<Frame>, files: BTreeMap<String, Vec<u8>>) -> Self {
        Self {
            frames: frames.into(),
            files,
            answers: vec![ViewNews::Link(Link::Open)],
            asked: Vec::new(),
        }
    }
}

impl ViewFeed for Recorded {
    fn label(&self) -> &'static str {
        "RECORDED"
    }

    /// The files' answers, then one frame a call.
    fn drain(&mut self) -> Vec<ViewNews> {
        let mut out = std::mem::take(&mut self.answers);
        out.extend(self.frames.pop_front().map(ViewNews::Frame));
        out
    }

    fn fetch(&mut self, path: &str) {
        self.asked.push(path.to_owned());
        let bytes = self
            .files
            .get(path)
            .cloned()
            .ok_or_else(|| "404 not found".to_owned());
        self.answers.push(ViewNews::File {
            path: path.to_owned(),
            bytes,
        });
    }
}

#[cfg(test)]
mod tests {
    use views_wire::{Band, Others, Plan, Things};

    fn car_frame(id: &str) -> Frame {
        Frame::Car(Car {
            id: id.into(),
            own: false,
            name: format!("car {id}"),
            domain: id.parse().unwrap_or(0),
            kind: "virtual".into(),
            colour: "#e6194b".into(),
            car_file: String::new(),
            fake_parts: true,
            heard_s: Some(0.1),
            relayed_from: None,
        })
    }

    #[test]
    fn another_car_forgets_the_last_ones_frames() {
        let mut model = ViewModel::default();
        let pose = Pose {
            x: 1.0,
            y: 2.0,
            yaw: 0.0,
            v: 0.0,
            stamp: 1.0,
        };
        model.apply(ViewNews::Frame(car_frame("61")), 0.0);
        model.apply(ViewNews::Frame(Frame::Pose(pose)), 0.0);
        model.apply(
            ViewNews::Frame(Frame::Plan(Plan {
                xy: vec![[0.0, 0.0], [1.0, 0.0]],
            })),
            0.0,
        );
        // The same car again (a reconnect): kept.
        model.apply(ViewNews::Frame(car_frame("61")), 0.1);
        assert!(model.car.is_some() && !model.plan.is_empty());
        // Another car: forgotten until its own frames come.
        let plans = model.changes.plan;
        model.apply(ViewNews::Frame(car_frame("62")), 0.2);
        assert!(model.car.is_none() && model.plan.is_empty());
        assert!(model.changes.plan > plans, "the plan is drawn again");
        assert_eq!(model.selected.as_ref().map(|c| c.id.as_str()), Some("62"));
    }

    use crate::lanes::LaneLook;

    use super::*;

    fn pgm(side: u32, fill: u8) -> Vec<u8> {
        let mut b = format!("P5\n# a comment\n{side} {side}\n255\n").into_bytes();
        b.extend(std::iter::repeat_n(fill, (side * side) as usize));
        b
    }

    fn pose(x: f64, y: f64) -> Frame {
        Frame::Pose(Pose {
            x,
            y,
            yaw: 0.0,
            v: 2.0,
            stamp: 1.0,
        })
    }

    const LANES: &str = r#"<?xml version='1.0' encoding='UTF-8'?>
<osm version='0.6'>
  <node id='1' lat='0' lon='0'><tag k='local_x' v='0'/><tag k='local_y' v='0'/></node>
  <node id='2' lat='0' lon='0'><tag k='local_x' v='10'/><tag k='local_y' v='0'/></node>
  <node id='3' lat='0' lon='0'><tag k='local_x' v='0'/><tag k='local_y' v='3'/></node>
  <node id='4' lat='0' lon='0'><tag k='local_x' v='10'/><tag k='local_y' v='3'/></node>
  <way id='10'><nd ref='1'/><nd ref='2'/><tag k='type' v='line_thin'/><tag k='subtype' v='solid'/></way>
  <way id='11'><nd ref='3'/><nd ref='4'/><tag k='type' v='line_thin'/><tag k='subtype' v='dashed'/></way>
  <relation id='20'><member type='way' ref='10' role='right'/><member type='way' ref='11' role='left'/>
    <tag k='type' v='lanelet'/><tag k='subtype' v='road'/></relation>
</osm>"#;

    const OBJ: &str = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";

    /// Two shapes: the road (its mesh and picture in the recording, its bumps not
    /// asked for) and the grass (its mesh missing).
    const SDF: &str = r#"<?xml version="1.0"?>
<sdf version="1.9"><world name="w">
  <light type="directional" name="sun"><direction>-0.5 0.3 -0.8</direction></light>
  <model name="campus"><link name="link">
    <visual name="road"><geometry><mesh><uri>meshes/road.obj</uri></mesh></geometry>
      <material><pbr><metal><albedo_map>textures/road.png</albedo_map>
        <normal_map>textures/road_n.png</normal_map></metal></pbr></material></visual>
    <visual name="grass"><geometry><mesh><uri>meshes/grass.obj</uri></mesh></geometry></visual>
  </link></model>
</world></sdf>"#;

    fn recording() -> Recorded {
        let mut files = BTreeMap::new();
        files.insert(
            GRID_FILE.to_owned(),
            b"origin: [-900, -900]\nsize: 64\n".to_vec(),
        );
        files.insert(LANES_FILE.to_owned(), LANES.as_bytes().to_vec());
        files.insert(SCENE_FILE.to_owned(), SDF.as_bytes().to_vec());
        files.insert(
            PAINT_FILE.to_owned(),
            b"roads:\n- {width: 7, points: [[0, 0], [9, 0]]}\n".to_vec(),
        );
        files.insert("meshes/road.obj".to_owned(), OBJ.as_bytes().to_vec());
        files.insert("textures/road.png".to_owned(), b"a picture".to_vec());
        // The car at (0, 0) is in chunk (14, 14): (0 + 900) / 64 = 14.06.
        files.insert("chunks/coarse/14_14.pgm".to_owned(), pgm(64, 254));
        files.insert(
            "chunks/objects/14_14.yaml".to_owned(),
            b"version: 1\nobjects:\n- {id: 5, class: building, ring: [[4, 4], [9, 4], [9, 9]], height_m: 14.4}\n- {id: 6, class: tree, ring: [[1, 1], [2, 1], [2, 2]]}\n".to_vec(),
        );
        let frames = vec![
            pose(0.0, 0.0),
            Frame::Plan(Plan {
                xy: vec![[0.0, 0.0], [0.5, 0.0]],
            }),
            Frame::Things(Things {
                list: vec![Thing {
                    id: 1,
                    kind: "person".into(),
                    x: 3.0,
                    y: 0.0,
                    l: 0.5,
                    w: 0.5,
                    yaw: 0.0,
                }],
            }),
            Frame::Voxels(vec![Voxel {
                at: [3.0, 0.0, 1.0],
                band: Band::Moving,
            }]),
            Frame::Others(Others {
                list: vec![Other {
                    name: "mpc_lag_rs-2".into(),
                    x: 20.0,
                    y: 0.0,
                    yaw: 0.0,
                }],
            }),
        ];
        Recorded::new(frames, files)
    }

    #[test]
    fn the_scene_builds_from_a_recorded_feed() {
        let mut feed = recording();
        let mut model = ViewModel::default();
        for tick in 0..8 {
            model.pump(&mut feed, f64::from(tick) * 0.1);
        }
        assert_eq!(model.link, Link::Open);
        assert_eq!(feed.label(), "RECORDED");
        assert_eq!(model.frames, 5);
        assert_eq!(model.others[0].name, "mpc_lag_rs-2");
        assert_eq!(model.plan.len(), 2);
        assert_eq!(model.things[0].kind, "person");
        assert_eq!(model.voxels[0].band, Band::Moving);
        assert_eq!(model.grid.map(|g| g.size), Some(64.0));
        assert_eq!(model.chunks[&(14, 14)].side, 64);
        assert_eq!(model.lanes.len(), 2, "{:?}", model.errors);
        assert!(model
            .lanes
            .iter()
            .any(|(_, look)| *look == LaneLook::Dashed));
        // The world's files: shape by shape, the road before the grass, each mesh beside its
        // picture; no bumps unless asked for.
        let scene = model.scene.as_ref().expect("the campus world read");
        assert_eq!(scene.shapes.len(), 2);
        assert_eq!(
            model.scene_paths(),
            ["meshes/road.obj", "textures/road.png", "meshes/grass.obj"].map(PathBuf::from)
        );
        // No sizes.json in the recording: counted in files, the bytes so far.
        let progress = model.progress(&BTreeSet::new(), false);
        assert_eq!(progress.files, (3, 3));
        assert_eq!(progress.bytes.1, None);
        assert_eq!(progress.shapes, (0, 2));
        assert_eq!(
            (progress.now, progress.next),
            (Some(Group::Roads), Some(Group::Lawns))
        );
        assert!(!progress.ground);
        assert!(model.progress(&BTreeSet::from([0]), false).ground);
        assert!(model.shape_ready(&scene.shapes[0]) && !model.shape_missing(&scene.shapes[0]));
        // The grass's mesh isn't in the recording: it said so once, nothing else broke.
        assert!(model.shape_ready(&scene.shapes[1]) && model.shape_missing(&scene.shapes[1]));
        assert_eq!(model.errors.len(), 1, "{:?}", model.errors);
        assert!(model.errors[0].starts_with("meshes/grass.obj"));
        assert!(!feed.asked.iter().any(|p| p.ends_with("_n.png")));
        // Each file asked for once, and the chunks only near the car.
        let unique: BTreeSet<&String> = feed.asked.iter().collect();
        assert_eq!(unique.len(), feed.asked.len());
        let chunks = feed
            .asked
            .iter()
            .filter(|p| p.starts_with("chunks/coarse/"))
            .count();
        assert!((9..=60).contains(&chunks), "{chunks} chunks within 200 m");
        // The paint: a dashed yellow middle (one dash in 9 m) and two edge lines.
        assert_eq!(model.markings.as_ref().map(Vec::len), Some(3));
        assert!(model.changes.chunks == 1 && model.changes.scene == 5);
        // The buildings near the car, for the MAP view's blocks: the tree left out.
        assert_eq!(model.buildings.len(), 1);
        assert_eq!(model.buildings[&5].height, 14.4);
        assert_eq!(model.changes.buildings, 1);
    }

    #[test]
    fn the_worlds_own_paint_is_not_fetched_when_the_lane_map_paints() {
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"paint\"><geometry><mesh><uri>meshes/paint.obj</uri></mesh>\
             </geometry></visual></link>",
        );
        let mut model = ViewModel::default();
        model.apply(
            ViewNews::File {
                path: SCENE_FILE.into(),
                bytes: Ok(sdf.into_bytes()),
            },
            0.0,
        );
        // Not before the paint has come: it decides.
        assert!(!model.wanted().iter().any(|p| p.starts_with("meshes/")));
        model.apply(
            ViewNews::File {
                path: PAINT_FILE.into(),
                bytes: Ok(b"roads:\n- {width: 7, points: [[0, 0], [9, 0]]}\n".to_vec()),
            },
            0.0,
        );
        let want = model.wanted();
        assert!(want.iter().any(|p| p == "meshes/road.obj"));
        assert!(!want.iter().any(|p| p == "meshes/paint.obj"));
        let paint = &model.scene.as_ref().unwrap().shapes[2];
        assert!(model.painted_over(paint) && model.shape_ready(paint));
    }

    #[test]
    fn the_waters_map_is_fetched_but_not_needed() {
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"water\"><geometry><mesh><uri>meshes/water.obj</uri></mesh>\
             </geometry><material><pbr><metal><albedo_map>textures/water.png</albedo_map>\
             </metal></pbr></material></visual></link>",
        );
        let mut model = ViewModel::default();
        for (path, bytes) in [(SCENE_FILE, sdf.into_bytes()), (PAINT_FILE, Vec::new())] {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes: Ok(bytes),
                },
                0.0,
            );
        }
        assert!(model.wanted().iter().any(|p| p == "textures/water_map.png"));
        let water = model.scene.as_ref().unwrap().shapes[2].clone();
        for (path, bytes) in [
            ("meshes/water.obj", Ok(OBJ.as_bytes().to_vec())),
            ("textures/water.png", Ok(b"a picture".to_vec())),
        ] {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes,
                },
                0.0,
            );
        }
        assert!(!model.shape_ready(&water), "it waits for the map");
        // An older world has none: the water is drawn without it.
        model.apply(
            ViewNews::File {
                path: "textures/water_map.png".into(),
                bytes: Err("404".into()),
            },
            0.0,
        );
        assert!(model.shape_ready(&water) && !model.shape_missing(&water));
    }

    #[test]
    fn the_progress_counts_the_bytes_on_the_wire() {
        let mut model = ViewModel::default();
        let file = |model: &mut ViewModel, path: &str, bytes: Result<Vec<u8>, String>| {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes,
                },
                0.0,
            );
        };
        file(
            &mut model,
            loading::SIZES_FILE,
            Ok(
                br#"{"version": 1, "files": {"meshes/road.obj": 10, "textures/road.png": 20,
                "meshes/grass.obj": 30}}"#
                    .to_vec(),
            ),
        );
        file(&mut model, SCENE_FILE, Ok(SDF.as_bytes().to_vec()));
        file(&mut model, PAINT_FILE, Ok(Vec::new()));
        assert_eq!(model.progress(&BTreeSet::new(), false).bytes, (0, Some(60)));
        file(&mut model, "meshes/road.obj", Ok(OBJ.as_bytes().to_vec()));
        file(&mut model, "meshes/grass.obj", Err("404".into()));
        let p = model.progress(&BTreeSet::new(), false);
        assert_eq!((p.files, p.bytes), ((2, 3), (40, Some(60))));
        assert!(p.to_json().contains("\"bytes\":[40,60]"));
        // No campus world served: the loading screen says so.
        let mut none = ViewModel::default();
        file(&mut none, SCENE_FILE, Err("404 Not Found".into()));
        assert_eq!(
            none.progress(&BTreeSet::new(), false).no_campus.as_deref(),
            Some("404 Not Found")
        );
    }

    #[test]
    fn the_worlds_files_are_asked_for_a_few_at_a_time() {
        // Ten shapes, a mesh each: six asked at once, the next as each comes.
        let visuals: String = (0..10)
            .map(|i| {
                format!(
                    "<visual name=\"brick{i}\"><geometry><mesh><uri>meshes/b{i}.obj</uri>\
                     </mesh></geometry></visual>"
                )
            })
            .collect();
        let sdf = SDF.replace("</link>", &format!("{visuals}</link>"));
        let mut model = ViewModel::default();
        for (path, bytes) in [(SCENE_FILE, sdf.into_bytes()), (PAINT_FILE, Vec::new())] {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes: Ok(bytes),
                },
                0.0,
            );
        }
        let first: Vec<String> = model
            .wanted()
            .into_iter()
            .filter(|p| p.starts_with("meshes/") || p.starts_with("textures/"))
            .collect();
        assert_eq!(first.len(), IN_FLIGHT);
        assert_eq!(
            first[..3],
            ["meshes/road.obj", "textures/road.png", "meshes/b0.obj"],
            "the road first, its picture beside it"
        );
        assert!(model.wanted().iter().all(|p| !p.starts_with("meshes/")));
        let come = |model: &mut ViewModel, path: &str, size: usize| {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes: Ok(vec![b' '; size]),
                },
                0.0,
            );
        };
        come(&mut model, "meshes/road.obj", 10);
        assert_eq!(model.wanted(), ["meshes/b4.obj"]);
        // A big file come and not drawn: nothing more until it is.
        come(&mut model, "meshes/b0.obj", HOLD_BYTES);
        come(&mut model, "meshes/b1.obj", 10);
        assert!(model.wanted().is_empty());
        let b0 = model.load_order()[1];
        model.drawn.insert(b0);
        assert_eq!(model.wanted().len(), 2);
    }

    #[test]
    fn a_drawn_shapes_files_go_unless_needed_again() {
        // Two shapes share the road's picture; the grass's mesh is kept for the lawn.
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"kerb\"><geometry><mesh><uri>meshes/kerb.obj</uri></mesh></geometry>\
             <material><pbr><metal><albedo_map>textures/road.png</albedo_map></metal></pbr>\
             </material></visual></link>",
        );
        let mut model = ViewModel::default();
        model.apply(
            ViewNews::File {
                path: SCENE_FILE.into(),
                bytes: Ok(sdf.into_bytes()),
            },
            0.0,
        );
        for path in [
            "meshes/road.obj",
            "textures/road.png",
            "meshes/grass.obj",
            "meshes/kerb.obj",
        ] {
            model.scene_files.insert(PathBuf::from(path), Vec::new());
        }
        let lawn = |s: &camera_core::Shape| s.name.ends_with("grass");
        // The road drawn: its mesh goes, its picture stays for the kerb.
        assert_eq!(
            model.files_done_with(&BTreeSet::from([0]), lawn),
            [PathBuf::from("meshes/road.obj")]
        );
        // All drawn: the picture goes too; the lawn's mesh stays.
        assert_eq!(
            model.files_done_with(&BTreeSet::from([0, 1, 2]), lawn),
            ["meshes/kerb.obj", "meshes/road.obj", "textures/road.png"].map(PathBuf::from)
        );
    }

    #[test]
    fn the_car_is_carried_on_briefly() {
        let mut model = ViewModel::default();
        model.apply(ViewNews::Frame(pose(10.0, 0.0)), 5.0);
        let at = |t| model.car_now(t).map(|p| p.x);
        assert_eq!(at(5.0), Some(10.0));
        assert!((at(5.1).unwrap_or(0.0) - 10.2).abs() < 1e-9);
        assert!(
            (at(9.0).unwrap_or(0.0) - 10.6).abs() < 1e-9,
            "at most 0.3 s"
        );
        assert!(ViewModel::default().car_now(1.0).is_none());
    }

    #[test]
    fn the_grid_finds_its_chunks() {
        let grid = ChunkGrid::from_yaml("origin: [-900, -900]\nsize: 64\n").expect("reads");
        assert_eq!(grid.key_at([0.0, 0.0]), (14, 14));
        assert_eq!(grid.key_at([-900.0, -836.1]), (0, 0));
        assert_eq!(grid.corner((14, 14)), [-4.0, -4.0]);
        let near = grid.near([0.0, 0.0], 64.0);
        assert_eq!(near[0], (14, 14), "its own chunk first");
        assert!(near.contains(&(13, 13)) && !near.contains(&(12, 14)));
        assert_eq!(ChunkGrid::coarse_file((3, 12)), "chunks/coarse/3_12.pgm");
        assert!(ChunkGrid::from_yaml("origin: [0, 0]\nsize: 0\n").is_err());
    }

    #[test]
    fn a_pgm_reads_and_a_bad_one_says_why() {
        let (w, h, px) = read_pgm(&pgm(4, 7)).expect("reads");
        assert_eq!((w, h, px.len(), px[0]), (4, 4, 16, 7));
        assert!(read_pgm(b"P2\n4 4\n255\n").is_err());
        assert!(read_pgm(b"P5\n4 4\n255\nshort").is_err());
        assert!(read_pgm(b"P5\n4").is_err());
    }
}
