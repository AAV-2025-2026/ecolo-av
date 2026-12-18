//! `chunks.yaml`: the grid, and which layers the folder holds.
//!
//! ```yaml
//! version: 3                    # 1 (or left out): costmap and NDT only, as map-chunks writes;
//!                               # 2: no scene layer; 3: the scene layer (screens in the browser)
//! origin: [-900.0, -900.0]      # chunk (0, 0)'s lower-left corner, m, map frame
//! size: 64                      # one chunk's edge, m
//! fine: 625                     # kept for version 1's readers
//! coarse: 625
//! layers: {fine: 625, coarse: 625, ndt: 412, lanes: 98, stops: 21, objects: 377, scene: 240}
//! datum: [45.386, -75.696]      # optional: where the map frame sits on the Earth
//! road_graph: ../campus.osm     # optional: the whole Lanelet2 map, for routing
//! joined: [...]                 # optional: each area the map joiner put in (tile-join)
//! next_id: 5121                 # optional: the lane layer's next new id (lanemap/)
//! ```
//!
//! A version 1 file (no `version`, no `layers`) reads as the layers whose folders exist.
//!
//! The writer keeps what the reader didn't know: the skipped layers with their counts
//! (`cells`, `lamps`, `voxels`, which Python writes) and every top-level key it has no
//! field for ([`Manifest::extra`]). A rewrite never loses a layer or a record.
//!
//! The version is checked first: a newer one is refused, and says so. A layer name this
//! doesn't know is skipped ([`Manifest::skipped`]), so the next new layer needs no new
//! version (R3 of the screens in the browser's review). A reader built before version 3
//! reads layer names into a strict list and refuses a version 3 file: a refusal, never a
//! wrong map.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use map_chunks::{Grid, Point};
use serde::{Deserialize, Serialize};

use crate::join::Joined;
use crate::{Layer, TileError};

/// The manifest's file name in a tiles folder.
pub const FILE: &str = "chunks.yaml";

/// `chunks.yaml`, read.
#[derive(Debug, Clone, PartialEq)]
pub struct Manifest {
    /// The format's version: 1 (costmap and NDT), 2 (every layer but the scene) or 3.
    pub version: u32,
    /// The chunks' grid.
    pub grid: Grid,
    /// The layers present, each with how many chunk files it has.
    pub layers: BTreeMap<Layer, usize>,
    /// Where the map frame's origin is on the Earth (latitude, longitude, degrees).
    pub datum: Option<[f64; 2]>,
    /// The whole Lanelet2 map, for routing: relative to the folder, or absolute.
    pub road_graph: Option<PathBuf>,
    /// The layers the file lists that this reader doesn't know, each with its count:
    /// skipped when read, not refused, and written back as they were.
    pub skipped: BTreeMap<String, usize>,
    /// Each area the map joiner put in, oldest first (`tile-join`, `docs/map-tiles.md`).
    pub joined: Vec<Joined>,
    /// The lane layer's next new id, for any kind (its writer and the editor's save raise it).
    pub next_id: Option<i64>,
    /// The top-level keys this reader has no field for, kept as read and written back.
    pub extra: BTreeMap<String, serde_json::Value>,
}

/// The version alone, read before the rest.
#[derive(Debug, Deserialize)]
struct Version {
    #[serde(default)]
    version: Option<u32>,
}

/// The file as written.
#[derive(Debug, Serialize, Deserialize)]
struct Raw {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    version: Option<u32>,
    origin: [f64; 2],
    size: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fine: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    coarse: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    layers: Option<BTreeMap<String, usize>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    datum: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    road_graph: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    joined: Vec<Joined>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    next_id: Option<i64>,
    #[serde(flatten)]
    extra: BTreeMap<String, serde_json::Value>,
}

impl Manifest {
    /// The version this crate writes, and the newest it reads.
    pub const VERSION: u32 = 3;

    /// A manifest with no layers yet.
    #[must_use]
    pub fn new(grid: Grid) -> Self {
        Self {
            version: Self::VERSION,
            grid,
            layers: BTreeMap::new(),
            datum: None,
            road_graph: None,
            skipped: BTreeMap::new(),
            joined: Vec::new(),
            next_id: None,
            extra: BTreeMap::new(),
        }
    }

    /// Read `<dir>/chunks.yaml`. A version 1 file lists the layers whose folders exist.
    ///
    /// # Errors
    ///
    /// [`TileError`]: no file, a bad one, a bad grid, or a version newer than this reads.
    pub fn read(dir: &Path) -> Result<Self, TileError> {
        let path = dir.join(FILE);
        let text = fs::read_to_string(&path).map_err(|e| TileError::Io(path.clone(), e))?;
        let bad = |e: serde_saphyr::Error| TileError::Bad(path.clone(), e.to_string());
        let version = serde_saphyr::from_str::<Version>(&text)
            .map_err(bad)?
            .version
            .unwrap_or(1);
        if version > Self::VERSION {
            return Err(TileError::Bad(
                path,
                format!("version {version}: this reads {} and older", Self::VERSION),
            ));
        }
        let raw: Raw = serde_saphyr::from_str(&text).map_err(bad)?;
        let grid = Grid::new(Point::new(raw.origin[0], raw.origin[1]), raw.size)
            .map_err(|e| TileError::Bad(path, e.to_string()))?;
        let mut skipped = BTreeMap::new();
        let layers = match raw.layers {
            Some(listed) => listed
                .into_iter()
                .filter_map(|(name, n)| match Layer::named(&name) {
                    Some(layer) => Some((layer, n)),
                    None => {
                        skipped.insert(name, n);
                        None
                    }
                })
                .collect(),
            None => Layer::ALL
                .into_iter()
                .filter(|layer| dir.join(layer.dir()).is_dir())
                .map(|layer| (layer, count_files(&dir.join(layer.dir()))))
                .collect(),
        };
        Ok(Self {
            version,
            grid,
            layers,
            datum: raw.datum,
            road_graph: raw.road_graph,
            skipped,
            joined: raw.joined,
            next_id: raw.next_id,
            extra: raw.extra,
        })
    }

    /// Write `<dir>/chunks.yaml`, as version 3 (`fine` and `coarse` kept for version 1's
    /// readers). The layers skipped when read and the keys it didn't know go back as read.
    ///
    /// # Errors
    ///
    /// [`TileError::Io`] if it can't be written.
    pub fn write(&self, dir: &Path) -> Result<(), TileError> {
        let origin = self.grid.origin();
        let raw = Raw {
            version: Some(Self::VERSION),
            origin: [origin.x, origin.y],
            size: self.grid.size(),
            fine: self.layers.get(&Layer::Fine).copied(),
            coarse: self.layers.get(&Layer::Coarse).copied(),
            layers: Some(
                self.layers
                    .iter()
                    .map(|(layer, n)| (layer.dir().to_owned(), *n))
                    .chain(self.skipped.iter().map(|(name, n)| (name.clone(), *n)))
                    .collect(),
            ),
            datum: self.datum,
            road_graph: self.road_graph.clone(),
            joined: self.joined.clone(),
            next_id: self.next_id,
            extra: self.extra.clone(),
        };
        let body = serde_saphyr::to_string(&raw)
            .map_err(|e| TileError::Bad(dir.join(FILE), e.to_string()))?;
        let text = format!(
            "# RavenTiles: the map in fixed chunks, every layer of a chunk named i_j\n\
             # (map-tiles; docs/map-tiles.md). fine/ coarse/ .pgm, ndt/ .pcd, lanes/ .osm,\n\
             # stops/, objects/ and lanemap/ .yaml, scene/ .bin. layers: each layer and its number of chunk files.\n\
             # joined: the areas the map joiner put in (tile-join).\n{body}"
        );
        let path = dir.join(FILE);
        fs::write(&path, text).map_err(|e| TileError::Io(path, e))
    }

    /// Does the folder hold this layer?
    #[must_use]
    pub fn has(&self, layer: Layer) -> bool {
        self.layers.contains_key(&layer)
    }

    /// The road graph's path, from the folder.
    #[must_use]
    pub fn road_graph_in(&self, dir: &Path) -> Option<PathBuf> {
        self.road_graph.as_ref().map(|p| dir.join(p))
    }
}

/// How many files a folder holds (0 if it can't be read).
fn count_files(dir: &Path) -> usize {
    fs::read_dir(dir).map_or(0, |entries| {
        entries
            .filter_map(Result::ok)
            .filter(|e| e.path().is_file())
            .count()
    })
}
