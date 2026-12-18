//! Writing the lanes, stops, objects and scene layers beside a folder's costmap and NDT.
//!
//! ```text
//!  <tiles>/chunks.yaml (from map-chunks) ─┐
//!  a Lanelet2 .osm ─▶ lanes::cut ─────────┼─▶ lanes/   ─┐
//!  stop lines      ─▶ cut_stops  ─────────┼─▶ stops/   ─┼─▶ chunks.yaml, version 3
//!  objects         ─▶ cut_objects ────────┼─▶ objects/ ─┤
//!  a world's meshes ─▶ scene::cut ────────┤─▶ scene/   ─┤  (version 3)
//!  a lane layer     ─▶ each item's home ──┘─▶ lanemap/ ─┘  layers.lanemap, next_id
//! ```
//!
//! Each layer given replaces its folder whole (no stale chunk is left from an older
//! write); a layer not given is left as it was.

use std::fs;
use std::path::{Path, PathBuf};

use lanelet_map::yaml::Grid as LaneGrid;
use lanelet_map::{LaneLayer, Origin};
use serde::Serialize;

use crate::items::{cut_objects, cut_stops, ObjectsFile, StopsFile, ITEMS_VERSION};
use crate::scene::{self, Soup};
use crate::{lanes, Layer, Manifest, Object, Stop, TileError};

/// What to write. Leave a field `None` to keep that layer as it is.
#[derive(Debug, Clone, Default)]
pub struct Sources<'a> {
    /// A Lanelet2 map's text, and where its lat/lon points go if they lack `local_x`.
    pub lanes: Option<(&'a str, Origin)>,
    /// The stop lines.
    pub stops: Option<&'a [Stop]>,
    /// The static objects.
    pub objects: Option<&'a [Object]>,
    /// The world's meshes, as soups in map ([`scene::soups_from_world`]).
    pub scene: Option<&'a [Soup]>,
    /// The lane layer (`lanemap-import`'s, or the editor's): each item into its home tile.
    pub lanemap: Option<&'a LaneLayer>,
    /// The whole road graph, for the manifest (relative to the folder, or absolute).
    pub road_graph: Option<PathBuf>,
    /// The datum, for the manifest.
    pub datum: Option<[f64; 2]>,
}

/// Write the layers given into a folder that has a `chunks.yaml`, then the manifest as
/// version 3. Returns the manifest written.
///
/// # Errors
///
/// [`TileError`]: no manifest, a map that can't be read, or a file that can't be written.
pub fn write_layers(dir: &Path, sources: &Sources<'_>) -> Result<Manifest, TileError> {
    let mut manifest = Manifest::read(dir)?;
    let grid = manifest.grid;
    if let Some((osm, origin)) = sources.lanes {
        let files = lanes::cut(osm, origin, &grid)?;
        let n = replace_layer(
            dir,
            Layer::Lanes,
            files.into_iter().map(|(k, t)| (k, Ok(t))),
        )?;
        manifest.layers.insert(Layer::Lanes, n);
    }
    if let Some(stops) = sources.stops {
        let files = cut_stops(&grid, stops).into_iter().map(|(key, stops)| {
            let file = StopsFile {
                version: ITEMS_VERSION,
                stops,
            };
            (
                key,
                yaml("The stop lines whose middle is in this chunk", &file),
            )
        });
        let n = replace_layer(dir, Layer::Stops, files)?;
        manifest.layers.insert(Layer::Stops, n);
    }
    if let Some(objects) = sources.objects {
        let files = cut_objects(&grid, objects)
            .into_iter()
            .map(|(key, objects)| {
                let file = ObjectsFile {
                    version: ITEMS_VERSION,
                    objects,
                };
                (key, yaml("The static objects touching this chunk", &file))
            });
        let n = replace_layer(dir, Layer::Objects, files)?;
        manifest.layers.insert(Layer::Objects, n);
    }
    if let Some(soups) = sources.scene {
        let files = scene::cut(&grid, soups)
            .into_iter()
            .map(|(key, chunk)| (key, chunk.to_bytes().map_err(|e| e.to_string())));
        let n = replace_layer(dir, Layer::Scene, files)?;
        manifest.layers.insert(Layer::Scene, n);
    }
    if let Some(layer) = sources.lanemap {
        let origin = grid.origin();
        let lane_grid = LaneGrid {
            origin: [origin.x, origin.y],
            size: grid.size(),
        };
        let n = layer
            .write_folder(dir, &lane_grid)
            .map_err(|e| TileError::Lanes(e.to_string()))?;
        manifest.layers.insert(Layer::Lanemap, n);
        // Never lowered: ids once given are never given again.
        let next = layer.next_free_id();
        manifest.next_id = Some(manifest.next_id.map_or(next, |old| old.max(next)));
    }
    if sources.road_graph.is_some() {
        manifest.road_graph.clone_from(&sources.road_graph);
    }
    if sources.datum.is_some() {
        manifest.datum = sources.datum;
    }
    manifest.version = Manifest::VERSION;
    manifest.write(dir)?;
    Ok(manifest)
}

/// A small YAML file with a comment on top.
pub(crate) fn yaml(about: &str, value: &impl Serialize) -> Result<String, String> {
    serde_saphyr::to_string(value)
        .map(|body| format!("# {about} (map-tiles; docs/map-tiles.md).\n{body}"))
        .map_err(|e| e.to_string())
}

/// Write a layer's folder afresh: one file per chunk. Returns how many.
fn replace_layer<B: AsRef<[u8]>>(
    dir: &Path,
    layer: Layer,
    files: impl Iterator<Item = (map_chunks::ChunkKey, Result<B, String>)>,
) -> Result<usize, TileError> {
    let folder = dir.join(layer.dir());
    if folder.exists() {
        fs::remove_dir_all(&folder).map_err(|e| TileError::Io(folder.clone(), e))?;
    }
    fs::create_dir_all(&folder).map_err(|e| TileError::Io(folder.clone(), e))?;
    let mut n = 0;
    for (key, text) in files {
        let path = layer.path(dir, key);
        let text = text.map_err(|why| TileError::Bad(path.clone(), why))?;
        fs::write(&path, text).map_err(|e| TileError::Io(path, e))?;
        n += 1;
    }
    Ok(n)
}

/// The road graph's path as the manifest in `dir` should name it: relative when it sits
/// in the folder or beside it (`../campus.osm`), so the two move together.
#[must_use]
pub fn relative_road_graph(dir: &Path, graph: &Path) -> PathBuf {
    let (Ok(dir), Ok(graph)) = (dir.canonicalize(), graph.canonicalize()) else {
        return graph.to_path_buf();
    };
    if let Ok(inside) = graph.strip_prefix(&dir) {
        return inside.to_path_buf();
    }
    match dir.parent().and_then(|up| graph.strip_prefix(up).ok()) {
        Some(beside) => Path::new("..").join(beside),
        None => graph,
    }
}
