//! `--maps DIR`: the map folders the browser streams its chunks from (the screens in the
//! browser, step 3; `docs/designs/2026-12-05_screens-in-the-browser.md`, sections 7 and 9).
//! No ROS: the folders, their `rev`, and the cache rule.
//!
//! ```text
//!  DIR/                       GET /api/maps   [{"map":"campus","rev":"…","layers":[…]}]
//!  └── campus/                GET /maps/campus/chunks/scene/3_14.bin?rev=…  (its .br or .gz
//!      ├── chunks/chunks.yaml      as made by pixi run campus; never compressed here)
//!      ├── chunks/<layer>/i_j.*
//!      ├── campus.sdf, lanes.yaml, textures/…
//! ```
//!
//! **`rev`** (R4): the newest file anywhere in the map's folder and the whole folder's size,
//! `<seconds>-<bytes>`, not `chunks.yaml`'s alone: `ndt-chunks` writes `ndt/` without
//! touching it. Looked at again every [`REFRESH`]. A file asked for with `?rev=` never
//! changes under that address (a new `rev` is a new address), so it is cached for good
//! ([`IMMUTABLE`]); without it, asked again each time ([`NO_CACHE`]).

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, RwLock};
use std::time::{Duration, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

/// How often the maps' `rev` is worked out again.
pub const REFRESH: Duration = Duration::from_secs(10);
/// A file asked for with its `rev`: the address changes when the file does.
pub const IMMUTABLE: &str = "public, max-age=31536000, immutable";
/// A file asked for without one: asked again each time (a 304 when unchanged).
pub const NO_CACHE: &str = "no-cache";

/// One map `/api/maps` lists.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct MapInfo {
    /// Its folder's name under `DIR`.
    pub map: String,
    /// Its revision ([`rev`]).
    pub rev: String,
    /// The layers its `chunks.yaml` lists (any name: the browser skips one it doesn't know).
    pub layers: Vec<String>,
}

/// The maps under `DIR`, shared by the routes and every socket's `maps` frame.
#[derive(Clone, Debug)]
pub struct Maps {
    dir: PathBuf,
    list: Arc<RwLock<Vec<MapInfo>>>,
}

impl Maps {
    /// The maps under `dir`, looked at now.
    ///
    /// # Errors
    ///
    /// `dir` isn't a folder, or is itself one map (give the folder above it).
    pub fn open(dir: &Path) -> Result<Self, String> {
        if !dir.is_dir() {
            return Err(format!("--maps {}: not a folder", dir.display()));
        }
        if dir.join("chunks").join("chunks.yaml").is_file() {
            return Err(format!(
                "--maps {}: that is one map; give the folder that holds it ({})",
                dir.display(),
                dir.parent().unwrap_or(dir).display()
            ));
        }
        let maps = Self {
            dir: dir.to_owned(),
            list: Arc::default(),
        };
        maps.refresh();
        Ok(maps)
    }

    /// The folder served under `/maps/`.
    #[must_use]
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Look at the folders again: their `rev` and layers.
    pub fn refresh(&self) {
        let found = scan(&self.dir);
        *self.list.write().unwrap_or_else(|p| p.into_inner()) = found;
    }

    /// Every map, by name.
    #[must_use]
    pub fn list(&self) -> Vec<MapInfo> {
        self.list.read().unwrap_or_else(|p| p.into_inner()).clone()
    }

    /// The map the cars drive on, for the `maps` frame: `campus` if there is one, else the
    /// first by name. (Which map each car loaded is a Future Improvement of the design.)
    #[must_use]
    pub fn default_map(&self) -> Option<views_wire::Maps> {
        let list = self.list();
        list.iter()
            .find(|m| m.map == "campus")
            .or_else(|| list.first())
            .map(|m| views_wire::Maps {
                map: m.map.clone(),
                rev: m.rev.clone(),
            })
    }
}

/// Every map folder under `dir` (one with `chunks/chunks.yaml`), by name.
#[must_use]
pub fn scan(dir: &Path) -> Vec<MapInfo> {
    let Ok(entries) = fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut found: Vec<MapInfo> = entries
        .flatten()
        .filter_map(|e| {
            let folder = e.path();
            let manifest = fs::read_to_string(folder.join("chunks").join("chunks.yaml")).ok()?;
            let map = e.file_name().into_string().ok()?;
            if map.starts_with('.') {
                return None;
            }
            Some(MapInfo {
                rev: rev(&folder),
                layers: layers(&manifest),
                map,
            })
        })
        .collect();
    found.sort_by(|a, b| a.map.cmp(&b.map));
    found
}

/// A map folder's revision: the newest file in it (seconds) and all its files' bytes.
/// Any file rewritten (a layer rebuilt, a picture changed) changes one or the other.
#[must_use]
pub fn rev(folder: &Path) -> String {
    let (mut newest, mut bytes) = (0u64, 0u64);
    let mut todo = vec![folder.to_path_buf()];
    while let Some(here) = todo.pop() {
        let Ok(entries) = fs::read_dir(&here) else {
            continue;
        };
        for entry in entries.flatten() {
            // Follows links: a map folder may be linked in (the worktrees' maps/).
            let Ok(meta) = fs::metadata(entry.path()) else {
                continue;
            };
            if meta.is_dir() {
                todo.push(entry.path());
            } else if meta.is_file() {
                bytes += meta.len();
                let at = meta
                    .modified()
                    .ok()
                    .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                    .map_or(0, |d| d.as_secs());
                newest = newest.max(at);
            }
        }
    }
    format!("{newest}-{bytes}")
}

#[derive(Deserialize)]
struct Manifest {
    #[serde(default)]
    layers: Option<std::collections::BTreeMap<String, serde_yaml_ng::Value>>,
}

/// The layers a `chunks.yaml` lists; a version 1 file (no `layers`): costmap and NDT.
#[must_use]
pub fn layers(manifest: &str) -> Vec<String> {
    match serde_yaml_ng::from_str::<Manifest>(manifest) {
        Ok(Manifest {
            layers: Some(listed),
        }) => listed.into_keys().collect(),
        Ok(Manifest { layers: None }) => ["fine", "coarse", "ndt"].map(str::to_owned).to_vec(),
        Err(_) => Vec::new(),
    }
}

/// The Cache-Control for a request under `/maps/`: [`IMMUTABLE`] with a `rev=` in its
/// query, else [`NO_CACHE`].
#[must_use]
pub fn cache_control(query: Option<&str>) -> &'static str {
    let has_rev = query.is_some_and(|q| {
        q.split('&')
            .any(|pair| pair.strip_prefix("rev=").is_some_and(|v| !v.is_empty()))
    });
    if has_rev {
        IMMUTABLE
    } else {
        NO_CACHE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map_folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("aav-web-maps-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let campus = dir.join("campus");
        fs::create_dir_all(campus.join("chunks/ndt")).unwrap();
        fs::write(
            campus.join("chunks/chunks.yaml"),
            "version: 3\norigin: [0, 0]\nsize: 64\nlayers: {coarse: 1, ndt: 1, scene: 1}\n",
        )
        .unwrap();
        fs::write(campus.join("chunks/ndt/0_0.pcd"), b"points").unwrap();
        dir
    }

    #[test]
    fn maps_are_listed_with_their_layers() {
        let dir = map_folder("list");
        let maps = Maps::open(&dir).unwrap();
        let list = maps.list();
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].map, "campus");
        assert_eq!(list[0].layers, ["coarse", "ndt", "scene"]);
        assert_eq!(maps.default_map().map(|m| m.map).as_deref(), Some("campus"));
        let json = serde_json::to_string(&list).unwrap();
        assert!(json.starts_with(r#"[{"map":"campus","rev":""#), "{json}");
        // One map given for the folder of maps: said plainly.
        assert!(Maps::open(&dir.join("campus"))
            .unwrap_err()
            .contains("give the folder"));
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn a_rebuilt_ndt_chunk_changes_the_rev() {
        // R4: ndt-chunks writes ndt/ without touching chunks.yaml.
        let dir = map_folder("rev");
        let campus = dir.join("campus");
        let before = rev(&campus);
        assert_eq!(rev(&campus), before, "the same folder, the same rev");
        fs::write(campus.join("chunks/ndt/0_0.pcd"), b"more points").unwrap();
        let after = rev(&campus);
        assert_ne!(after, before);
        // The same size, written later: the time moves.
        let file = fs::File::options()
            .write(true)
            .open(campus.join("chunks/ndt/0_0.pcd"))
            .unwrap();
        file.set_modified(std::time::SystemTime::now() + Duration::from_secs(5))
            .unwrap();
        assert_ne!(rev(&campus), after);
        let maps = Maps::open(&dir).unwrap();
        let old = maps.list()[0].rev.clone();
        fs::write(campus.join("chunks/ndt/1_0.pcd"), b"x").unwrap();
        maps.refresh();
        assert_ne!(maps.list()[0].rev, old, "refresh sees it");
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn a_file_with_its_rev_is_cached_for_good() {
        assert_eq!(cache_control(Some("rev=1-2")), IMMUTABLE);
        assert_eq!(cache_control(Some("x=1&rev=1-2")), IMMUTABLE);
        assert_eq!(cache_control(Some("rev=")), NO_CACHE);
        assert_eq!(cache_control(None), NO_CACHE);
        assert_eq!(
            layers("origin: [0, 0]\nsize: 64\n"),
            ["fine", "coarse", "ndt"]
        );
    }
}
