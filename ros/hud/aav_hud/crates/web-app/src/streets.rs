//! The MAP view's street map (TODO 330; `world_view::campus_map` reads it): the files the
//! dash's map window already reads, from `--maps DIR`. No ROS, read only.
//!
//! | Address | What |
//! |---|---|
//! | `/api/streets` | where the two below are, with their revision; `null` without a street map: the browser draws the plain map |
//! | `/maps/streets/ottawa.pmtiles?rev=` | the street map as it is (41 MB), by the `/maps/` route: the browser asks only for parts of it (HTTP ranges, about 35 KB a tile) |
//! | `/api/streets/lots.osm?rev=` | `DIR/carla/carleton.osm` with only its parking lots, fields and storeys (6 MB to 50 KB): made once, then kept |
//!
//! These two files only: no path comes from the browser.

use std::{
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::UNIX_EPOCH,
};

use serde::Serialize;

/// The street map, under `--maps DIR` (`pixi run get street-map`).
const STREET_MAP: &str = "streets/ottawa.pmtiles";
/// OpenStreetMap's export of the campus (`pixi run get carla-osm`).
const CAMPUS_OSM: &str = "carla/carleton.osm";
/// Where the browser gets the trimmed export.
pub const LOTS: &str = "/api/streets/lots.osm";

/// `/api/streets`'s answer.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Listed {
    /// The street map's address.
    pub file: String,
    /// The lots' address; `None`: no export on this computer.
    pub lots: Option<String>,
}

/// The trimmed export, and the revision it was made from.
type Trimmed = Option<(String, Arc<String>)>;

/// The street map's files under one `--maps` folder.
#[derive(Debug, Clone)]
pub struct Streets {
    dir: PathBuf,
    trimmed: Arc<Mutex<Trimmed>>,
}

impl Streets {
    /// The files under `dir` (looked at each time they are asked for).
    #[must_use]
    pub fn new(dir: &Path) -> Self {
        Self {
            dir: dir.to_owned(),
            trimmed: Arc::default(),
        }
    }

    /// What this computer has; `None` without a street map.
    #[must_use]
    pub fn listed(&self) -> Option<Listed> {
        let map = rev(&self.dir.join(STREET_MAP))?;
        Some(Listed {
            file: format!("/maps/{STREET_MAP}?rev={map}"),
            lots: rev(&self.dir.join(CAMPUS_OSM)).map(|rev| format!("{LOTS}?rev={rev}")),
        })
    }

    /// The trimmed export; `None` without one. Reads the file the first time, and again
    /// when it changed: not on a server's async thread.
    #[must_use]
    pub fn lots(&self) -> Option<Arc<String>> {
        let file = self.dir.join(CAMPUS_OSM);
        let now = rev(&file)?;
        let mut kept = self.trimmed.lock().unwrap_or_else(|p| p.into_inner());
        if let Some((rev, text)) = &*kept {
            if *rev == now {
                return Some(Arc::clone(text));
            }
        }
        let whole = std::fs::read_to_string(&file).ok()?;
        let text = Arc::new(map_core::campus::brief_osm(&whole));
        *kept = Some((now, Arc::clone(&text)));
        Some(text)
    }
}

/// A file's revision: when it was written and its size, as the maps' own.
fn rev(file: &Path) -> Option<String> {
    let meta = std::fs::metadata(file).ok().filter(|m| m.is_file())?;
    let written = meta.modified().ok()?.duration_since(UNIX_EPOCH).ok()?;
    Some(format!("{}-{}", written.as_secs(), meta.len()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn only_what_is_there_is_listed() {
        let dir = std::env::temp_dir().join(format!("aav-web-streets-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("streets")).unwrap();
        fs::create_dir_all(dir.join("carla")).unwrap();
        let streets = Streets::new(&dir);
        assert!(streets.listed().is_none() && streets.lots().is_none());
        fs::write(dir.join(STREET_MAP), b"PMTiles").unwrap();
        let listed = streets.listed().unwrap();
        assert!(listed.file.starts_with("/maps/streets/ottawa.pmtiles?rev="));
        assert!(listed.file.ends_with("-7") && listed.lots.is_none());
        // The export comes trimmed, and again when it changes.
        let osm = |levels: u32| {
            format!(
                "<osm><node id=\"1\" lat=\"45\" lon=\"-75\"/><way id=\"9\">\
                 <tag k=\"building\" v=\"yes\"/><tag k=\"building:levels\" v=\"{levels}\"/>\
                 </way></osm>"
            )
        };
        fs::write(dir.join(CAMPUS_OSM), osm(3)).unwrap();
        assert!(streets.listed().unwrap().lots.unwrap().starts_with(LOTS));
        let first = streets.lots().unwrap();
        assert!(first.contains("building:levels") && !first.contains("<node"));
        assert!(Arc::ptr_eq(&first, &streets.lots().unwrap()), "kept");
        fs::write(dir.join(CAMPUS_OSM), osm(12)).unwrap();
        assert!(streets.lots().unwrap().contains("12"));
        let _ = fs::remove_dir_all(dir);
    }
}
