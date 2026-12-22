//! The `kerbs/` layer written (the map joiner's design §4): `kerbs/i_j.yaml`, each kerb
//! whole in the chunk of its middle, read whole by [`crate::kerb_check::read_kerbs`].
//!
//! | Rule | Why |
//! |---|---|
//! | written only into a folder not yet approved (`tile-join`'s new one) | an approved folder may be in use: it is never written over (§6) |
//! | an area baked again replaces its own kerbs (`area:`), others' stay | the newest drives win, as in `tile-join` |
//! | new ids after the folder's highest | the kerbs' own ids, per layer, never reused |
//! | a changed file is written beside and renamed over, its `.gz`/`.br` removed | never written through a hard link to the folder joined from |

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use map_chunks::Point;
use serde::Serialize;

use super::KerbLine;
use crate::kerb_check::{Kerb, KerbsFile, FOLDER};
use crate::link::APPROVAL;
use crate::manifest::Manifest;
use crate::TileError;

/// The kerbs file's version.
pub const VERSION: u32 = 1;

/// What a write did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Written {
    /// Kerbs written for the area.
    pub added: usize,
    /// The area's old kerbs taken out.
    pub replaced: usize,
    /// The files written or removed.
    pub files: Vec<PathBuf>,
}

#[derive(Serialize)]
struct FileOut<'a> {
    version: u32,
    kerbs: &'a [Kerb],
}

fn io_at(path: &Path) -> impl FnOnce(io::Error) -> TileError + '_ {
    move |e| TileError::Io(path.to_path_buf(), e)
}

/// Remove a file and its web copies; missing is fine.
fn unlink(path: &Path) -> Result<(), TileError> {
    for packed in ["gz", "br"] {
        let mut name = path.as_os_str().to_owned();
        name.push(format!(".{packed}"));
        let name = PathBuf::from(name);
        match fs::remove_file(&name) {
            Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(TileError::Io(name, e)),
            _ => {}
        }
    }
    match fs::remove_file(path) {
        Err(e) if e.kind() != io::ErrorKind::NotFound => Err(TileError::Io(path.to_path_buf(), e)),
        _ => Ok(()),
    }
}

/// Write `area`'s kerb lines into the tiles folder `dir`'s `kerbs/`, replacing the kerbs
/// that area had there.
///
/// # Errors
///
/// [`TileError`]: the folder approved (refused, nothing written), its manifest or a kerbs
/// file unreadable, or a file that can't be written.
pub fn write(dir: &Path, area: &str, lines: &[KerbLine]) -> Result<Written, TileError> {
    if dir.join(APPROVAL).exists() {
        return Err(TileError::Bad(
            dir.to_path_buf(),
            "approved, so maybe in use: kerbs go only into a folder not yet approved \
             (join again with tile-join, then kerb-bake the new folder)"
                .into(),
        ));
    }
    let grid = Manifest::read(dir)?.grid;
    let folder = dir.join(FOLDER);
    let mut files: BTreeMap<String, Vec<Kerb>> = BTreeMap::new();
    if folder.is_dir() {
        for entry in fs::read_dir(&folder).map_err(io_at(&folder))? {
            let path = entry.map_err(io_at(&folder))?.path();
            let Some(stem) = path
                .file_name()
                .and_then(|n| n.to_str())
                .and_then(|n| n.strip_suffix(".yaml"))
            else {
                continue;
            };
            let text = fs::read_to_string(&path).map_err(io_at(&path))?;
            let file: KerbsFile = serde_saphyr::from_str(&text)
                .map_err(|e| TileError::Bad(path.clone(), e.to_string()))?;
            files.insert(stem.to_owned(), file.kerbs);
        }
    }
    let mut next = files.values().flatten().map(|k| k.id).max().unwrap_or(0) + 1;
    let mut changed: BTreeSet<String> = BTreeSet::new();
    let mut written = Written::default();
    for (stem, kerbs) in &mut files {
        let before = kerbs.len();
        kerbs.retain(|k| k.area.as_deref() != Some(area));
        if kerbs.len() != before {
            written.replaced += before - kerbs.len();
            changed.insert(stem.clone());
        }
    }
    for line in lines {
        let [x, y] = line.middle();
        let stem = grid.key_at(Point::new(x, y)).to_string();
        files.entry(stem.clone()).or_default().push(Kerb {
            id: next,
            area: Some(area.to_owned()),
            height_m: (line.height_m * 1000.0).round() / 1000.0,
            drives: line.drives,
            points: line
                .points
                .iter()
                .map(|p| p.map(|v| (v * 1000.0).round() / 1000.0))
                .collect(),
        });
        next += 1;
        written.added += 1;
        changed.insert(stem);
    }
    if !changed.is_empty() {
        fs::create_dir_all(&folder).map_err(io_at(&folder))?;
    }
    for stem in &changed {
        let path = folder.join(format!("{stem}.yaml"));
        let kerbs = files.get(stem).map_or(&[][..], Vec::as_slice);
        unlink(&path)?;
        if !kerbs.is_empty() {
            let text = crate::write::yaml(
                "The kerbs measured from drives: kerb-bake, the map joiner's step 9",
                &FileOut {
                    version: VERSION,
                    kerbs,
                },
            )
            .map_err(|e| TileError::Bad(path.clone(), e))?;
            let part = folder.join(format!(".{stem}.yaml.part"));
            fs::write(&part, text).map_err(io_at(&part))?;
            fs::rename(&part, &path).map_err(io_at(&path))?;
        }
        written.files.push(path);
    }
    Ok(written)
}
