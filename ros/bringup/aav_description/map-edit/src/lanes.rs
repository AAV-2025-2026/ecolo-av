//! The lane layer's edits (the lane layer plan, step 8): a person moves a lane line, a
//! point of one, or changes its paint; the save is a **new** tiles folder.
//!
//! ```text
//!  maps/campus/chunks-<n>/ ─▶ LaneEditor::open ─ apply(LaneEdit) / undo ─▶ save ─▶ chunks-<n+1>/
//!   (never written)            the link noted       validated first          edits.yaml says from
//! ```
//!
//! **One history** (the map joiner's design, §6): every writer starts from what the link
//! (`maps/campus/chunks`) names and writes `chunks-<n+1>/`; only Approve moves the link. So
//! a save is refused if the link names another folder than when the editor opened, and
//! never writes over a folder. Until the first join `chunks` is a real folder: the check is
//! then that it is still the same one. Approve (`tiles::JoinView::approve`, the joiner's
//! step 5) is shared with the joins.
//!
//! The new folder shares every other layer's files with the one opened (hard links, a copy
//! where the disk can't); only `lanemap/`, `chunks.yaml` and `edits.yaml` are its own.

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

pub use lanelet_map::{Checks, Paint};
use lanelet_map::{LaneLayer, LayerError};
use map_tiles::write::{write_layers, Sources};
use serde_json::{json, Value};

/// A lane id (lines, lanes and stop lines share one id space).
pub type Id = i64;

/// The link every reader opens, beside the tiles folders (`maps/campus/chunks`).
pub const LINK: &str = "chunks";
/// The record of a save, in the folder it wrote.
pub const EDITS: &str = "edits.yaml";

/// One change to the lane layer.
#[derive(Debug, Clone, PartialEq)]
pub enum LaneEdit {
    /// A line's points, all of them (drawn again, or snapped).
    MoveLine {
        /// The line.
        line: Id,
        /// Its new points, map frame, m.
        points: Vec<[f64; 2]>,
    },
    /// One point of a line, dragged.
    MovePoint {
        /// The line.
        line: Id,
        /// Which point.
        index: usize,
        /// Where to, map frame, m.
        to: [f64; 2],
    },
    /// A line's paint.
    Paint {
        /// The line.
        line: Id,
        /// The new paint.
        paint: Paint,
    },
}

impl LaneEdit {
    /// The line it changes.
    #[must_use]
    pub fn line(&self) -> Id {
        match self {
            Self::MoveLine { line, .. }
            | Self::MovePoint { line, .. }
            | Self::Paint { line, .. } => *line,
        }
    }

    /// One line for the save's record.
    #[must_use]
    pub fn describe(&self) -> String {
        match self {
            Self::MoveLine { line, points } => {
                format!("line {line}: {} points drawn", points.len())
            }
            Self::MovePoint { line, index, to } => {
                format!("line {line}: point {index} to [{:.3}, {:.3}]", to[0], to[1])
            }
            Self::Paint { line, paint } => format!("line {line}: paint {}", paint.word()),
        }
    }
}

/// Why an edit or a save was refused.
#[derive(Debug)]
pub enum LaneEditError {
    /// The folder's lane layer couldn't be read (or has a validator error).
    Layer(LayerError),
    /// No line with this id.
    NoLine(Id),
    /// The line has no point with this index.
    NoPoint(Id, usize),
    /// A line needs two points or more.
    TooShort(Id),
    /// The link names another folder than when the editor opened: one history.
    LinkMoved {
        /// What it named then.
        then: Option<PathBuf>,
        /// What it names now.
        now: Option<PathBuf>,
    },
    /// The edited layer has a validator error: nothing written.
    Invalid(Vec<String>),
    /// A file couldn't be written.
    Write(String),
}

impl fmt::Display for LaneEditError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Layer(e) => e.fmt(f),
            Self::NoLine(id) => write!(f, "no line {id} in the lane layer"),
            Self::NoPoint(id, i) => write!(f, "line {id} has no point {i}"),
            Self::TooShort(id) => write!(f, "line {id}: two points or more"),
            Self::LinkMoved { then, now } => write!(
                f,
                "the map changed while it was open (the link named {}, now {}): open it again \
                 and redo the edits on the current map",
                show(then.as_deref()),
                show(now.as_deref())
            ),
            Self::Invalid(errors) => write!(
                f,
                "the edited lane layer has {} error(s), nothing saved: {}",
                errors.len(),
                errors.join("; ")
            ),
            Self::Write(why) => f.write_str(why),
        }
    }
}

fn show(path: Option<&Path>) -> String {
    path.map_or_else(|| "nothing".into(), |p| p.display().to_string())
}

impl std::error::Error for LaneEditError {}

/// The lane layer of one tiles folder, being edited: the layer read never changes, the
/// edits are a list (undo takes the last off).
#[derive(Debug, Clone)]
pub struct LaneEditor {
    folder: PathBuf,
    read: LaneLayer,
    link_then: Option<PathBuf>,
    edits: Vec<LaneEdit>,
}

impl LaneEditor {
    /// Open a tiles folder's lane layer (`maps/campus/chunks-<n>`), noting what the link
    /// beside it names now.
    ///
    /// # Errors
    ///
    /// [`LaneEditError::Layer`]: no lane layer there, a tile missing or bad.
    pub fn open(folder: &Path) -> Result<Self, LaneEditError> {
        let (read, _) = LaneLayer::load(folder).map_err(LaneEditError::Layer)?;
        Ok(Self {
            folder: folder.to_path_buf(),
            read,
            link_then: link_names(folder),
            edits: Vec::new(),
        })
    }

    /// The folder opened.
    #[must_use]
    pub fn folder(&self) -> &Path {
        &self.folder
    }

    /// The edits so far, oldest first.
    #[must_use]
    pub fn edits(&self) -> &[LaneEdit] {
        &self.edits
    }

    /// The layer with every edit made.
    #[must_use]
    pub fn layer(&self) -> LaneLayer {
        let mut layer = self.read.clone();
        for edit in &self.edits {
            // Each was checked when it was made.
            let _ = apply_to(&mut layer, edit);
        }
        layer
    }

    /// Make an edit.
    ///
    /// # Errors
    ///
    /// No such line or point, or a line left with fewer than two points: nothing changes.
    pub fn apply(&mut self, edit: LaneEdit) -> Result<(), LaneEditError> {
        apply_to(&mut self.layer(), &edit)?;
        self.edits.push(edit);
        Ok(())
    }

    /// The kerb check on the edited layer against the folder's measured kerbs (`kerbs/`):
    /// warnings only, none when the folder has no kerbs (map-tiles' `kerb_check`).
    ///
    /// # Errors
    ///
    /// A kerbs file that can't be read, in words.
    pub fn kerb_warnings(&self) -> Result<Vec<map_tiles::kerb_check::KerbWarning>, String> {
        map_tiles::kerb_check::check_folder(&self.folder, &self.layer()).map_err(|e| e.to_string())
    }

    /// Take the last edit back; `None` if there is none.
    pub fn undo(&mut self) -> Option<LaneEdit> {
        self.edits.pop()
    }

    /// Save: the edited layer, validated (`checks`: the car's numbers), into a new folder
    /// `chunks-<n+1>/` beside the one opened, every other layer shared with it. Returns the
    /// new folder.
    ///
    /// # Errors
    ///
    /// [`LaneEditError::LinkMoved`] (one history), [`LaneEditError::Invalid`] (a validator
    /// error: nothing written), [`LaneEditError::Write`].
    pub fn save(&self, checks: &Checks) -> Result<PathBuf, LaneEditError> {
        let now = link_names(&self.folder);
        if now != self.link_then {
            return Err(LaneEditError::LinkMoved {
                then: self.link_then.clone(),
                now,
            });
        }
        let layer = self.layer();
        let report = lanelet_map::validate::validate(&layer, checks);
        if !report.ok() {
            return Err(LaneEditError::Invalid(
                report.errors().map(ToString::to_string).collect(),
            ));
        }
        let parent = self.folder.parent().unwrap_or_else(|| Path::new("."));
        let out = parent.join(format!("{LINK}-{}", next_number(parent)));
        let partial = out.with_extension("partial");
        let write = |e: String| LaneEditError::Write(e);
        if partial.exists() {
            fs::remove_dir_all(&partial)
                .map_err(|e| write(format!("{}: {e}", partial.display())))?;
        }
        share_tree(&self.folder, &partial).map_err(write)?;
        write_layers(
            &partial,
            &Sources {
                stops: None,
                objects: None,
                scene: None,
                lanemap: Some(&layer),
                datum: None,
            },
        )
        .map_err(|e| write(e.to_string()))?;
        let record = json!({
            // The folder's real name: opened through the link, the folder it names.
            "from": fs::canonicalize(&self.folder)
                .unwrap_or_else(|_| self.folder.clone())
                .file_name()
                .map(|n| n.to_string_lossy().into_owned()),
            "at_unix_s": std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_secs()),
            "edits": self.edits.iter().map(LaneEdit::describe).collect::<Vec<_>>(),
        });
        let text = serde_saphyr::to_string(&record).map_err(|e| write(e.to_string()))?;
        let edits = partial.join(EDITS);
        fs::write(
            &edits,
            format!("# The lane edits this folder was saved with (map-edit, lanes.rs).\n{text}"),
        )
        .map_err(|e| write(format!("{}: {e}", edits.display())))?;
        fs::rename(&partial, &out).map_err(|e| write(format!("{}: {e}", out.display())))?;
        Ok(out)
    }
}

/// Check an edit against a layer and make it there.
fn apply_to(layer: &mut LaneLayer, edit: &LaneEdit) -> Result<(), LaneEditError> {
    let id = edit.line();
    let line = layer
        .lines
        .iter_mut()
        .find(|l| l.id == id)
        .ok_or(LaneEditError::NoLine(id))?;
    match edit {
        LaneEdit::MoveLine { points, .. } => {
            if points.len() < 2 {
                return Err(LaneEditError::TooShort(id));
            }
            line.points.clone_from(points);
        }
        LaneEdit::MovePoint { index, to, .. } => {
            *line
                .points
                .get_mut(*index)
                .ok_or(LaneEditError::NoPoint(id, *index))? = *to;
        }
        LaneEdit::Paint { paint, .. } => line.paint = *paint,
    }
    Ok(())
}

/// What the link beside a tiles folder names: its target, resolved; the folder itself if
/// it is a real folder (the link not built yet); `None` if there is none.
#[must_use]
pub fn link_names(folder: &Path) -> Option<PathBuf> {
    let link = folder.parent()?.join(LINK);
    fs::canonicalize(link).ok()
}

/// The next free `chunks-<n>` number in a folder: one past the highest there (`chunks`
/// itself counts as 0).
#[must_use]
pub fn next_number(parent: &Path) -> u32 {
    let highest = fs::read_dir(parent)
        .into_iter()
        .flatten()
        .filter_map(Result::ok)
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            name.strip_prefix(&format!("{LINK}-"))
                .and_then(|n| n.split('.').next().and_then(|n| n.parse::<u32>().ok()))
        })
        .max()
        .unwrap_or(0);
    highest + 1
}

/// Make `to` hold `from`'s files, hard-linked (copied where the disk can't), but for the
/// lane layer (written afresh), the manifest (copied: it is written again), and the last
/// save's record and approval (a new folder is not approved).
fn share_tree(from: &Path, to: &Path) -> Result<(), String> {
    fs::create_dir_all(to).map_err(|e| format!("{}: {e}", to.display()))?;
    for entry in fs::read_dir(from).map_err(|e| format!("{}: {e}", from.display()))? {
        let entry = entry.map_err(|e| e.to_string())?;
        let name = entry.file_name();
        if name == lanelet_map::yaml::FOLDER || name == EDITS || name == map_tiles::link::APPROVAL {
            continue;
        }
        let (src, dst) = (entry.path(), to.join(&name));
        let kind = entry.file_type().map_err(|e| e.to_string())?;
        if kind.is_dir() {
            share_tree(&src, &dst)?;
        } else if name == map_tiles::manifest::FILE {
            fs::copy(&src, &dst).map_err(|e| format!("{}: {e}", dst.display()))?;
        } else if fs::hard_link(&src, &dst).is_err() {
            fs::copy(&src, &dst).map_err(|e| format!("{}: {e}", dst.display()))?;
        }
    }
    Ok(())
}

/// The value a save writes `from:` as, for a test.
#[must_use]
pub fn saved_from(folder: &Path) -> Option<String> {
    let text = fs::read_to_string(folder.join(EDITS)).ok()?;
    let value: Value = serde_saphyr::from_str(&text).ok()?;
    value["from"].as_str().map(str::to_owned)
}
