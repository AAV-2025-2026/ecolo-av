//! The campus tiles' folders and the link every reader opens (the map joiner, §6).
//!
//! ```text
//!  maps/campus/
//!  ├── chunks -> chunks-7      the link: what every reader opens
//!  ├── chunks-0/               the tiles before the first join (approved: they were in use)
//!  ├── chunks-6/  approval.yaml
//!  └── chunks-7/  approval.yaml   a join or a lane save writes chunks-8/ next
//! ```
//!
//! | Rule | Why |
//! |---|---|
//! | a writer never writes over a folder: it makes `chunks-<n+1>/` | undo is pointing the link back |
//! | only [`approve`] (the editor's Approve) or `map-current` moves the link, only to an approved folder | no reader opens a folder nobody checked |
//! | [`approve`] refuses unless the folder was made from the one the link names now | two writers from one folder: approving the second would drop the first |
//! | the first time, a real `chunks/` moves to `chunks-0/` and the link is made ([`adopt`]) | one shape from then on |
//!
//! `tools/map_current.py` and the launch files keep the same rules in Python
//! (`aav_description.tiles_link`).

use std::fmt;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::Manifest;

/// The link's name, beside the numbered folders.
pub const LINK: &str = "chunks";
/// Where a real `chunks/` goes on the first move.
pub const FIRST: &str = "chunks-0";
/// The approval, in the folder approved (never copied to a new folder).
pub const APPROVAL: &str = "approval.yaml";
/// A lane save's record, in the folder it wrote (map-edit's `lanes.rs`; never copied).
pub const EDITS: &str = "edits.yaml";
/// Who approved `chunks-0`: nobody pressed Approve, it was the map in use.
pub const IN_USE_BEFORE: &str = "in use before the map joiner (map-current)";

/// Why the link couldn't be read or moved.
#[derive(Debug)]
pub enum LinkError {
    /// A file couldn't be read or written.
    Io(PathBuf, io::Error),
    /// A file isn't what it should be.
    Bad(PathBuf, String),
    /// Not a `chunks-<n>` folder.
    NotNumbered(PathBuf),
    /// No `approval.yaml`: the link may not name it.
    NotApproved(PathBuf),
    /// Approved already.
    Approved(PathBuf),
    /// The folder says nothing of what it was made from.
    NoFrom(PathBuf),
    /// It was made from another folder than the one the link names now.
    Stale {
        /// The folder.
        folder: PathBuf,
        /// What it was made from.
        from: String,
        /// What the link names now.
        now: String,
    },
    /// `chunks-0` is there already: the first move can't be made.
    FirstThere(PathBuf),
    /// No name given for the approval.
    NoName,
}

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(path, e) => write!(f, "{}: {e}", path.display()),
            Self::Bad(path, why) => write!(f, "{}: {why}", path.display()),
            Self::NotNumbered(path) => write!(f, "{}: not a chunks-<n> folder", path.display()),
            Self::NotApproved(path) => write!(
                f,
                "{}: not approved: check it in the map editor and press Approve",
                path.display()
            ),
            Self::Approved(path) => write!(f, "{}: approved already", path.display()),
            Self::NoFrom(path) => write!(
                f,
                "{}: no record of the folder it was made from (no joined: record, no edits.yaml)",
                path.display()
            ),
            Self::Stale { folder, from, now } => write!(
                f,
                "{} was made from {from}, but the link names {now} now: re-join (or save again) \
                 on the current map",
                folder.display()
            ),
            Self::FirstThere(path) => write!(
                f,
                "{} is there already: move it away before the first join",
                path.display()
            ),
            Self::NoName => write!(f, "who approves? a name"),
        }
    }
}

impl std::error::Error for LinkError {}

fn io_at(path: &Path) -> impl FnOnce(io::Error) -> LinkError + '_ {
    move |e| LinkError::Io(path.to_path_buf(), e)
}

/// `approval.yaml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Approval {
    /// Who approved it (DQ7: a named person).
    pub approved_by: String,
    /// When (UTC, `2026-12-21T15:02Z`).
    pub at: String,
}

/// n for a `chunks-<n>` name.
#[must_use]
pub fn number_of(name: &str) -> Option<u32> {
    name.strip_prefix("chunks-")?.parse().ok()
}

/// Is `parent/chunks` the link (not a real folder, not missing)?
#[must_use]
pub fn is_link(parent: &Path) -> bool {
    fs::symlink_metadata(parent.join(LINK)).is_ok_and(|m| m.file_type().is_symlink())
}

/// The folder `parent/chunks` opens, resolved (a real `chunks/` is itself); `None` if
/// there is none.
#[must_use]
pub fn linked(parent: &Path) -> Option<PathBuf> {
    fs::canonicalize(parent.join(LINK)).ok()
}

/// A folder's approval, if it has one.
///
/// # Errors
///
/// [`LinkError`]: the file can't be read or isn't an approval.
pub fn approval(folder: &Path) -> Result<Option<Approval>, LinkError> {
    let path = folder.join(APPROVAL);
    match fs::read_to_string(&path) {
        Ok(text) => serde_saphyr::from_str(&text)
            .map(Some)
            .map_err(|e| LinkError::Bad(path, e.to_string())),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(LinkError::Io(path, e)),
    }
}

/// Write a folder's `approval.yaml` (a new file: never over one).
///
/// # Errors
///
/// [`LinkError::Approved`] if it has one; [`LinkError::NoName`]; a write that fails.
pub fn write_approval(folder: &Path, approved_by: &str, at: &str) -> Result<Approval, LinkError> {
    let path = folder.join(APPROVAL);
    if path.exists() {
        return Err(LinkError::Approved(folder.to_path_buf()));
    }
    let approved_by = approved_by.trim();
    if approved_by.is_empty() {
        return Err(LinkError::NoName);
    }
    let record = Approval {
        approved_by: approved_by.to_owned(),
        at: at.to_owned(),
    };
    let text = serde_saphyr::to_string(&record)
        .map_err(|e| LinkError::Bad(path.clone(), e.to_string()))?;
    fs::write(
        &path,
        format!("# Approved: readers may open this folder (the map joiner, map-edit).\n{text}"),
    )
    .map_err(io_at(&path))?;
    Ok(record)
}

/// The folder this one was made from (its name): a lane save's `edits.yaml` says so, else
/// a join's newest `joined:` record (neither writer copies the other's record). `chunks`,
/// written before the first move, means `chunks-0`.
///
/// # Errors
///
/// [`LinkError`]: a record that can't be read.
pub fn made_from(folder: &Path) -> Result<Option<String>, LinkError> {
    #[derive(Deserialize)]
    struct Edits {
        from: Option<String>,
    }
    let edits = folder.join(EDITS);
    let from = match fs::read_to_string(&edits) {
        Ok(text) => {
            serde_saphyr::from_str::<Edits>(&text)
                .map_err(|e| LinkError::Bad(edits.clone(), e.to_string()))?
                .from
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {
            let manifest = Manifest::read(folder)
                .map_err(|e| LinkError::Bad(folder.to_path_buf(), e.to_string()))?;
            manifest.joined.last().map(|j| j.from.clone())
        }
        Err(e) => return Err(LinkError::Io(edits, e)),
    };
    Ok(from.map(|f| if f == LINK { FIRST.to_owned() } else { f }))
}

/// The first move: a real `parent/chunks/` to `chunks-0/` (approved: it was in use), and
/// the link made. `Ok(false)` if the link is there already, or there is no `chunks`.
///
/// # Errors
///
/// [`LinkError::FirstThere`], or a move that fails.
pub fn adopt(parent: &Path) -> Result<bool, LinkError> {
    let path = parent.join(LINK);
    if is_link(parent) || !path.is_dir() {
        return Ok(false);
    }
    let first = parent.join(FIRST);
    if fs::symlink_metadata(&first).is_ok() {
        return Err(LinkError::FirstThere(first));
    }
    fs::rename(&path, &first).map_err(io_at(&first))?;
    if approval(&first)?.is_none() {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        write_approval(&first, IN_USE_BEFORE, &crate::join::utc_stamp(now))?;
    }
    symlink(FIRST, &path)?;
    Ok(true)
}

/// Point the link at `parent/<name>`, an approved `chunks-<n>` folder; swapped in one step
/// (a new link renamed over it), so a reader starting now opens the old or the new.
///
/// # Errors
///
/// [`LinkError::NotNumbered`], [`LinkError::NotApproved`], or a move that fails.
pub fn point(parent: &Path, name: &str) -> Result<PathBuf, LinkError> {
    let target = parent.join(name);
    if number_of(name).is_none() || !target.is_dir() {
        return Err(LinkError::NotNumbered(target));
    }
    if approval(&target)?.is_none() {
        return Err(LinkError::NotApproved(target));
    }
    adopt(parent)?;
    let fresh = parent.join(format!(".{LINK}.new"));
    if fs::symlink_metadata(&fresh).is_ok() {
        fs::remove_file(&fresh).map_err(io_at(&fresh))?;
    }
    symlink(name, &fresh)?;
    let link = parent.join(LINK);
    fs::rename(&fresh, &link).map_err(io_at(&link))?;
    Ok(target)
}

/// Approve: the folder checked by `approved_by` at `at`. Refused unless it was made from
/// the folder the link names now; then `approval.yaml` is written into it and the link
/// moved to it. Returns the approval.
///
/// # Errors
///
/// [`LinkError::Stale`] (re-join on the current map), [`LinkError::NoFrom`],
/// [`LinkError::Approved`], [`LinkError::NoName`], or a file that fails.
pub fn approve(folder: &Path, approved_by: &str, at: &str) -> Result<Approval, LinkError> {
    let name = folder
        .file_name()
        .and_then(|n| n.to_str())
        .filter(|n| number_of(n).is_some())
        .ok_or_else(|| LinkError::NotNumbered(folder.to_path_buf()))?
        .to_owned();
    if approved_by.trim().is_empty() {
        return Err(LinkError::NoName);
    }
    if approval(folder)?.is_some() {
        return Err(LinkError::Approved(folder.to_path_buf()));
    }
    let parent = folder.parent().unwrap_or_else(|| Path::new("."));
    let from = made_from(folder)?.ok_or_else(|| LinkError::NoFrom(folder.to_path_buf()))?;
    let now = if is_link(parent) {
        linked(parent).and_then(|p| p.file_name().and_then(|n| n.to_str()).map(str::to_owned))
    } else {
        // Before the first move a real chunks/ is chunks-0 to be.
        parent.join(LINK).is_dir().then(|| FIRST.to_owned())
    }
    .unwrap_or_default();
    if from != now {
        return Err(LinkError::Stale {
            folder: folder.to_path_buf(),
            from,
            now,
        });
    }
    let record = write_approval(folder, approved_by, at)?;
    point(parent, &name)?;
    Ok(record)
}

#[cfg(unix)]
fn symlink(target: &str, link: &Path) -> Result<(), LinkError> {
    std::os::unix::fs::symlink(target, link).map_err(io_at(link))
}

#[cfg(not(unix))]
fn symlink(_target: &str, link: &Path) -> Result<(), LinkError> {
    Err(LinkError::Bad(
        link.to_path_buf(),
        "the link needs Linux or macOS".into(),
    ))
}
