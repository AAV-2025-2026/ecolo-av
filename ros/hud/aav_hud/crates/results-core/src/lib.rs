//! The one store of every test run's results, read for the Tests tab (TODO 0.9 row 1;
//! `docs/designs/2026-12-21_results-website.md`). No ROS; it only reads.
//!
//! `tools/results.py` writes one JSON Lines file a computer, `~/aav-tests/results/<machine>.jsonl`,
//! a line a run, only ever added to. This crate reads every file of the folder and answers
//! what the page asks:
//!
//! | Ask | Gives |
//! |---|---|
//! | [`Store::runs`] | the last N runs, newest first, of one tool or all |
//! | [`Store::series`] | one number's history on one computer, each point flagged |
//! | [`Store::stacked`] | the last N runs' numbers under a prefix (`cpu/`), a band each |
//! | [`Store::tree`] | the names under a tool as package ▸ file ▸ function |
//! | [`changed`] | between two runs: the biggest moves, new names, gone names |
//! | [`Cached`] | the store read again only when a file changed |
//!
//! Scores, not gates (Ben, 19 Nov): a [`Flag`] is a question to ask, never a failure.

use std::{
    cmp::Ordering,
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
    time::SystemTime,
};

use serde::{Deserialize, Serialize};

/// The record version this crate reads (`results.VERSION`).
pub const VERSION: u32 = 1;
/// Earlier runs a flag compares with.
pub const LOOK_BACK: usize = 5;
/// The fewest earlier runs for a flag at all.
pub const LEAST_BEFORE: usize = 3;
/// A move smaller than this share of the median is never flagged.
pub const LEAST_SHARE: f64 = 0.10;
/// A move must be this many times the earlier runs' spread (max − min) to be flagged.
pub const SPREADS: f64 = 2.0;

/// Why the store couldn't be read.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// The folder or a file couldn't be read.
    #[error("{path}: {source}")]
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
}

/// Which way is better for a number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Better {
    Lower,
    Higher,
    #[default]
    None,
}

/// One measured number of a run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Number {
    /// A path with `/`: `ndt-core/align/ndt match`, `cpu/ndt_node`.
    pub name: String,
    pub value: f64,
    #[serde(default)]
    pub unit: String,
    #[serde(default)]
    pub better: Better,
}

/// One run, as `tools/results.py` keeps it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Record {
    pub v: u32,
    pub id: String,
    pub tool: String,
    pub test: String,
    /// Local time with its offset (ISO 8601).
    pub time: String,
    pub commit: String,
    #[serde(default)]
    pub dirty: bool,
    pub machine: String,
    #[serde(default)]
    pub load: Option<f64>,
    #[serde(default)]
    pub wall_s: Option<f64>,
    #[serde(default)]
    pub passed: Option<bool>,
    #[serde(default)]
    pub numbers: Vec<Number>,
    #[serde(default)]
    pub files: Vec<String>,
    #[serde(default)]
    pub note: String,
}

impl Record {
    /// The value of one of its numbers.
    #[must_use]
    pub fn value(&self, name: &str) -> Option<f64> {
        self.numbers
            .iter()
            .find(|n| n.name == name)
            .map(|n| n.value)
    }
}

/// A number's move against its earlier runs: a question, never a failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Flag {
    /// Too few earlier runs, or a move inside the usual spread.
    #[default]
    Steady,
    /// Moved the worse way: "why?".
    Worse,
    /// Moved the better way: "faster?".
    Better,
    /// Moved, and the number has no better way.
    Moved,
}

/// The flag of `value` against the runs before it (oldest first).
///
/// Flagged when, against the median of the last [`LOOK_BACK`] runs, it moved more than
/// [`LEAST_SHARE`] of that median and more than [`SPREADS`] times those runs' spread.
#[must_use]
pub fn flag(before: &[f64], value: f64, better: Better) -> Flag {
    let recent = &before[before.len().saturating_sub(LOOK_BACK)..];
    if recent.len() < LEAST_BEFORE {
        return Flag::Steady;
    }
    let mut sorted = recent.to_vec();
    sorted.sort_by(f64::total_cmp);
    let middle = median(&sorted);
    let spread =
        sorted.last().copied().unwrap_or(middle) - sorted.first().copied().unwrap_or(middle);
    let moved = value - middle;
    if moved.abs() <= LEAST_SHARE * middle.abs() || moved.abs() <= SPREADS * spread {
        return Flag::Steady;
    }
    match (better, moved > 0.0) {
        (Better::None, _) => Flag::Moved,
        (Better::Lower, true) | (Better::Higher, false) => Flag::Worse,
        (Better::Lower, false) | (Better::Higher, true) => Flag::Better,
    }
}

/// The median of numbers already sorted (0 for none).
fn median(sorted: &[f64]) -> f64 {
    match sorted.len() {
        0 => 0.0,
        n if n % 2 == 1 => sorted[n / 2],
        n => (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0,
    }
}

/// One point of a number's history.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Point {
    pub id: String,
    pub time: String,
    pub commit: String,
    pub dirty: bool,
    pub value: f64,
    pub flag: Flag,
}

/// Which runs a history is of: one test of one tool, on one computer.
#[derive(Debug, Clone, Copy)]
pub struct Of<'a> {
    pub tool: &'a str,
    pub test: &'a str,
    pub machine: &'a str,
}

/// The last runs' numbers under one prefix, a band each (`cpu/` stacked by program).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Stacked {
    /// Every band's name (the prefix taken off), in order: a new program is a new band.
    pub bands: Vec<String>,
    /// A column a run, oldest first.
    pub runs: Vec<Column>,
}

/// One run's column of a [`Stacked`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Column {
    pub id: String,
    pub time: String,
    pub commit: String,
    /// A value a band, 0 where the run had none.
    pub values: Vec<f64>,
}

/// A name's part in the tree: package ▸ file ▸ function.
#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct Node {
    pub name: String,
    /// The newest value and its flag, at a leaf.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub flag: Option<Flag>,
    pub children: Vec<Node>,
}

/// Every run there is, oldest first.
#[derive(Debug, Clone, Default)]
pub struct Store {
    records: Vec<Record>,
    /// Lines that weren't a record of this version.
    pub skipped: usize,
}

impl Store {
    /// The store from records (oldest first after sorting).
    #[must_use]
    pub fn from_records(mut records: Vec<Record>) -> Self {
        records.sort_by(|a, b| a.time.cmp(&b.time).then_with(|| a.id.cmp(&b.id)));
        Self {
            records,
            skipped: 0,
        }
    }

    /// Read every `*.jsonl` of a folder; a folder that isn't there is an empty store.
    ///
    /// # Errors
    /// The folder or one of its files can't be read.
    pub fn read_dir(folder: &Path) -> Result<Self, Error> {
        let mut records = Vec::new();
        let mut skipped = 0;
        for file in store_files(folder)? {
            let text = fs::read_to_string(&file).map_err(|source| Error::Io {
                path: file.clone(),
                source,
            })?;
            for line in text.lines().filter(|l| !l.trim().is_empty()) {
                match serde_json::from_str::<Record>(line) {
                    Ok(r) if r.v == VERSION => records.push(r),
                    _ => skipped += 1,
                }
            }
        }
        let mut store = Self::from_records(records);
        store.skipped = skipped;
        Ok(store)
    }

    /// Every run, oldest first.
    #[must_use]
    pub fn records(&self) -> &[Record] {
        &self.records
    }

    /// The run of an id.
    #[must_use]
    pub fn get(&self, id: &str) -> Option<&Record> {
        self.records.iter().find(|r| r.id == id)
    }

    /// The last `n` runs, newest first, of one tool (`None`: every tool).
    pub fn runs<'a>(
        &'a self,
        tool: Option<&'a str>,
        n: usize,
    ) -> impl Iterator<Item = &'a Record> + 'a {
        self.records
            .iter()
            .rev()
            .filter(move |r| tool.is_none_or(|t| r.tool == t))
            .take(n)
    }

    /// The runs of one test of one tool on one computer, oldest first.
    fn of<'a>(&'a self, of: Of<'a>) -> impl Iterator<Item = &'a Record> + 'a {
        self.records
            .iter()
            .filter(move |r| r.tool == of.tool && r.test == of.test && r.machine == of.machine)
    }

    /// One number's history, oldest first, each point flagged against the ones before it.
    #[must_use]
    pub fn series(&self, of: Of<'_>, name: &str) -> Vec<Point> {
        let mut before: Vec<f64> = Vec::new();
        let mut out = Vec::new();
        for r in self.of(of) {
            let Some(number) = r.numbers.iter().find(|n| n.name == name) else {
                continue;
            };
            out.push(Point {
                id: r.id.clone(),
                time: r.time.clone(),
                commit: r.commit.clone(),
                dirty: r.dirty,
                value: number.value,
                flag: flag(&before, number.value, number.better),
            });
            before.push(number.value);
        }
        out
    }

    /// The last `n` runs of one test's numbers under `prefix`, a band each, oldest first.
    #[must_use]
    pub fn stacked(&self, of: Of<'_>, prefix: &str, n: usize) -> Stacked {
        let runs: Vec<&Record> = self.of(of).collect();
        let runs = &runs[runs.len().saturating_sub(n)..];
        let mut bands: Vec<String> = Vec::new();
        for r in runs {
            for number in &r.numbers {
                if let Some(band) = number.name.strip_prefix(prefix) {
                    if !bands.iter().any(|b| b == band) {
                        bands.push(band.to_owned());
                    }
                }
            }
        }
        let runs = runs
            .iter()
            .map(|r| Column {
                id: r.id.clone(),
                time: r.time.clone(),
                commit: r.commit.clone(),
                values: bands
                    .iter()
                    .map(|b| r.value(&format!("{prefix}{b}")).unwrap_or(0.0))
                    .collect(),
            })
            .collect();
        Stacked { bands, runs }
    }

    /// The names of a tool's runs on one computer as a tree (package ▸ file ▸ function),
    /// each leaf with its newest value and its flag.
    #[must_use]
    pub fn tree(&self, tool: &str, machine: &str) -> Node {
        // The newest run of each test holds its names; its history gives the flag.
        let mut tests: BTreeSet<&str> = BTreeSet::new();
        for r in self
            .records
            .iter()
            .filter(|r| r.tool == tool && r.machine == machine)
        {
            tests.insert(&r.test);
        }
        let mut root = Node {
            name: tool.to_owned(),
            ..Node::default()
        };
        for test in tests {
            let of = Of {
                tool,
                test,
                machine,
            };
            let Some(newest) = self.of(of).last() else {
                continue;
            };
            for number in &newest.numbers {
                let flag = self.series(of, &number.name).last().map(|p| p.flag);
                let leaf = insert(&mut root, number.name.split('/'));
                leaf.last = Some(number.value);
                leaf.flag = flag;
            }
        }
        root
    }
}

/// The node at a path under `root`, made where missing (children kept in name order).
fn insert<'a, 'n>(root: &'n mut Node, path: impl Iterator<Item = &'a str>) -> &'n mut Node {
    let mut node = root;
    for part in path {
        let at = match node
            .children
            .binary_search_by(|c| c.name.as_str().cmp(part))
        {
            Ok(at) => at,
            Err(at) => {
                node.children.insert(
                    at,
                    Node {
                        name: part.to_owned(),
                        ..Node::default()
                    },
                );
                at
            }
        };
        node = &mut node.children[at];
    }
    node
}

/// A store's files, by name.
fn store_files(folder: &Path) -> Result<Vec<PathBuf>, Error> {
    let entries = match fs::read_dir(folder) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(source) => {
            return Err(Error::Io {
                path: folder.to_owned(),
                source,
            })
        }
    };
    let mut files: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "jsonl"))
        .collect();
    files.sort();
    Ok(files)
}

/// One number's move between two runs.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Move {
    pub name: String,
    pub from: f64,
    pub to: f64,
    /// The move as a share of `from` (+0.12 = 12 % up); `None` from 0.
    pub share: Option<f64>,
    pub better: Better,
}

/// What changed between two runs.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Changes {
    pub from_commit: String,
    pub to_commit: String,
    /// The biggest moves first (by share; from 0 last).
    pub moves: Vec<Move>,
    /// Names only the later run has (a new program, a new benchmark).
    pub new: Vec<String>,
    /// Names only the earlier run has.
    pub gone: Vec<String>,
}

/// What changed from one run to another; the commits between are git's to list.
#[must_use]
pub fn changed(from: &Record, to: &Record) -> Changes {
    let before: BTreeMap<&str, f64> = from
        .numbers
        .iter()
        .map(|n| (n.name.as_str(), n.value))
        .collect();
    let after: BTreeSet<&str> = to.numbers.iter().map(|n| n.name.as_str()).collect();
    let mut moves: Vec<Move> = to
        .numbers
        .iter()
        .filter_map(|n| {
            let was = *before.get(n.name.as_str())?;
            ((n.value - was).abs() > f64::EPSILON).then(|| Move {
                name: n.name.clone(),
                from: was,
                to: n.value,
                share: (was.abs() > f64::EPSILON).then(|| (n.value - was) / was.abs()),
                better: n.better,
            })
        })
        .collect();
    moves.sort_by(|a, b| match (a.share, b.share) {
        (Some(x), Some(y)) => y.abs().total_cmp(&x.abs()),
        (Some(_), None) => Ordering::Less,
        (None, Some(_)) => Ordering::Greater,
        (None, None) => a.name.cmp(&b.name),
    });
    Changes {
        from_commit: from.commit.clone(),
        to_commit: to.commit.clone(),
        moves,
        new: to
            .numbers
            .iter()
            .filter(|n| !before.contains_key(n.name.as_str()))
            .map(|n| n.name.clone())
            .collect(),
        gone: from
            .numbers
            .iter()
            .filter(|n| !after.contains(n.name.as_str()))
            .map(|n| n.name.clone())
            .collect(),
    }
}

/// The store, read again only when one of its files changed (its size or time), so a
/// page asking twice costs one read.
#[derive(Debug)]
pub struct Cached {
    folder: PathBuf,
    seen: Vec<(PathBuf, u64, Option<SystemTime>)>,
    store: Store,
}

impl Cached {
    /// A store kept for `folder`; nothing read yet.
    #[must_use]
    pub fn new(folder: impl Into<PathBuf>) -> Self {
        Self {
            folder: folder.into(),
            seen: Vec::new(),
            store: Store::default(),
        }
    }

    /// The store, read again if a file changed since the last ask.
    ///
    /// # Errors
    /// As [`Store::read_dir`].
    pub fn get(&mut self) -> Result<&Store, Error> {
        let now: Vec<_> = store_files(&self.folder)?
            .into_iter()
            .map(|p| {
                let meta = fs::metadata(&p).ok();
                let len = meta.as_ref().map_or(0, fs::Metadata::len);
                let time = meta.and_then(|m| m.modified().ok());
                (p, len, time)
            })
            .collect();
        if now != self.seen || self.seen.is_empty() {
            self.store = Store::read_dir(&self.folder)?;
            self.seen = now;
        }
        Ok(&self.store)
    }
}

#[cfg(test)]
mod tests;
