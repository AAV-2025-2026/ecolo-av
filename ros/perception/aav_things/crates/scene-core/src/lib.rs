//! Scenes: a still place learnt from the lidar, so the things tracker sees only what is
//! new (the Places tab's Lab page, `docs/designs/2026-12-13_places-tab.md`). No ROS, no
//! dependencies.
//!
//! ```text
//!  RECORD ×2-3 (30 s each, people moved between)     BAKE                    TRACK
//!  cubes ─▶ Recorder ─▶ Pass (cells seen often) ─▶ cells in EVERY pass ─▶ Scene ─▶ cubes on it dropped
//! ```
//!
//! | Step | Rule |
//! |---|---|
//! | a pass | the cells (`resolution` m squares, in the cubes' frame) a cube fell in, in at least [`PASS_SHARE`] of the pass's clouds: a person walking by is in few |
//! | the bake | the cells in **every** pass: walls and desks stay, people who moved between passes go |
//! | tracking | a cube on a baked cell, or a cell next to one ([`Scene::holds`]'s `grow`), is the room's, not a thing |
//!
//! The Lab's car is on stands, so the room is kept in the car's own frame (`base_link`):
//! the car never moves in it. A scene is one text file (`scene.yaml`), as plain as a map
//! server's: a few `key: value` lines, then `cells:` and one `i j` line per cell.
//!
//! Also [`pill`]: the keep-out shape round each thing by its kind (Ben, 13 Dec), which the
//! MPC holds (`aav_mpc`'s barriers) and the Lab page's Monitor draws: one rule for both.

use std::{collections::BTreeSet, fmt};

pub mod coverage;
pub mod pill;
pub use pill::{Kind, Pill, Seen};

/// A cell, in whole cells from the frame's origin: (x, y).
pub type Cell = (i32, i32);

/// A cell is in a pass when cubes fell in it in this share of the pass's clouds or more.
pub const PASS_SHARE: f64 = 0.3;

/// m: the cells' side unless the scene says otherwise (the voxels' cube).
pub const RESOLUTION: f64 = 0.2;

/// The cell (x, y) falls in.
#[must_use]
pub fn cell_of(x: f64, y: f64, resolution: f64) -> Option<Cell> {
    let (i, j) = ((x / resolution).floor(), (y / resolution).floor());
    let fits = |v: f64| v.is_finite() && v.abs() < f64::from(i32::MAX);
    // f64 -> i32: whole numbers inside i32's range (checked just above).
    #[allow(clippy::cast_possible_truncation)]
    (fits(i) && fits(j)).then_some((i as i32, j as i32))
}

/// One still pass being recorded: how many clouds each cell was seen in.
#[derive(Debug, Clone, PartialEq)]
pub struct Recorder {
    resolution: f64,
    clouds: u32,
    counts: std::collections::HashMap<Cell, u32>,
}

impl Recorder {
    /// A pass of `resolution` m cells; `None` unless above 0 and finite.
    #[must_use]
    pub fn new(resolution: f64) -> Option<Self> {
        (resolution.is_finite() && resolution > 0.0).then(|| Self {
            resolution,
            clouds: 0,
            counts: std::collections::HashMap::new(),
        })
    }

    /// One cloud's cubes (x, y, z in the scene's frame): each cell counted once a cloud.
    pub fn add(&mut self, points: &[[f64; 3]]) {
        let cells: BTreeSet<Cell> = points
            .iter()
            .filter_map(|p| cell_of(p[0], p[1], self.resolution))
            .collect();
        for c in cells {
            *self.counts.entry(c).or_insert(0) += 1;
        }
        self.clouds += 1;
    }

    /// Clouds so far.
    #[must_use]
    pub fn clouds(&self) -> u32 {
        self.clouds
    }

    /// The pass: the cells seen in [`PASS_SHARE`] of its clouds or more. `None` with no
    /// cloud (the lidar silent).
    #[must_use]
    pub fn finish(&self) -> Option<Pass> {
        if self.clouds == 0 {
            return None;
        }
        let need = f64::from(self.clouds) * PASS_SHARE;
        Some(Pass {
            resolution: self.resolution,
            clouds: self.clouds,
            cells: self
                .counts
                .iter()
                .filter(|(_, &n)| f64::from(n) >= need)
                .map(|(&c, _)| c)
                .collect(),
        })
    }
}

/// One still pass, done.
#[derive(Debug, Clone, PartialEq)]
pub struct Pass {
    /// m.
    pub resolution: f64,
    /// Clouds it was made of.
    pub clouds: u32,
    /// The cells something stood in.
    pub cells: BTreeSet<Cell>,
}

/// Why a bake can't be made.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BakeError {
    /// No pass recorded.
    NoPasses,
    /// Passes of different cell sizes.
    MixedResolution,
}

impl fmt::Display for BakeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoPasses => f.write_str("record the room first (2-3 passes)"),
            Self::MixedResolution => f.write_str("the passes have different cell sizes"),
        }
    }
}

impl std::error::Error for BakeError {}

/// What a bake kept and what it let go.
#[derive(Debug, Clone, PartialEq)]
pub struct Baked {
    /// The scene: the cells in every pass.
    pub scene: Scene,
    /// Cells in some passes but not all: people, a moved chair.
    pub gone: BTreeSet<Cell>,
}

/// The cells in every pass: the room. `kind` and `frame` say what and where; `baked` when
/// (UTC, for the file).
///
/// # Errors
///
/// No pass, or passes of different cell sizes.
pub fn bake(passes: &[Pass], kind: &str, frame: &str, baked: &str) -> Result<Baked, BakeError> {
    let first = passes.first().ok_or(BakeError::NoPasses)?;
    if passes
        .iter()
        .any(|p| (p.resolution - first.resolution).abs() > 1e-9)
    {
        return Err(BakeError::MixedResolution);
    }
    let cells: BTreeSet<Cell> = first
        .cells
        .iter()
        .copied()
        .filter(|c| passes.iter().all(|p| p.cells.contains(c)))
        .collect();
    let gone = passes
        .iter()
        .flat_map(|p| p.cells.iter().copied())
        .filter(|c| !cells.contains(c))
        .collect();
    Ok(Baked {
        scene: Scene {
            kind: kind.to_owned(),
            frame: frame.to_owned(),
            resolution: first.resolution,
            baked: baked.to_owned(),
            passes: u32::try_from(passes.len()).unwrap_or(u32::MAX),
            cells,
        },
        gone,
    })
}

/// A baked place: its still cells.
#[derive(Debug, Clone, PartialEq)]
pub struct Scene {
    /// room, hall, lot, campus.
    pub kind: String,
    /// The frame its cells are in (`base_link` for a room learnt on stands).
    pub frame: String,
    /// m: a cell's side.
    pub resolution: f64,
    /// When it was baked (UTC).
    pub baked: String,
    /// How many passes it was baked from.
    pub passes: u32,
    /// The still cells.
    pub cells: BTreeSet<Cell>,
}

/// A scene file that can't be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SceneError {
    /// The line (from 1), 0 for the whole file.
    pub line: usize,
    /// What is wrong.
    pub what: String,
}

impl fmt::Display for SceneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.line == 0 {
            write!(f, "the scene: {}", self.what)
        } else {
            write!(f, "the scene, line {}: {}", self.line, self.what)
        }
    }
}

impl std::error::Error for SceneError {}

impl Scene {
    /// Whether (x, y), in the scene's frame, is on a still cell or within `grow` cells of
    /// one (the lidar's cubes wobble by a cell).
    #[must_use]
    pub fn holds(&self, x: f64, y: f64, grow: i32) -> bool {
        let Some((i, j)) = cell_of(x, y, self.resolution) else {
            return false;
        };
        (-grow..=grow).any(|di| {
            (-grow..=grow).any(|dj| {
                self.cells
                    .contains(&(i.saturating_add(di), j.saturating_add(dj)))
            })
        })
    }

    /// The points (x, y, z in the scene's frame) not on the scene, and how many went.
    #[must_use]
    pub fn new_only(&self, points: Vec<[f64; 3]>, grow: i32) -> (Vec<[f64; 3]>, usize) {
        let before = points.len();
        let kept: Vec<[f64; 3]> = points
            .into_iter()
            .filter(|p| !self.holds(p[0], p[1], grow))
            .collect();
        let dropped = before - kept.len();
        (kept, dropped)
    }

    /// The file's text.
    #[must_use]
    pub fn to_text(&self) -> String {
        let mut out = format!(
            "# A scene: the still cells of a place (docs/designs/2026-12-13_places-tab.md).\n\
             # Made by the Orin's web page (Places, Lab: BAKE). One 'i j' line per cell:\n\
             # the cell's corner is (i, j) x resolution m in the frame.\n\
             kind: {}\nframe: {}\nresolution: {}\nbaked: {}\npasses: {}\ncells:\n",
            self.kind, self.frame, self.resolution, self.baked, self.passes
        );
        for (i, j) in &self.cells {
            out.push_str(&format!("{i} {j}\n"));
        }
        out
    }

    /// A scene from its file's text.
    ///
    /// # Errors
    ///
    /// A line that isn't `key: value` before `cells:`, or `i j` after; a missing key; a
    /// resolution not above 0.
    pub fn from_text(text: &str) -> Result<Self, SceneError> {
        let err = |line: usize, what: &str| SceneError {
            line,
            what: what.to_owned(),
        };
        let (mut kind, mut frame, mut resolution, mut baked, mut passes) =
            (None, None, None, String::new(), 0_u32);
        let mut cells = BTreeSet::new();
        let mut in_cells = false;
        for (n, raw) in text.lines().enumerate() {
            let line = raw.trim();
            let at = n + 1;
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            if in_cells {
                let mut parts = line.split_whitespace().map(str::parse::<i32>);
                match (parts.next(), parts.next(), parts.next()) {
                    (Some(Ok(i)), Some(Ok(j)), None) => {
                        cells.insert((i, j));
                    }
                    _ => return Err(err(at, "a cell is two whole numbers, 'i j'")),
                }
                continue;
            }
            let Some((key, value)) = line.split_once(':') else {
                return Err(err(at, "expected 'key: value'"));
            };
            let value = value.trim();
            match key.trim() {
                "kind" => kind = Some(value.to_owned()),
                "frame" => frame = Some(value.to_owned()),
                "resolution" => {
                    resolution = Some(
                        value
                            .parse::<f64>()
                            .map_err(|_| err(at, "resolution: a number (m)"))?,
                    );
                }
                "baked" => baked = value.to_owned(),
                "passes" => {
                    passes = value
                        .parse()
                        .map_err(|_| err(at, "passes: a whole number"))?;
                }
                "cells" => in_cells = true,
                // Keys a later version adds are read past.
                _ => {}
            }
        }
        let resolution = resolution.ok_or_else(|| err(0, "no resolution"))?;
        if !(resolution.is_finite() && resolution > 0.0) {
            return Err(err(0, "resolution must be above 0"));
        }
        Ok(Self {
            kind: kind.ok_or_else(|| err(0, "no kind"))?,
            frame: frame.ok_or_else(|| err(0, "no frame"))?,
            resolution,
            baked,
            passes,
            cells,
        })
    }
}

impl Pass {
    /// The pass as a scene of one pass (its file under `passes/`).
    #[must_use]
    pub fn as_scene(&self, kind: &str, frame: &str, when: &str) -> Scene {
        Scene {
            kind: kind.to_owned(),
            frame: frame.to_owned(),
            resolution: self.resolution,
            baked: when.to_owned(),
            passes: 1,
            cells: self.cells.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall along x = 3 (y -2..2), and a person at `person` (x, y).
    fn cloud(person: Option<(f64, f64)>) -> Vec<[f64; 3]> {
        let mut points: Vec<[f64; 3]> = (0..20)
            .map(|k| [3.05, -2.0 + f64::from(k) * 0.2 + 0.05, 1.0])
            .collect();
        if let Some((x, y)) = person {
            points.push([x, y, 1.0]);
        }
        points
    }

    fn pass(person: Option<(f64, f64)>, clouds: u32) -> Pass {
        let mut r = Recorder::new(RESOLUTION).expect("a recorder");
        for _ in 0..clouds {
            r.add(&cloud(person));
        }
        r.finish().expect("a pass")
    }

    #[test]
    fn a_person_who_moves_between_passes_is_not_the_room() {
        let passes = [pass(Some((1.05, 0.05)), 30), pass(Some((1.05, 1.05)), 30)];
        let baked = bake(&passes, "room", "base_link", "now").expect("baked");
        assert_eq!(baked.scene.cells.len(), 20, "the wall");
        assert!(baked.scene.holds(3.05, 0.05, 0));
        assert!(!baked.scene.holds(1.05, 0.05, 1), "the person went");
        assert_eq!(baked.gone.len(), 2, "both of the person's places");
    }

    #[test]
    fn someone_walking_through_a_pass_is_not_in_it() {
        let mut r = Recorder::new(RESOLUTION).expect("a recorder");
        for k in 0..30 {
            // Walking: a new cell each cloud.
            r.add(&cloud(Some((0.5 + f64::from(k) * 0.2, -1.0))));
        }
        let p = r.finish().expect("a pass");
        assert_eq!(p.cells.len(), 20, "only the wall");
    }

    #[test]
    fn the_room_is_dropped_and_a_newcomer_kept() {
        let baked = bake(
            &[pass(None, 10), pass(None, 10)],
            "room",
            "base_link",
            "now",
        )
        .expect("baked")
        .scene;
        let (kept, dropped) = baked.new_only(cloud(Some((1.0, 0.0))), 1);
        assert_eq!(dropped, 20);
        assert_eq!(kept, vec![[1.0, 0.0, 1.0]]);
        // A cube a cell off the wall is the wall too, two cells off is not.
        assert!(baked.holds(3.25, 0.05, 1));
        assert!(!baked.holds(3.45, 0.05, 1));
    }

    #[test]
    fn a_scene_reads_back_as_it_was_written() {
        let scene = bake(
            &[pass(None, 5)],
            "room",
            "base_link",
            "2026-12-14T15:00:00Z",
        )
        .expect("baked")
        .scene;
        let back = Scene::from_text(&scene.to_text()).expect("read");
        assert_eq!(back, scene);
    }

    #[test]
    fn bad_files_and_bakes_are_refused() {
        assert_eq!(bake(&[], "room", "base_link", ""), Err(BakeError::NoPasses));
        let mut other = pass(None, 3);
        other.resolution = 0.5;
        assert_eq!(
            bake(&[pass(None, 3), other], "room", "base_link", "").map(|_| ()),
            Err(BakeError::MixedResolution)
        );
        assert!(Scene::from_text("kind: room\nframe: base_link\ncells:\n1 2\n").is_err());
        assert!(Scene::from_text("kind: room\nframe: x\nresolution: 0.2\ncells:\n1 a\n").is_err());
        assert!(Scene::from_text("kind: room\nframe: x\nresolution: -1\n").is_err());
        assert!(Recorder::new(0.0).is_none());
        assert!(Recorder::new(RESOLUTION).expect("r").finish().is_none());
    }
}
