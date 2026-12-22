//! The kerb check (the lane layer plan, step 8b): the lane layer's drawn kerbs against the
//! kerbs measured from drives (the map joiner's `kerbs/` layer, its step 9).
//!
//! ```text
//!   lane layer: kerb line (drawn)  ─────────────────────   ◀ more than 0.3 m from every
//!   kerbs/: measured kerb          ═════════════════════     measured kerb: a warning
//!   a measured kerb across a lane's centre ──╳──           ◀ a warning
//! ```
//!
//! Warnings only (DQ5: 0.3 m): the car still starts. A folder with no `kerbs/` (none until
//! `kerb-bake`, the joiner's step 9, has run on it) gives no warning at all. The whole layer
//! is checked (it is loaded whole), so a kerb in one tile counts for a line homed in another.

use std::fmt;
use std::fs;
use std::path::Path;

use lanelet_map::{LaneLayer, Paint};
use serde::{Deserialize, Serialize};

use crate::TileError;

/// m: a drawn kerb line further than this from every measured kerb is warned about (DQ5).
pub const KERB_REACH: f64 = 0.3;
/// m between the points of a drawn kerb line that are measured.
const STEP: f64 = 1.0;
/// The measured kerbs' folder in a tiles folder.
pub const FOLDER: &str = "kerbs";

/// One measured kerb (`kerbs/i_j.yaml`, the map joiner's design §4).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Kerb {
    /// Its id (the kerbs' own, not the lane layer's).
    pub id: i64,
    /// The area whose drives measured it (`lot:P4`): `kerb-bake` of that area again
    /// replaces it. None: written by hand.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area: Option<String>,
    /// m: the median step.
    #[serde(default)]
    pub height_m: f64,
    /// How many drives saw it.
    #[serde(default)]
    pub drives: u32,
    /// Its points, map frame, m.
    pub points: Vec<[f64; 2]>,
}

#[derive(Debug, Deserialize)]
pub(crate) struct KerbsFile {
    #[serde(default)]
    pub(crate) kerbs: Vec<Kerb>,
}

/// What the check found.
#[derive(Debug, Clone, PartialEq)]
pub enum KerbWarning {
    /// A drawn kerb line lies more than [`KERB_REACH`] from every measured kerb.
    LineOff {
        /// The lane layer's line.
        line: i64,
        /// m: its point furthest from a measured kerb.
        worst_m: f64,
        /// Where (map frame, m).
        at: [f64; 2],
    },
    /// A measured kerb runs across a lane's centre.
    KerbAcrossLane {
        /// The measured kerb.
        kerb: i64,
        /// The lane.
        lane: i64,
        /// Where they cross (map frame, m).
        at: [f64; 2],
    },
}

impl fmt::Display for KerbWarning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::LineOff { line, worst_m, at } => write!(
                f,
                "kerb line {line} is {worst_m:.2} m from the measured kerbs at [{:.1}, {:.1}] \
                 (more than {KERB_REACH} m): move it, or snap it in the editor",
                at[0], at[1]
            ),
            Self::KerbAcrossLane { kerb, lane, at } => write!(
                f,
                "measured kerb {kerb} crosses lane {lane} at [{:.1}, {:.1}]",
                at[0], at[1]
            ),
        }
    }
}

/// A tiles folder's measured kerbs: `None` if it has no `kerbs/` folder.
///
/// # Errors
///
/// [`TileError`]: a file that can't be read or parsed (named).
pub fn read_kerbs(dir: &Path) -> Result<Option<Vec<Kerb>>, TileError> {
    let folder = dir.join(FOLDER);
    if !folder.is_dir() {
        return Ok(None);
    }
    let mut files: Vec<_> = fs::read_dir(&folder)
        .map_err(|e| TileError::Io(folder.clone(), e))?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "yaml"))
        .collect();
    files.sort();
    let mut kerbs = Vec::new();
    for path in files {
        let text = fs::read_to_string(&path).map_err(|e| TileError::Io(path.clone(), e))?;
        let file: KerbsFile = serde_saphyr::from_str(&text)
            .map_err(|e| TileError::Bad(path.clone(), e.to_string()))?;
        kerbs.extend(file.kerbs);
    }
    Ok(Some(kerbs))
}

/// Check a lane layer's drawn kerbs against measured ones. No measured kerbs (`None`):
/// nothing to check, no warning.
#[must_use]
pub fn check(layer: &LaneLayer, kerbs: Option<&[Kerb]>) -> Vec<KerbWarning> {
    let Some(kerbs) = kerbs else {
        return Vec::new();
    };
    let mut warnings = Vec::new();
    for line in layer.lines.iter().filter(|l| l.paint == Paint::Kerb) {
        let worst = sampled(&line.points)
            .map(|p| {
                let d = kerbs
                    .iter()
                    .map(|k| distance_to(p, &k.points))
                    .fold(f64::INFINITY, f64::min);
                (d, p)
            })
            .max_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((worst_m, at)) = worst.filter(|(d, _)| *d > KERB_REACH) {
            warnings.push(KerbWarning::LineOff {
                line: line.id,
                worst_m,
                at,
            });
        }
    }
    let map = layer.map();
    for kerb in kerbs {
        for lane in map.lanelets() {
            let centre: Vec<[f64; 2]> = lane.centre.iter().map(|p| [p.x, p.y]).collect();
            if let Some(at) = crossing(&kerb.points, &centre) {
                warnings.push(KerbWarning::KerbAcrossLane {
                    kerb: kerb.id,
                    lane: lane.id,
                    at,
                });
            }
        }
    }
    warnings
}

/// The check on a tiles folder's own kerbs (none there: no warning).
///
/// # Errors
///
/// [`TileError`]: a kerbs file that can't be read.
pub fn check_folder(dir: &Path, layer: &LaneLayer) -> Result<Vec<KerbWarning>, TileError> {
    Ok(check(layer, read_kerbs(dir)?.as_deref()))
}

/// A line's points every [`STEP`] m or less, its corners kept.
fn sampled(points: &[[f64; 2]]) -> impl Iterator<Item = [f64; 2]> + '_ {
    let first = points.first().copied();
    first.into_iter().chain(points.windows(2).flat_map(|w| {
        let (a, b) = (w[0], w[1]);
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / STEP).ceil().max(1.0) as usize;
        (1..=n).map(move |i| {
            let t = i as f64 / n as f64;
            [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
        })
    }))
}

/// m from a point to a polyline (infinite for one with no segment).
fn distance_to(p: [f64; 2], line: &[[f64; 2]]) -> f64 {
    line.windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dy * dy;
            let t = if len2 > 0.0 {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Where two polylines first cross, if they do.
fn crossing(a: &[[f64; 2]], b: &[[f64; 2]]) -> Option<[f64; 2]> {
    a.windows(2).find_map(|s| {
        b.windows(2)
            .find_map(|t| segments_cross(s[0], s[1], t[0], t[1]))
    })
}

fn segments_cross(p: [f64; 2], q: [f64; 2], r: [f64; 2], s: [f64; 2]) -> Option<[f64; 2]> {
    let (d1, d2) = ([q[0] - p[0], q[1] - p[1]], [s[0] - r[0], s[1] - r[1]]);
    let den = d1[0] * d2[1] - d1[1] * d2[0];
    if den.abs() < 1e-12 {
        return None;
    }
    let (ex, ey) = (r[0] - p[0], r[1] - p[1]);
    let t = (ex * d2[1] - ey * d2[0]) / den;
    let u = (ex * d1[1] - ey * d1[0]) / den;
    ((0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u))
        .then(|| [p[0] + t * d1[0], p[1] + t * d1[1]])
}
