//! An area's footprint: the only place a join may change.
//!
//! ```text
//!   a lot: its outline                 a road: its centre line and half its width
//!   ┌──────────────┐                    ════════════════════
//!   │   lot:P4     │  + 12 m round        + 12 m round (the lidar's useful reach)
//!   └──────────────┘
//! ```
//!
//! No outline is offset: a point's **reach** is its distance from the shape less the
//! widening (and a road's half width). Inside the footprint the reach is 0 or less; the
//! seam is where it is near 0; the 30 m ring for lining up is where it is 0 to 30.
//!
//! ```yaml
//! # the file tile-join reads (--footprint)
//! area: lot:P4
//! ring: [[-708.0, -768.0], [-660.0, -768.0], [-660.0, -730.0], [-708.0, -730.0]]
//! # or, for a road: line: [[x, y], ...] and half_width_m: 4.0
//! widen_m: 12.0          # optional: 12 m if left out
//! ```

use std::collections::BTreeSet;

use map_chunks::{ChunkKey, Grid, Point};
use serde::{Deserialize, Serialize};

use crate::geom::{inside, segment_touches};

/// How far a footprint reaches past its area (m): the lidar's useful reach, as the Campus
/// page's "seen" (`tools/campus_areas.py`'s `SEEN_WITHIN`).
pub const WIDEN_M: f64 = 12.0;

/// An area's shape.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    /// A lot: its outline, closed (m, map frame).
    Ring(Vec<Point>),
    /// A road: its centre line, and half its width (m).
    Line {
        /// The centre line's points, in order.
        points: Vec<Point>,
        /// Half the road's width (m).
        half_width_m: f64,
    },
}

/// An area's outline, widened.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Raw", into = "Raw")]
pub struct Footprint {
    shape: Shape,
    widen_m: f64,
}

/// The footprint as written: in the footprint file and in each `joined:` record.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct Raw {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    ring: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    line: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    half_width_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    widen_m: Option<f64>,
}

impl TryFrom<Raw> for Footprint {
    type Error = String;

    fn try_from(raw: Raw) -> Result<Self, String> {
        let points = |v: &[[f64; 2]]| v.iter().map(|&[x, y]| Point::new(x, y)).collect();
        let shape = match (raw.ring.is_empty(), raw.line.is_empty()) {
            (false, true) => Shape::Ring(points(&raw.ring)),
            (true, false) => Shape::Line {
                points: points(&raw.line),
                half_width_m: raw.half_width_m.unwrap_or(0.0),
            },
            _ => return Err("a footprint has a ring (a lot) or a line (a road), one".into()),
        };
        Self::new(shape, raw.widen_m.unwrap_or(WIDEN_M))
    }
}

impl From<Footprint> for Raw {
    fn from(f: Footprint) -> Self {
        let xy = |v: &[Point]| v.iter().map(|p| [p.x, p.y]).collect();
        let mut raw = Raw {
            widen_m: Some(f.widen_m),
            ..Raw::default()
        };
        match &f.shape {
            Shape::Ring(ring) => raw.ring = xy(ring),
            Shape::Line {
                points,
                half_width_m,
            } => {
                raw.line = xy(points);
                raw.half_width_m = Some(*half_width_m);
            }
        }
        raw
    }
}

/// The footprint file: the area's id beside its footprint.
#[derive(Debug, Deserialize)]
struct AreaFile {
    area: String,
    #[serde(flatten)]
    footprint: Raw,
}

impl Footprint {
    /// A shape widened by `widen_m`.
    ///
    /// # Errors
    ///
    /// Why it isn't a footprint: a ring of fewer than 3 points, a line of none, a point
    /// not finite, a width or widening below 0.
    pub fn new(shape: Shape, widen_m: f64) -> Result<Self, String> {
        let (points, least) = match &shape {
            Shape::Ring(ring) => (ring, 3),
            Shape::Line {
                points,
                half_width_m,
            } => {
                if !(*half_width_m >= 0.0 && half_width_m.is_finite()) {
                    return Err(format!("half_width_m {half_width_m}: 0 or more"));
                }
                (points, 1)
            }
        };
        if points.len() < least {
            return Err(format!("{} points: {least} at least", points.len()));
        }
        if !points.iter().all(|p| p.x.is_finite() && p.y.is_finite()) {
            return Err("a point is not a number".into());
        }
        if !(widen_m >= 0.0 && widen_m.is_finite()) {
            return Err(format!("widen_m {widen_m}: 0 or more"));
        }
        Ok(Self { shape, widen_m })
    }

    /// Read a footprint file: (the area's id, its footprint).
    ///
    /// # Errors
    ///
    /// Why the text isn't one.
    pub fn read_area(text: &str) -> Result<(String, Self), String> {
        let file: AreaFile = serde_saphyr::from_str(text).map_err(|e| e.to_string())?;
        Ok((file.area, Self::try_from(file.footprint)?))
    }

    /// The area's shape.
    #[must_use]
    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    /// How far it reaches past the area (m).
    #[must_use]
    pub fn widen_m(&self) -> f64 {
        self.widen_m
    }

    /// The middle of the shape's points: what a lining-up move turns about.
    #[must_use]
    pub fn middle(&self) -> Point {
        let points = match &self.shape {
            Shape::Ring(ring) => ring,
            Shape::Line { points, .. } => points,
        };
        let n = points.len().max(1) as f64;
        let (x, y) = points
            .iter()
            .fold((0.0, 0.0), |(x, y), p| (x + p.x, y + p.y));
        Point::new(x / n, y / n)
    }

    /// How far `p` is outside the footprint (m): 0 or less inside it.
    #[must_use]
    pub fn reach(&self, p: Point) -> f64 {
        match &self.shape {
            Shape::Ring(ring) => {
                let d = if inside(ring, p) {
                    0.0
                } else {
                    edges(ring, true)
                        .map(|(a, b)| point_segment(p, a, b))
                        .fold(f64::INFINITY, f64::min)
                };
                d - self.widen_m
            }
            Shape::Line {
                points,
                half_width_m,
            } => {
                let d = edges(points, false)
                    .map(|(a, b)| point_segment(p, a, b))
                    .fold(f64::INFINITY, f64::min);
                (d - half_width_m).max(0.0) - self.widen_m
            }
        }
    }

    /// Is `p` inside the footprint?
    #[must_use]
    pub fn contains(&self, p: Point) -> bool {
        self.reach(p) <= 0.0
    }

    /// The least reach of any point in the square `lo`-`hi`.
    #[must_use]
    pub fn square_reach(&self, lo: Point, hi: Point) -> f64 {
        let (points, closed, half) = match &self.shape {
            Shape::Ring(ring) => (ring, true, 0.0),
            Shape::Line {
                points,
                half_width_m,
            } => (points, false, *half_width_m),
        };
        let middle = Point::new((lo.x + hi.x) / 2.0, (lo.y + hi.y) / 2.0);
        let d = if closed && inside(points, middle) {
            0.0
        } else {
            edges(points, closed)
                .map(|(a, b)| segment_square(a, b, lo, hi))
                .fold(f64::INFINITY, f64::min)
        };
        (d - half).max(0.0) - self.widen_m
    }

    /// The chunks with some point whose reach is `margin` or less.
    #[must_use]
    pub fn chunks_within(&self, grid: &Grid, margin: f64) -> BTreeSet<ChunkKey> {
        let (points, half) = match &self.shape {
            Shape::Ring(ring) => (ring, 0.0),
            Shape::Line {
                points,
                half_width_m,
            } => (points, *half_width_m),
        };
        let pad = self.widen_m + half + margin.max(0.0);
        let (mut lo, mut hi) = (
            Point::new(f64::INFINITY, f64::INFINITY),
            Point::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
        );
        for p in points {
            lo = Point::new(lo.x.min(p.x - pad), lo.y.min(p.y - pad));
            hi = Point::new(hi.x.max(p.x + pad), hi.y.max(p.y + pad));
        }
        let (a, b) = (grid.key_at(lo), grid.key_at(hi));
        (a.i..=b.i)
            .flat_map(|i| (a.j..=b.j).map(move |j| ChunkKey::new(i, j)))
            .filter(|&key| {
                let c = grid.corner(key);
                let far = Point::new(c.x + grid.size(), c.y + grid.size());
                self.square_reach(c, far) <= margin
            })
            .collect()
    }
}

/// A shape's edges: each pair in a row, and the closing one for a ring. One point alone
/// is an edge of no length.
fn edges(points: &[Point], closed: bool) -> impl Iterator<Item = (Point, Point)> + '_ {
    let close = closed
        .then(|| points.last().zip(points.first()))
        .flatten()
        .map(|(&a, &b)| (a, b));
    let single = (points.len() == 1).then(|| (points[0], points[0]));
    points
        .windows(2)
        .map(|w| (w[0], w[1]))
        .chain(close)
        .chain(single)
}

/// How far `p` is from the segment `a`-`b` (m).
#[must_use]
pub fn point_segment(p: Point, a: Point, b: Point) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 {
        (((p.x - a.x) * dx + (p.y - a.y) * dy) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p.x - (a.x + t * dx)).hypot(p.y - (a.y + t * dy))
}

/// How far `p` is from the square `lo`-`hi` (0 inside it).
fn point_square(p: Point, lo: Point, hi: Point) -> f64 {
    let dx = (lo.x - p.x).max(p.x - hi.x).max(0.0);
    let dy = (lo.y - p.y).max(p.y - hi.y).max(0.0);
    dx.hypot(dy)
}

/// How far the segment `a`-`b` is from the square `lo`-`hi` (0 if it touches it). Apart,
/// the nearest pair has an end of the segment or a corner of the square in it.
fn segment_square(a: Point, b: Point, lo: Point, hi: Point) -> f64 {
    if segment_touches(a, b, lo, hi) {
        return 0.0;
    }
    let corners = [lo, Point::new(hi.x, lo.y), hi, Point::new(lo.x, hi.y)];
    corners
        .into_iter()
        .map(|c| point_segment(c, a, b))
        .chain([point_square(a, lo, hi), point_square(b, lo, hi)])
        .fold(f64::INFINITY, f64::min)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lot() -> Footprint {
        Footprint::read_area("area: lot:P4\nring: [[0, 0], [20, 0], [20, 10], [0, 10]]\n")
            .expect("reads")
            .1
    }

    #[test]
    fn a_lots_footprint_reaches_12_m_round_it() {
        let f = lot();
        assert_eq!(f.widen_m(), 12.0);
        assert!(f.reach(Point::new(5.0, 5.0)) <= -12.0 + 1e-9);
        assert!((f.reach(Point::new(32.0, 5.0))).abs() < 1e-9, "12 m east");
        assert!(f.contains(Point::new(31.9, 5.0)));
        assert!(!f.contains(Point::new(32.1, 5.0)));
        assert!((f.reach(Point::new(50.0, 5.0)) - 18.0).abs() < 1e-9);
    }

    #[test]
    fn a_roads_footprint_adds_its_half_width() {
        let (area, f) = Footprint::read_area(
            "area: road:Library Road:2\nline: [[0, 0], [100, 0]]\nhalf_width_m: 4\n",
        )
        .expect("reads");
        assert_eq!(area, "road:Library Road:2");
        assert!(f.contains(Point::new(50.0, 15.9)));
        assert!(!f.contains(Point::new(50.0, 16.1)));
        assert!((f.reach(Point::new(50.0, 2.0)) + 12.0).abs() < 1e-9);
    }

    #[test]
    fn a_footprint_needs_one_shape() {
        assert!(Footprint::read_area("area: a\nring: [[0, 0], [1, 0]]\n").is_err());
        assert!(Footprint::read_area("area: a\n").is_err());
        assert!(
            Footprint::read_area("area: a\nring: [[0, 0], [1, 0], [1, 1]]\nline: [[0, 0]]\n")
                .is_err()
        );
    }

    #[test]
    fn the_chunks_a_footprint_reaches() {
        let grid = Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid");
        // The lot at (100..120, 100..110): 12 m round is 88..132, 88..122: chunks 1 and 2
        // along x, chunk 1 along y.
        let f = Footprint::read_area(
            "area: a\nring: [[100, 100], [120, 100], [120, 110], [100, 110]]\n",
        )
        .expect("reads")
        .1;
        let keys = f.chunks_within(&grid, 0.0);
        assert_eq!(
            keys,
            BTreeSet::from([ChunkKey::new(1, 1), ChunkKey::new(2, 1)])
        );
        // The square's corner nearest the lot decides, not its middle.
        assert!(f.square_reach(Point::new(128.0, 64.0), Point::new(192.0, 128.0)) <= 0.0);
    }

    #[test]
    fn a_footprint_reads_back_as_written() {
        let f = lot();
        let text = serde_saphyr::to_string(&f).expect("writes");
        let back: Footprint = serde_saphyr::from_str(&text).expect("reads");
        assert_eq!(back, f);
    }
}
