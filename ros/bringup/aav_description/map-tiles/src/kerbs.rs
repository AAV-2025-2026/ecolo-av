//! The kerbs the drives saw, as lines: the map joiner's step 9 (`kerb-bake`,
//! `docs/designs/2026-12-15_map-joiner.md` §4). No ROS.
//!
//! ```text
//!  each drive's steps (the step finder, map frame)
//!      ──▶ agreed: kept where 2 drives or more saw a step within 0.2 m
//!      ──▶ knots: the kept steps averaged in 0.5 m squares (the middle of the kerb's band)
//!      ──▶ chained: each knot to its nearest within 1 m, from one end of the line
//!      ──▶ smoothed, simplified (0.1 m), lines under 1 m dropped
//!      ──▶ kerbs/i_j.yaml ([`layer::write`]), each line whole in the chunk of its middle
//! ```
//!
//! | Rule | Why |
//! |---|---|
//! | two drives must agree | one drive's grass edge, parked car's foot or noise isn't a kerb (the design's risks) |
//! | the step's high side is kept | the finder gives the kerb's face and top: the line lies on the kerb, a few cm behind its face |
//! | a line whole in one chunk | as the lane layer's items: the reader loads the layer whole |
//!
//! - [`area`]: what `map-area` wrote that the bake reads (`passes.yaml`, each drive's
//!   `poses.tum`) and the lidar's mount (`vehicle.yaml`).
//! - [`layer`]: the `kerbs/` folder written, the area's old kerbs replaced.
//! - `finder` (feature `bag`): each drive's clouds through the step finder.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt;

pub mod area;
#[cfg(feature = "bag")]
pub mod finder;
pub mod layer;

/// A place and heading in the plane (m, rad): a car's pose, or the move of one drive's
/// map onto another's.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, positive to the left (REP-103).
    pub yaw: f64,
}

impl Pose {
    /// A pose.
    #[must_use]
    pub const fn new(x: f64, y: f64, yaw: f64) -> Self {
        Self { x, y, yaw }
    }

    /// This pose, then `b` in its frame (`slam_map.compose`).
    #[must_use]
    pub fn then(self, b: Self) -> Self {
        let [x, y] = self.apply([b.x, b.y]);
        Self::new(x, y, self.yaw + b.yaw)
    }

    /// `p`, from this pose's frame, in the frame the pose is in.
    #[must_use]
    pub fn apply(self, p: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        [self.x + c * p[0] - s * p[1], self.y + s * p[0] + c * p[1]]
    }
}

/// One step the finder saw, in the map frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// Where (m).
    pub at: [f64; 2],
    /// How far it stands over the road under the car (m).
    pub height_m: f64,
}

/// How steps become kerb lines. Metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KerbShape {
    /// A step counts for another drive when that drive saw one this near (the design: 0.2 m).
    pub agree_m: f64,
    /// How many drives must have seen a step there (the design: 2).
    pub min_drives: usize,
    /// The squares the kept steps are averaged in: about the kerb band's width and more.
    pub knot_m: f64,
    /// The farthest two knots of one line may be apart.
    pub link_m: f64,
    /// A line's corners are kept where it bends more than this (Douglas-Peucker).
    pub tolerance_m: f64,
    /// Shorter lines are dropped: a lone patch isn't a kerb.
    pub min_length_m: f64,
}

impl Default for KerbShape {
    fn default() -> Self {
        Self {
            agree_m: 0.2,
            min_drives: 2,
            knot_m: 0.5,
            link_m: 1.0,
            tolerance_m: 0.1,
            min_length_m: 1.0,
        }
    }
}

/// Why a [`KerbShape`] can't make lines.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum KerbShapeError {
    /// A length isn't above 0.
    Length(&'static str, f64),
    /// `link_m` is less than `knot_m`: neighbouring knots could never join.
    Link {
        /// m.
        link_m: f64,
        /// m.
        knot_m: f64,
    },
    /// `min_drives` is 0.
    NoDrives,
}

impl fmt::Display for KerbShapeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Length(name, v) => write!(f, "{name} {v} m: needs a length above 0"),
            Self::Link { link_m, knot_m } => {
                write!(f, "link_m {link_m} m must be at least knot_m {knot_m} m")
            }
            Self::NoDrives => write!(f, "min_drives must be 1 or more"),
        }
    }
}

impl std::error::Error for KerbShapeError {}

impl KerbShape {
    /// The shape, if it can make lines.
    ///
    /// # Errors
    ///
    /// [`KerbShapeError`]: a length not above 0, a link shorter than a knot, no drives.
    pub fn checked(self) -> Result<Self, KerbShapeError> {
        for (name, v) in [
            ("agree_m", self.agree_m),
            ("knot_m", self.knot_m),
            ("link_m", self.link_m),
            ("tolerance_m", self.tolerance_m),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(KerbShapeError::Length(name, v));
            }
        }
        if self.link_m < self.knot_m {
            return Err(KerbShapeError::Link {
                link_m: self.link_m,
                knot_m: self.knot_m,
            });
        }
        if self.min_drives == 0 {
            return Err(KerbShapeError::NoDrives);
        }
        Ok(self)
    }
}

/// A step that enough drives agree on.
#[derive(Clone, Debug, PartialEq)]
pub struct Agreed {
    /// The step.
    pub step: Step,
    /// The drives that saw a step within [`KerbShape::agree_m`] (their index), sorted.
    pub drives: Vec<usize>,
}

/// One kerb, as a line (map frame).
#[derive(Clone, Debug, PartialEq)]
pub struct KerbLine {
    /// Its points (m); the first again at the end when it closes on itself.
    pub points: Vec<[f64; 2]>,
    /// The median step over the road (m).
    pub height_m: f64,
    /// How many drives saw it.
    pub drives: u32,
}

impl KerbLine {
    /// Its length (m).
    #[must_use]
    pub fn length(&self) -> f64 {
        length(&self.points)
    }

    /// The point halfway along it: the chunk it lives in is this point's.
    #[must_use]
    pub fn middle(&self) -> [f64; 2] {
        let half = self.length() / 2.0;
        let mut gone = 0.0;
        for w in self.points.windows(2) {
            let d = distance(w[0], w[1]);
            if gone + d >= half && d > 0.0 {
                let t = (half - gone) / d;
                return [
                    w[0][0] + t * (w[1][0] - w[0][0]),
                    w[0][1] + t * (w[1][1] - w[0][1]),
                ];
            }
            gone += d;
        }
        self.points.first().copied().unwrap_or_default()
    }
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}

fn length(points: &[[f64; 2]]) -> f64 {
    points.windows(2).map(|w| distance(w[0], w[1])).sum()
}

/// The steps of every drive, by square: (which drive, where).
type ByDrive = HashMap<(i64, i64), Vec<(usize, [f64; 2])>>;

fn square(p: [f64; 2], size: f64) -> (i64, i64) {
    ((p[0] / size).floor() as i64, (p[1] / size).floor() as i64)
}

fn around((i, j): (i64, i64)) -> impl Iterator<Item = (i64, i64)> {
    (-1..=1).flat_map(move |di| (-1..=1).map(move |dj| (i + di, j + dj)))
}

/// The steps that at least [`KerbShape::min_drives`] drives saw: each drive's steps kept
/// where other drives saw one within [`KerbShape::agree_m`]. `drives[d]`: drive `d`'s steps.
#[must_use]
pub fn agreed(drives: &[Vec<Step>], shape: &KerbShape) -> Vec<Agreed> {
    let mut index = ByDrive::new();
    for (d, steps) in drives.iter().enumerate() {
        for s in steps {
            index
                .entry(square(s.at, shape.agree_m))
                .or_default()
                .push((d, s.at));
        }
    }
    let mut out = Vec::new();
    for (d, steps) in drives.iter().enumerate() {
        for s in steps {
            let mut saw: BTreeSet<usize> = around(square(s.at, shape.agree_m))
                .filter_map(|k| index.get(&k))
                .flatten()
                .filter(|(_, q)| distance(s.at, *q) <= shape.agree_m)
                .map(|(other, _)| *other)
                .collect();
            saw.insert(d);
            if saw.len() >= shape.min_drives {
                out.push(Agreed {
                    step: *s,
                    drives: saw.into_iter().collect(),
                });
            }
        }
    }
    out
}

/// The kept steps averaged in one square.
#[derive(Debug, Default)]
struct Knot {
    sum: [f64; 2],
    heights: Vec<f64>,
    drives: BTreeSet<usize>,
}

impl Knot {
    fn at(&self) -> [f64; 2] {
        let n = self.heights.len().max(1) as f64;
        [self.sum[0] / n, self.sum[1] / n]
    }
}

/// The kerb lines through the agreed steps ([`agreed`]), longest first.
#[must_use]
pub fn lines(steps: &[Agreed], shape: &KerbShape) -> Vec<KerbLine> {
    let mut squares: BTreeMap<(i64, i64), Knot> = BTreeMap::new();
    for a in steps {
        let knot = squares.entry(square(a.step.at, shape.knot_m)).or_default();
        knot.sum[0] += a.step.at[0];
        knot.sum[1] += a.step.at[1];
        knot.heights.push(a.step.height_m);
        knot.drives.extend(&a.drives);
    }
    let knots: Vec<Knot> = squares.into_values().collect();
    let at: Vec<[f64; 2]> = knots.iter().map(Knot::at).collect();
    let mut out: Vec<KerbLine> = groups(&at, shape.link_m)
        .into_iter()
        .flat_map(|group| chains(&at, group, shape.link_m))
        .filter_map(|chain| {
            let points = simplify(
                &smooth(&chain.iter().map(|&i| at[i]).collect::<Vec<_>>()),
                shape.tolerance_m,
            );
            if length(&points) < shape.min_length_m {
                return None;
            }
            let mut heights: Vec<f64> = chain
                .iter()
                .flat_map(|&i| knots[i].heights.iter().copied())
                .collect();
            let drives: BTreeSet<usize> = chain
                .iter()
                .flat_map(|&i| knots[i].drives.iter().copied())
                .collect();
            Some(KerbLine {
                points,
                height_m: median(&mut heights),
                drives: u32::try_from(drives.len()).unwrap_or(u32::MAX),
            })
        })
        .collect();
    out.sort_by(|a, b| b.length().total_cmp(&a.length()));
    out
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    match values.len() {
        0 => 0.0,
        n if n % 2 == 1 => values[n / 2],
        n => (values[n / 2 - 1] + values[n / 2]) / 2.0,
    }
}

/// The knots joined into groups: two knots within `link` are in one group.
fn groups(at: &[[f64; 2]], link: f64) -> Vec<Vec<usize>> {
    let mut parent: Vec<usize> = (0..at.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut index: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, p) in at.iter().enumerate() {
        index.entry(square(*p, link)).or_default().push(i);
    }
    for (i, p) in at.iter().enumerate() {
        let near: Vec<usize> = around(square(*p, link))
            .filter_map(|k| index.get(&k))
            .flatten()
            .copied()
            .filter(|&j| j > i && distance(*p, at[j]) <= link)
            .collect();
        for j in near {
            let (a, b) = (root(&mut parent, i), root(&mut parent, j));
            parent[a.max(b)] = a.min(b);
        }
    }
    let mut out: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..at.len() {
        let r = root(&mut parent, i);
        out.entry(r).or_default().push(i);
    }
    out.into_values().collect()
}

/// One group's knots as chains: from the knot farthest from the first one left (an end),
/// each step to the nearest knot left within `link`. A chain whose ends meet is closed.
fn chains(at: &[[f64; 2]], group: Vec<usize>, link: f64) -> Vec<Vec<usize>> {
    let mut left: BTreeSet<usize> = group.into_iter().collect();
    let mut out = Vec::new();
    while let Some(&first) = left.iter().next() {
        let start = left
            .iter()
            .copied()
            .max_by(|&a, &b| distance(at[first], at[a]).total_cmp(&distance(at[first], at[b])))
            .unwrap_or(first);
        left.remove(&start);
        let mut chain = vec![start];
        let mut last = start;
        while let Some(next) = left
            .iter()
            .copied()
            .filter(|&j| distance(at[last], at[j]) <= link)
            .min_by(|&a, &b| distance(at[last], at[a]).total_cmp(&distance(at[last], at[b])))
        {
            left.remove(&next);
            chain.push(next);
            last = next;
        }
        if chain.len() >= 4 && distance(at[start], at[last]) <= link {
            chain.push(start);
        }
        out.push(chain);
    }
    out
}

/// Each inner point the mean of itself and its two neighbours; the ends kept (a closed
/// line's start, which is also its end, too).
fn smooth(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut out = Vec::with_capacity(points.len());
    out.push(points[0]);
    out.extend(points.windows(3).map(|w| {
        [
            (w[0][0] + w[1][0] + w[2][0]) / 3.0,
            (w[0][1] + w[1][1] + w[2][1]) / 3.0,
        ]
    }));
    out.push(points[points.len() - 1]);
    out
}

/// m from `p` to the segment `a`-`b`.
fn to_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
}

/// Douglas-Peucker: the corners further than `tolerance` from the line between their
/// neighbours kept, the ends always.
fn simplify(points: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut keep = vec![false; points.len()];
    keep[0] = true;
    keep[points.len() - 1] = true;
    let mut spans = vec![(0, points.len() - 1)];
    while let Some((a, b)) = spans.pop() {
        let worst = (a + 1..b)
            .map(|i| (i, to_segment(points[i], points[a], points[b])))
            .max_by(|x, y| x.1.total_cmp(&y.1));
        if let Some((i, _)) = worst.filter(|(_, d)| *d > tolerance) {
            keep[i] = true;
            spans.push((a, i));
            spans.push((i, b));
        }
    }
    points
        .iter()
        .zip(keep)
        .filter_map(|(p, k)| k.then_some(*p))
        .collect()
}

#[cfg(test)]
#[path = "kerbs_tests.rs"]
mod tests;
