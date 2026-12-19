//! ① Map, live (Places as the home, step 3; `docs/designs/2026-12-18_places-home.md`): see
//! what you record while you record it. Each pass keeps two grids:
//!
//! | Grid | Cell | Filled by |
//! |---|---|---|
//! | occupied | [`crate::RESOLUTION`] m (the bake's) | the cubes: a cell is in the pass when a cube fell in it in [`crate::PASS_SHARE`] of the clouds that **looked at it** (so a moving car keeps what went out of view) |
//! | seen | [`SEEN`] m | each ray from the sensor to a cube: every cell it reaches was seen; one it crosses with no ray ending in it was empty |
//!
//! Across the passes:
//!
//! | Word | Means |
//! |---|---|
//! | static | occupied in every pass (the bake keeps it), and 2 passes or more |
//! | once | occupied in one pass only, or in some but not all where a pass never looked |
//! | moved | occupied in some passes, but another pass **looked through** it (rays crossed its seen cell, none ended there): a person, a moved chair. The bake leaves it out |
//! | gap | a seen-grid cell next to a seen one that no pass has seen yet: go there |
//!
//! No ROS, no dependencies.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::{cell_of, Cell, Pass};

/// m: the seen grid's cell (coarser than the occupied grid: rays are many).
pub const SEEN: f64 = 0.5;
/// m: a ray longer than this is cut (the lidar's useful range for a map).
pub const RAY: f64 = 40.0;

/// One pass, being recorded or done.
#[derive(Debug, Clone, PartialEq)]
pub struct CoverPass {
    resolution: f64,
    clouds: u32,
    /// Fine cells: the clouds a cube fell in each.
    occupied: HashMap<Cell, u32>,
    /// Seen cells: the clouds whose rays reached each (crossed it or ended in it).
    looks: HashMap<Cell, u32>,
    /// Seen cells a ray crossed, and seen cells a ray ended in: once any cloud did.
    crossed: BTreeSet<Cell>,
    ends: BTreeSet<Cell>,
}

impl CoverPass {
    /// A new pass; `None` for a bad cell size.
    #[must_use]
    pub fn new(resolution: f64) -> Option<Self> {
        (resolution.is_finite() && resolution > 0.0).then(|| Self {
            resolution,
            clouds: 0,
            occupied: HashMap::new(),
            looks: HashMap::new(),
            crossed: BTreeSet::new(),
            ends: BTreeSet::new(),
        })
    }

    /// One cloud: `points` already in the map's frame, `from` the sensor there (x, y).
    pub fn add(&mut self, from: (f64, f64), points: &[[f64; 3]]) {
        self.clouds += 1;
        let fine: BTreeSet<Cell> = points
            .iter()
            .filter_map(|p| cell_of(p[0], p[1], self.resolution))
            .collect();
        for c in fine {
            *self.occupied.entry(c).or_insert(0) += 1;
        }
        let ends: BTreeSet<Cell> = points
            .iter()
            .filter_map(|p| {
                let (dx, dy) = (p[0] - from.0, p[1] - from.1);
                let d = dx.hypot(dy);
                // Cut at RAY: the end moved in along the ray.
                let k = if d > RAY { RAY / d } else { 1.0 };
                cell_of(from.0 + dx * k, from.1 + dy * k, SEEN)
            })
            .collect();
        let Some(start) = cell_of(from.0, from.1, SEEN) else {
            return;
        };
        let mut reached = BTreeSet::new();
        for &end in &ends {
            let cells = line(start, end);
            let crossed = cells.len().saturating_sub(1);
            self.crossed.extend(cells.iter().take(crossed).copied());
            reached.extend(cells);
        }
        self.ends.extend(ends);
        for c in reached {
            *self.looks.entry(c).or_insert(0) += 1;
        }
    }

    /// Clouds so far.
    #[must_use]
    pub fn clouds(&self) -> u32 {
        self.clouds
    }

    /// Its occupied cells (the bake's pass): those a cube fell in for [`crate::PASS_SHARE`]
    /// of the clouds that looked at them, so a moving car keeps what passed out of view.
    /// `None` with no cloud.
    #[must_use]
    pub fn pass(&self) -> Option<Pass> {
        if self.clouds == 0 {
            return None;
        }
        let cells = self
            .occupied
            .iter()
            .filter(|(&c, &n)| {
                let looks = seen_cell(c, self.resolution)
                    .and_then(|s| self.looks.get(&s).copied())
                    .unwrap_or(self.clouds)
                    .max(n);
                f64::from(n) >= f64::from(looks) * crate::PASS_SHARE
            })
            .map(|(&c, _)| c)
            .collect();
        Some(Pass {
            resolution: self.resolution,
            clouds: self.clouds,
            cells,
        })
    }

    /// The seen grid's cells.
    #[must_use]
    pub fn seen(&self) -> BTreeSet<Cell> {
        self.looks.keys().copied().collect()
    }

    /// A ray went through this seen cell and none ended in it: it was empty this pass.
    #[must_use]
    pub fn looked_through(&self, seen: Cell) -> bool {
        self.crossed.contains(&seen) && !self.ends.contains(&seen)
    }
}

/// The cells on the line from `a` to `b`, both ends in (Bresenham's).
#[must_use]
pub fn line(a: Cell, b: Cell) -> Vec<Cell> {
    let (mut x, mut y) = a;
    let (dx, dy) = ((b.0 - x).abs(), -(b.1 - y).abs());
    let (sx, sy) = (if x < b.0 { 1 } else { -1 }, if y < b.1 { 1 } else { -1 });
    let mut err = dx + dy;
    let mut out = Vec::with_capacity(usize::try_from(dx.max(-dy)).unwrap_or(0) + 1);
    loop {
        out.push((x, y));
        if (x, y) == b {
            return out;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
    }
}

/// What a cell is, across the passes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Look {
    /// In every pass, 2 or more: the bake keeps it.
    Static,
    /// Seen in too few passes to say.
    Once,
    /// Gone between passes, looked through: left out.
    Moved,
}

/// The passes, summed up for the page.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Summary {
    /// m: the occupied cell's side.
    pub resolution: f64,
    /// Each occupied cell and its look.
    pub cells: BTreeMap<Cell, Look>,
    /// The seen grid's cells no pass has seen, next to seen ones ([`SEEN`] m).
    pub gaps: BTreeSet<Cell>,
    /// Passes summed (the live one too).
    pub passes: usize,
    /// Static cells over every occupied cell: 0 to 1.
    pub static_share: f64,
    /// The moved cells as groups (8-connected): how many things moved.
    pub moved_groups: usize,
}

/// The seen cell an occupied cell lies in.
fn seen_cell(c: Cell, resolution: f64) -> Option<Cell> {
    cell_of(
        (f64::from(c.0) + 0.5) * resolution,
        (f64::from(c.1) + 0.5) * resolution,
        SEEN,
    )
}

/// The passes summed: each occupied cell's look, the gaps, the share.
#[must_use]
pub fn summary(passes: &[&CoverPass]) -> Summary {
    let done: Vec<(Pass, &CoverPass)> = passes
        .iter()
        .filter_map(|p| p.pass().map(|o| (o, *p)))
        .collect();
    let Some(resolution) = done.first().map(|(p, _)| p.resolution) else {
        return Summary::default();
    };
    let mut counts: HashMap<Cell, usize> = HashMap::new();
    for (p, _) in &done {
        for c in &p.cells {
            *counts.entry(*c).or_insert(0) += 1;
        }
    }
    let n = done.len();
    let cells: BTreeMap<Cell, Look> = counts
        .iter()
        .map(|(&c, &k)| {
            let look = if n >= 2 && k == n {
                Look::Static
            } else {
                // Looked through: a pass that saw its seen cell but had nothing in it.
                let through = seen_cell(c, resolution).is_some_and(|s| {
                    done.iter()
                        .any(|(p, cover)| !p.cells.contains(&c) && cover.looked_through(s))
                });
                if n >= 2 && through {
                    Look::Moved
                } else {
                    Look::Once
                }
            };
            (c, look)
        })
        .collect();
    let seen: BTreeSet<Cell> = done.iter().flat_map(|(_, c)| c.seen()).collect();
    let gaps = seen
        .iter()
        .flat_map(|&(i, j)| [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)])
        .filter(|c| !seen.contains(c))
        .collect();
    let total = cells.len();
    let statics = cells.values().filter(|l| **l == Look::Static).count();
    let count = |n: usize| f64::from(u32::try_from(n).unwrap_or(u32::MAX));
    let static_share = if total == 0 {
        0.0
    } else {
        count(statics) / count(total)
    };
    let moved: BTreeSet<Cell> = cells
        .iter()
        .filter(|(_, l)| **l == Look::Moved)
        .map(|(c, _)| *c)
        .collect();
    Summary {
        resolution,
        cells,
        gaps,
        passes: n,
        static_share,
        moved_groups: groups(&moved),
    }
}

/// How many 8-connected groups the cells make.
#[must_use]
pub fn groups(cells: &BTreeSet<Cell>) -> usize {
    let mut left = cells.clone();
    let mut count = 0;
    while let Some(&first) = left.iter().next() {
        count += 1;
        let mut stack = vec![first];
        left.remove(&first);
        while let Some((i, j)) = stack.pop() {
            for di in -1..=1 {
                for dj in -1..=1 {
                    let c = (i + di, j + dj);
                    if left.remove(&c) {
                        stack.push(c);
                    }
                }
            }
        }
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::RESOLUTION;

    /// A wall along y = 3 from x = -2 to 2, and maybe a person at (x, 1.5).
    fn cloud(person: Option<f64>) -> Vec<[f64; 3]> {
        let mut pts: Vec<[f64; 3]> = (-20..=20)
            .map(|k| [f64::from(k) * 0.1, 3.05, 0.5])
            .collect();
        if let Some(x) = person {
            pts.push([x + 0.05, 1.55, 1.0]);
        }
        pts
    }

    fn pass(person: Option<f64>) -> CoverPass {
        let mut p = CoverPass::new(RESOLUTION).expect("pass");
        for _ in 0..10 {
            p.add((0.0, 0.0), &cloud(person));
        }
        p
    }

    #[test]
    fn a_line_holds_both_ends_and_no_gap() {
        let l = line((0, 0), (5, 2));
        assert_eq!(l.first(), Some(&(0, 0)));
        assert_eq!(l.last(), Some(&(5, 2)));
        assert_eq!(l.len(), 6);
        assert_eq!(line((3, 3), (3, 3)), vec![(3, 3)]);
        assert_eq!(line((0, 0), (-3, 0)).len(), 4);
    }

    #[test]
    fn the_wall_is_static_and_the_person_who_left_moved() {
        // Pass 1: the person in front; pass 2: they walked off, the lidar sees through.
        let (a, b) = (pass(Some(1.0)), pass(None));
        let s = summary(&[&a, &b]);
        assert_eq!(s.passes, 2);
        let person = cell_of(1.05, 1.55, RESOLUTION).expect("cell");
        assert_eq!(s.cells.get(&person), Some(&Look::Moved));
        let wall = cell_of(0.05, 3.05, RESOLUTION).expect("cell");
        assert_eq!(s.cells.get(&wall), Some(&Look::Static));
        assert_eq!(s.moved_groups, 1);
        assert!(
            s.static_share > 0.9 && s.static_share < 1.0,
            "{}",
            s.static_share
        );
    }

    #[test]
    fn one_pass_says_nothing_is_static_yet() {
        let s = summary(&[&pass(None)]);
        assert!(s.cells.values().all(|l| *l == Look::Once));
        assert_eq!(s.static_share, 0.0);
    }

    #[test]
    fn a_thing_never_looked_through_is_not_called_moved() {
        // Pass 2 looks only to the left: the person's cell at x = 1 was never seen again.
        let a = pass(Some(1.0));
        let mut b = CoverPass::new(RESOLUTION).expect("pass");
        b.add((0.0, 0.0), &[[-1.0, 3.0, 0.5]]);
        let s = summary(&[&a, &b]);
        let person = cell_of(1.05, 1.55, RESOLUTION).expect("cell");
        assert_eq!(s.cells.get(&person), Some(&Look::Once));
    }

    #[test]
    fn gaps_ring_what_was_seen() {
        let s = summary(&[&pass(None)]);
        assert!(!s.gaps.is_empty());
        // Behind the car (y < 0) nothing was seen: the cell just behind it is a gap.
        assert!(s.gaps.contains(&(0, -1)));
        // The car's own cell was seen.
        assert!(!s.gaps.contains(&(0, 0)));
    }

    #[test]
    fn a_far_ray_is_cut() {
        let mut p = CoverPass::new(RESOLUTION).expect("pass");
        p.add((0.0, 0.0), &[[1000.0, 0.0, 0.0]]);
        let far = p.seen().iter().map(|c| c.0).max().unwrap_or(0);
        assert_eq!(far, cell_of(RAY, 0.0, SEEN).expect("cell").0);
    }

    #[test]
    fn a_moving_car_keeps_a_post_it_saw_for_a_short_while() {
        // 100 clouds driving along x; the post at (5, 2) is in view (within 4 m) only for
        // about a fifth of them.
        let mut p = CoverPass::new(RESOLUTION).expect("pass");
        for k in 0..100 {
            let x = f64::from(k) * 0.2;
            let mut pts = vec![[x + 1.0, -2.0, 0.5]];
            if (x - 5.0).abs() < 2.0 {
                pts.push([5.05, 2.05, 0.8]);
            }
            p.add((x, 0.0), &pts);
        }
        let post = cell_of(5.05, 2.05, RESOLUTION).expect("cell");
        assert!(p.pass().expect("pass").cells.contains(&post));
    }

    #[test]
    fn a_wall_cell_that_flickers_is_not_moved() {
        // Pass 2 misses one wall cell but still ends rays in its seen cell: not looked through.
        let a = pass(None);
        let mut b = CoverPass::new(RESOLUTION).expect("pass");
        let wall: Vec<[f64; 3]> = cloud(None)
            .into_iter()
            .filter(|p| !(0.0..0.2).contains(&p[0]))
            .collect();
        for _ in 0..10 {
            b.add((0.0, 0.0), &wall);
        }
        let s = summary(&[&a, &b]);
        let gone = cell_of(0.05, 3.05, RESOLUTION).expect("cell");
        assert_eq!(s.cells.get(&gone), Some(&Look::Once));
        assert_eq!(s.moved_groups, 0);
    }

    #[test]
    fn groups_count_touching_cells_once() {
        let cells: BTreeSet<Cell> = [(0, 0), (1, 1), (5, 5), (5, 6), (9, 0)]
            .into_iter()
            .collect();
        assert_eq!(groups(&cells), 3);
        assert_eq!(groups(&BTreeSet::new()), 0);
    }
}
