//! The lane layer's validator (the lane-map design, section 7). Run by the tests, the
//! editor on every edit and save, and every reader at start-up: an **error** refuses the
//! map, a **warning** is logged.
//!
//! | Rule | Level | Fails when |
//! |---|---|---|
//! | ids | error | an id used twice (any kind); a link to an id that isn't there, or of the wrong kind |
//! | links both ways | error | A's `left_lane` is B, but B's `right_lane` isn't A (and the other way); `opposite` the same |
//! | opposite | error | `opposite` lanes share neither line |
//! | no gaps | error | a lane's end more than 5 cm from a `next` lane's start (both lines) |
//! | lines | error | a lane's left and right lines cross |
//! | stops | error | a stop line more than 5 cm from its lanes' ends and not across them; a lane's `stop` not listing that lane |
//! | stops | warning | a stop line across its lane, the lane running on past it (a short road) |
//! | reachable | error | a lane with no way out, unless `dead_end` |
//! | no way in | warning | a lane nothing leads into: a road coming in from beyond the map's edge |
//! | width | warning | narrower than the car with its side margins, or wider than 6 m |
//! | turning radius | warning | a lane turning tighter than the planning turning radius |
//!
//! "No way in" is a warning, not the design's error: an imported map's roads start at its
//! edge (the campus's at the box round it), and a lane there is driven only away from it.
//! The car's numbers come from `vehicle.yaml` through the caller ([`Checks`]), never copied.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use crate::yaml::LaneLayer;
use crate::{Id, Point};

/// m: ends this near meet (no gaps; a stop line on its lane's end).
pub const MEET: f64 = 0.05;
/// m: a lane wider than this is warned about.
pub const MAX_WIDTH: f64 = 6.0;

/// The car's numbers the checks need (from `vehicle.yaml`); 0 turns a check off.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Checks {
    /// m: the car's width with its side margins: a narrower lane is warned about.
    pub min_width: f64,
    /// m: the planning turning radius: a lane turning tighter is warned about.
    pub turning_radius: f64,
}

/// How bad a problem is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// The map is refused.
    Error,
    /// Logged; the map loads.
    Warning,
}

/// One problem the validator found.
#[derive(Debug, Clone, PartialEq)]
pub struct Problem {
    /// Error or warning.
    pub level: Level,
    /// The rule (`ids`, `links`, `opposite`, `gaps`, `lines`, `stops`, `reachable`,
    /// `way_in`, `width`, `radius`).
    pub rule: &'static str,
    /// The items it is about.
    pub ids: Vec<Id>,
    /// What is wrong, in words.
    pub message: String,
}

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let level = match self.level {
            Level::Error => "error",
            Level::Warning => "warning",
        };
        write!(f, "{level} ({}): {}", self.rule, self.message)
    }
}

/// Everything the validator found.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Report {
    /// Each problem, errors first.
    pub problems: Vec<Problem>,
}

impl Report {
    /// The errors.
    pub fn errors(&self) -> impl Iterator<Item = &Problem> {
        self.problems.iter().filter(|p| p.level == Level::Error)
    }

    /// The warnings.
    pub fn warnings(&self) -> impl Iterator<Item = &Problem> {
        self.problems.iter().filter(|p| p.level == Level::Warning)
    }

    /// No errors.
    #[must_use]
    pub fn ok(&self) -> bool {
        self.errors().next().is_none()
    }

    /// The problems about rule `rule`.
    pub fn of(&self, rule: &'static str) -> impl Iterator<Item = &Problem> {
        self.problems.iter().filter(move |p| p.rule == rule)
    }

    /// "N errors, M warnings" and the count by rule, for a log line.
    #[must_use]
    pub fn summary(&self) -> String {
        let mut by: BTreeMap<&str, usize> = BTreeMap::new();
        for p in &self.problems {
            *by.entry(p.rule).or_default() += 1;
        }
        let rules: Vec<String> = by.iter().map(|(r, n)| format!("{r} {n}")).collect();
        format!(
            "{} errors, {} warnings{}",
            self.errors().count(),
            self.warnings().count(),
            if rules.is_empty() {
                String::new()
            } else {
                format!(" ({})", rules.join(", "))
            }
        )
    }
}

struct Found(Vec<Problem>);

impl Found {
    fn add(&mut self, level: Level, rule: &'static str, ids: Vec<Id>, message: String) {
        self.0.push(Problem {
            level,
            rule,
            ids,
            message,
        });
    }
}

fn pt(p: [f64; 2]) -> Point {
    Point::new(p[0], p[1])
}

/// Do segments a-b and c-d cross (touching at an end point doesn't count)?
fn segments_cross(a: Point, b: Point, c: Point, d: Point) -> bool {
    let side = |p: Point, q: Point, r: Point| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let (d1, d2) = (side(c, d, a), side(c, d, b));
    let (d3, d4) = (side(a, b, c), side(a, b, d));
    d1 * d2 < -1e-12 && d3 * d4 < -1e-12
}

fn lines_of(p: &[Point]) -> Vec<[f64; 2]> {
    p.iter().map(|q| [q.x, q.y]).collect()
}

pub(crate) fn lines_cross(a: &[[f64; 2]], b: &[[f64; 2]]) -> bool {
    a.windows(2).any(|s| {
        b.windows(2)
            .any(|t| segments_cross(pt(s[0]), pt(s[1]), pt(t[0]), pt(t[1])))
    })
}

/// The tightest turn along a line: the smallest radius of the circle through three of its
/// points about 2 m apart (m; infinite when straight).
fn tightest(line: &[Point]) -> f64 {
    let mut picked: Vec<Point> = Vec::new();
    for &p in line {
        if picked.last().is_none_or(|q| q.distance(p) >= 2.0) {
            picked.push(p);
        }
    }
    picked
        .windows(3)
        .map(|w| {
            let (a, b, c) = (
                w[0].distance(w[1]),
                w[1].distance(w[2]),
                w[0].distance(w[2]),
            );
            let cross = ((w[1].x - w[0].x) * (w[2].y - w[0].y)
                - (w[1].y - w[0].y) * (w[2].x - w[0].x))
                .abs();
            if cross < 1e-9 {
                f64::INFINITY
            } else {
                a * b * c / (2.0 * cross)
            }
        })
        .fold(f64::INFINITY, f64::min)
}

/// Run every rule over a lane layer.
#[must_use]
pub fn validate(layer: &LaneLayer, checks: &Checks) -> Report {
    let mut found = Found(Vec::new());
    // Ids: once each, across every kind.
    let mut seen: BTreeMap<Id, usize> = BTreeMap::new();
    for id in layer.ids() {
        *seen.entry(id).or_default() += 1;
    }
    for (id, n) in seen.iter().filter(|(_, n)| **n > 1) {
        found.add(
            Level::Error,
            "ids",
            vec![*id],
            format!("id {id} is used {n} times"),
        );
    }
    let lines: BTreeMap<Id, _> = layer.lines.iter().map(|l| (l.id, l)).collect();
    let lanes: BTreeMap<Id, _> = layer.lanes.iter().map(|l| (l.id, l)).collect();
    let stops: BTreeMap<Id, _> = layer.stops.iter().map(|s| (s.id, s)).collect();
    let link = |found: &mut Found, from: Id, what: &str, to: Id, ok: bool, kind: &str| {
        if !ok {
            found.add(
                Level::Error,
                "ids",
                vec![from, to],
                format!("lane {from}'s {what} is {to}, which is no {kind}"),
            );
        }
    };
    for l in &layer.lanes {
        link(
            &mut found,
            l.id,
            "left",
            l.left,
            lines.contains_key(&l.left),
            "line",
        );
        link(
            &mut found,
            l.id,
            "right",
            l.right,
            lines.contains_key(&l.right),
            "line",
        );
        for (what, ids) in [("next", &l.next), ("gives_way_to", &l.gives_way_to)] {
            for &n in ids {
                link(&mut found, l.id, what, n, lanes.contains_key(&n), "lane");
            }
        }
        for (what, n) in [
            ("left_lane", l.left_lane),
            ("right_lane", l.right_lane),
            ("opposite", l.opposite),
        ] {
            if let Some(n) = n {
                link(&mut found, l.id, what, n, lanes.contains_key(&n), "lane");
            }
        }
        if let Some(s) = l.stop {
            link(
                &mut found,
                l.id,
                "stop",
                s,
                stops.contains_key(&s),
                "stop line",
            );
        }
    }
    for s in &layer.stops {
        for &n in &s.lanes {
            if !lanes.contains_key(&n) {
                found.add(
                    Level::Error,
                    "ids",
                    vec![s.id, n],
                    format!("stop line {}'s lanes list {n}, which is no lane", s.id),
                );
            }
        }
    }

    // Links both ways, and opposite lanes share a line.
    for l in &layer.lanes {
        let back = |n: Id, f: fn(&crate::yaml::LaneItem) -> Option<Id>| {
            lanes.get(&n).is_none_or(|b| f(b) == Some(l.id))
        };
        if let Some(b) = l.left_lane.filter(|&b| !back(b, |x| x.right_lane)) {
            found.add(
                Level::Error,
                "links",
                vec![l.id, b],
                format!(
                    "lane {}'s left_lane is {b}, but {b}'s right_lane isn't {}",
                    l.id, l.id
                ),
            );
        }
        if let Some(b) = l.right_lane.filter(|&b| !back(b, |x| x.left_lane)) {
            found.add(
                Level::Error,
                "links",
                vec![l.id, b],
                format!(
                    "lane {}'s right_lane is {b}, but {b}'s left_lane isn't {}",
                    l.id, l.id
                ),
            );
        }
        if let Some(b) = l.opposite {
            if !back(b, |x| x.opposite) {
                found.add(
                    Level::Error,
                    "links",
                    vec![l.id, b],
                    format!(
                        "lane {}'s opposite is {b}, but {b}'s opposite isn't {}",
                        l.id, l.id
                    ),
                );
            }
            if let Some(o) = lanes.get(&b) {
                let mine = [l.left, l.right];
                if !mine.contains(&o.left) && !mine.contains(&o.right) {
                    found.add(
                        Level::Error,
                        "opposite",
                        vec![l.id, b],
                        format!("lanes {} and {b} are opposite but share no line", l.id),
                    );
                }
            }
        }
    }

    // Each lane's lines as driven.
    let driven = |l: &crate::yaml::LaneItem| -> Option<(Vec<Point>, Vec<Point>)> {
        let get = |id: Id| -> Option<Vec<Point>> {
            let mut p: Vec<Point> = lines.get(&id)?.points.iter().map(|q| pt(*q)).collect();
            if l.reversed {
                p.reverse();
            }
            (!p.is_empty()).then_some(p)
        };
        Some((get(l.left)?, get(l.right)?))
    };
    let shapes: BTreeMap<Id, (Vec<Point>, Vec<Point>)> = layer
        .lanes
        .iter()
        .filter_map(|l| Some((l.id, driven(l)?)))
        .collect();
    let mut way_in: BTreeSet<Id> = BTreeSet::new();
    for l in &layer.lanes {
        way_in.extend(l.next.iter().copied());
        let Some((left, right)) = shapes.get(&l.id) else {
            continue;
        };
        // No gaps.
        for &n in &l.next {
            let Some((nl, nr)) = shapes.get(&n) else {
                continue;
            };
            let gap = |a: &[Point], b: &[Point]| match (a.last(), b.first()) {
                (Some(a), Some(b)) => a.distance(*b),
                _ => f64::INFINITY,
            };
            let worst = gap(left, nl).max(gap(right, nr));
            if worst > MEET {
                found.add(
                    Level::Error,
                    "gaps",
                    vec![l.id, n],
                    format!(
                        "lane {}'s end is {worst:.2} m from the start of {n}, its next",
                        l.id
                    ),
                );
            }
        }
        // Lines.
        if let (Some(a), Some(b)) = (lines.get(&l.left), lines.get(&l.right)) {
            if l.left != l.right && lines_cross(&a.points, &b.points) {
                found.add(
                    Level::Error,
                    "lines",
                    vec![l.id],
                    format!(
                        "lane {}'s left line {} and right line {} cross",
                        l.id, l.left, l.right
                    ),
                );
            }
        }
        // Reachable.
        if l.next.is_empty() && !l.dead_end {
            found.add(
                Level::Error,
                "reachable",
                vec![l.id],
                format!(
                    "lane {} has no way out (no next) and isn't a dead_end",
                    l.id
                ),
            );
        }
        // A lane's stop lists it.
        if let Some(s) = l.stop.and_then(|s| stops.get(&s)) {
            if !s.lanes.contains(&l.id) {
                found.add(
                    Level::Error,
                    "stops",
                    vec![l.id, s.id],
                    format!(
                        "lane {}'s stop is {}, whose lanes don't list it",
                        l.id, s.id
                    ),
                );
            }
        }
    }
    for l in &layer.lanes {
        if !way_in.contains(&l.id) {
            found.add(
                Level::Warning,
                "way_in",
                vec![l.id],
                format!("lane {}: no lane leads into it", l.id),
            );
        }
    }

    // Stop lines on their lanes' ends.
    for s in &layer.stops {
        let bar: Vec<Point> = s.points.iter().map(|p| pt(*p)).collect();
        for &n in &s.lanes {
            let Some((left, right)) = shapes.get(&n) else {
                continue;
            };
            let end = match (left.last(), right.last()) {
                (Some(a), Some(b)) => Point::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0),
                _ => continue,
            };
            let off = crate::distance_to_line(end, &bar);
            if off <= MEET {
                continue;
            }
            // Across the lane, but the lane runs on past it (a short road: the lane can't
            // end before its join): a warning; the car still stops at the bar.
            let centre = crate::centre_line(left, right);
            let across = lines_cross(&s.points, &lines_of(&centre));
            let (level, words) = if across {
                (Level::Warning, "runs on past it")
            } else {
                (Level::Error, "is not across it")
            };
            found.add(
                level,
                "stops",
                vec![s.id, n],
                format!(
                    "stop line {} is {off:.2} m from lane {n}'s end and {words}",
                    s.id
                ),
            );
        }
    }

    // Width and turning radius, on the routing model's centres.
    let map = layer.map();
    for lane in map.lanelets() {
        let (mut narrow, mut wide) = (f64::INFINITY, 0.0f64);
        let alongs = std::iter::once(0.0).chain(lane.centre.windows(2).scan(0.0, |walked, w| {
            *walked += w[0].distance(w[1]);
            Some(*walked)
        }));
        for along in alongs {
            if let Some((l, r)) = map.half_widths(lane.id, along) {
                narrow = narrow.min(l + r);
                wide = wide.max(l + r);
            }
        }
        if checks.min_width > 0.0 && narrow < checks.min_width {
            found.add(
                Level::Warning,
                "width",
                vec![lane.id],
                format!(
                    "lane {} is {narrow:.2} m wide in places: under the car's {:.2} m",
                    lane.id, checks.min_width
                ),
            );
        }
        if wide > MAX_WIDTH {
            found.add(
                Level::Warning,
                "width",
                vec![lane.id],
                format!(
                    "lane {} is {wide:.2} m wide in places: over {MAX_WIDTH} m",
                    lane.id
                ),
            );
        }
        let radius = tightest(&lane.centre);
        if checks.turning_radius > 0.0 && radius < checks.turning_radius && !lane.turns_round() {
            found.add(
                Level::Warning,
                "radius",
                vec![lane.id],
                format!(
                    "lane {} turns at {radius:.2} m: tighter than the planning radius {:.2} m",
                    lane.id, checks.turning_radius
                ),
            );
        }
    }
    found.0.sort_by_key(|p| p.level);
    Report { problems: found.0 }
}
