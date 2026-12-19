//! The car's lane at a point: its centre and its bounds, soft and hard.
//!
//! ```text
//!   ══════════════ kerb ═══════════════   ┐ left_hard: across the lanes beside, to a kerb
//!   ── ── ── ── ── dashed ── ── ── ── ─   ┤ left_soft: to the lane's own left line
//!                                          (a kerb: EDGE_INSET inside it, lanes.yaml's edge line)
//!   ● ──────── the lane's centre ──────►
//!   ────────────── solid ──────────────   ┤ right_soft
//!   (no lane beside, no kerb drawn)       ┘ right_hard: the line + EDGE_INSET
//! ```
//!
//! A **soft** bound (`solid`, `dashed`, `none`) may be crossed to pass; a **hard** one (a
//! kerb) never. The hard bound walks across the lanes beside (`left_lane`, `right_lane`,
//! `opposite`, the ones sharing the line) until a kerb; where no lane is beside and no kerb
//! drawn, the kerb is taken [`EDGE_INSET`] beyond the last line, as `lanes.yaml`'s roads take
//! theirs (`aav_description/lane_map.py`).

use crate::{Id, LaneletMap, LineKind, Place, Point};

/// m from a lane's outer line to the kerb when no kerb is drawn (`lanes.yaml`'s
/// `edge_inset`, `tools/campus_world.py`'s `EDGE_INSET`).
pub const EDGE_INSET: f64 = 0.5;
/// m: lanes whose centre passes this near are looked at.
const REACH: f64 = 8.0;
/// m: a lane's bound this near another's line lies on it.
const ON_LINE: f64 = 0.05;
/// Lanes crossed at most, walking out to a hard bound.
const MOST_ACROSS: usize = 6;

/// The car's lane at one place: its centre, its way, and its bounds (m, all positive).
#[derive(Debug, Clone, PartialEq)]
pub struct LaneAt {
    /// The lane.
    pub lanelet: Id,
    /// Its centre line's foot, map frame, m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad: the way the lane is driven there.
    pub heading: f64,
    /// m from the centre to the lane's left line.
    pub left_soft: f64,
    /// m to its right line.
    pub right_soft: f64,
    /// m to the left kerb.
    pub left_hard: f64,
    /// m to the right kerb.
    pub right_hard: f64,
    /// The street's name, else `lane <id>`.
    pub road: String,
}

fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

impl LaneletMap {
    /// m left (+) of `place`'s foot the point (x, y) is, square to the lane.
    fn left_of(place: &Place, x: f64, y: f64) -> f64 {
        (x - place.foot.x) * -place.heading.sin() + (y - place.foot.y) * place.heading.cos()
    }

    /// The lanes holding (x, y) within `margin` m of their bounds, nearest centre first.
    fn holding(&self, x: f64, y: f64, margin: f64) -> Vec<(Place, f64, f64)> {
        self.places_near(x, y, REACH + margin)
            .into_iter()
            .filter_map(|place| {
                let (l, r) = self.half_widths(place.lanelet, place.along)?;
                let left = Self::left_of(&place, x, y);
                (left <= l + margin && left >= -r - margin).then_some((place, l, r))
            })
            .collect()
    }

    /// The street a lane is on: its `road`, else `lane <id>`.
    #[must_use]
    pub fn road_name(&self, id: Id) -> String {
        self.lanelet(id)
            .and_then(|l| l.road.clone())
            .filter(|r| !r.is_empty())
            .unwrap_or_else(|| format!("lane {id}"))
    }

    /// The car's lane at (x, y), driving at `heading` (rad): the nearest lane whose bounds
    /// (plus `margin` m) hold the point and that runs within `max_turn` rad of `heading`.
    /// `None` off every lane.
    #[must_use]
    pub fn lane_at(
        &self,
        x: f64,
        y: f64,
        heading: f64,
        max_turn: f64,
        margin: f64,
    ) -> Option<LaneAt> {
        let holding = self.holding(x, y, margin);
        let along = holding
            .iter()
            .find(|(p, _, _)| wrap(heading - p.heading).abs() <= max_turn)
            .cloned();
        // Driven the wrong way in a lane: the lane beside going this way (`opposite`), as a
        // two-way road's lane is the one for the way the car faces.
        let (place, l, r) = along.or_else(|| {
            holding.iter().find_map(|(p, _, _)| {
                if wrap(heading - p.heading).abs() < std::f64::consts::PI - max_turn {
                    return None;
                }
                let other = self.sides(p.lanelet).opposite?;
                let place = self.place_on(other, x, y)?;
                let (l, r) = self.half_widths(other, place.along)?;
                Some((place, l, r))
            })
        })?;
        let lane = self.lanelet(place.lanelet)?;
        let left_hard = l + self.beyond(place.lanelet, lane.left, place.foot);
        let right_hard = r + self.beyond(place.lanelet, lane.right, place.foot);
        // A lane whose own line is a kerb: its soft bound EDGE_INSET inside it, where
        // lanes.yaml paints its edge line.
        let soft = |line: Id, d: f64| {
            if self.line(line).is_some_and(|l| l.kind == LineKind::Curb) {
                (d - EDGE_INSET).max(0.0)
            } else {
                d
            }
        };
        Some(LaneAt {
            lanelet: place.lanelet,
            x: place.foot.x,
            y: place.foot.y,
            heading: place.heading,
            left_soft: soft(lane.left, l),
            right_soft: soft(lane.right, r),
            left_hard,
            right_hard,
            road: self.road_name(place.lanelet),
        })
    }

    /// Whether a lane going the other way lies beyond `lane`'s left line at (x, y), the
    /// lane's centre there, driven `heading`, its left line `left` m away: one holding the
    /// point as far beyond that line, driven the other way (a two-way road). The campus's
    /// two ways are often two OSM ways, each its own middle line, so a link alone would
    /// miss them.
    #[must_use]
    pub fn oncoming_beside(&self, lane: Id, x: f64, y: f64, heading: f64, left: f64) -> bool {
        let (px, py) = (
            x - 2.0 * left * heading.sin(),
            y + 2.0 * left * heading.cos(),
        );
        self.lane_at(
            px,
            py,
            heading + std::f64::consts::PI,
            std::f64::consts::FRAC_PI_4,
            0.0,
        )
        .is_some_and(|other| other.lanelet != lane)
    }

    /// The streets whose lanes hold (x, y) (within `margin` m), each once: two or more is
    /// a junction, or lanes drawn over each other.
    #[must_use]
    pub fn roads_at(&self, x: f64, y: f64, margin: f64) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for (place, _, _) in self.holding(x, y, margin) {
            let name = self.road_name(place.lanelet);
            if !out.contains(&name) {
                out.push(name);
            }
        }
        out
    }

    /// The lane beside `lane` over its bound `line`, near `at`: a linked one
    /// (`left_lane`, `right_lane`, `opposite`) sharing the line, else one whose bound lies
    /// on it there. `None`: nothing beyond the line.
    #[must_use]
    pub fn lane_over(&self, lane: Id, line: Id, at: Point) -> Option<Id> {
        let sides = self.sides(lane);
        [sides.left_lane, sides.right_lane, sides.opposite]
            .into_iter()
            .flatten()
            .filter(|&n| n != lane)
            .find(|&n| {
                self.lanelet(n)
                    .is_some_and(|other| other.left == line || other.right == line)
            })
            .or_else(|| self.lying_on(lane, line, at))
    }

    /// The lane beside `lane` over `line` with no link: one whose bound lies on `line`
    /// (within [`ON_LINE`] m) near `at` (an imported map's two ways, each its own middle).
    fn lying_on(&self, lane: Id, line: Id, at: Point) -> Option<Id> {
        let points = &self.line(line)?.points;
        let on = crate::nearest_on(points, at)?;
        self.places_near(on.x, on.y, REACH)
            .into_iter()
            .filter(|p| p.lanelet != lane)
            .find(|p| {
                self.lanelet(p.lanelet).is_some_and(|o| {
                    [o.left, o.right].into_iter().any(|b| {
                        self.line(b)
                            .is_some_and(|b| crate::distance_to_line(on, &b.points) <= ON_LINE)
                    })
                })
            })
            .map(|p| p.lanelet)
    }

    /// The bound of `other` away from `line`: the one that isn't it, or, when neither is
    /// it (lying on it), the one further from `at`.
    fn far_line(&self, other: &crate::Lanelet, line: Id, at: Point) -> Id {
        if other.left == line {
            return other.right;
        }
        if other.right == line {
            return other.left;
        }
        let far = |b: Id| {
            self.line(b)
                .map_or(0.0, |l| crate::distance_to_line(at, &l.points))
        };
        if far(other.left) >= far(other.right) {
            other.left
        } else {
            other.right
        }
    }

    /// m from lane `id`'s `line` out to the kerb beyond it, near `at`: 0 at a kerb; each
    /// lane beside sharing the line, its whole width; else [`EDGE_INSET`].
    fn beyond(&self, id: Id, line: Id, at: Point) -> f64 {
        let (mut lane, mut line, mut extra) = (id, line, 0.0);
        for _ in 0..MOST_ACROSS {
            if self.line(line).is_some_and(|l| l.kind == LineKind::Curb) {
                return extra;
            }
            let Some(next) = self.lane_over(lane, line, at) else {
                return extra + EDGE_INSET;
            };
            let Some(other) = self.lanelet(next) else {
                return extra + EDGE_INSET;
            };
            // The same strip driven the other way (a one-lane road both ways: two lanes
            // over the same two lines) is not beyond the line.
            let here = self
                .lanelet(lane)
                .map(|l| (l.left.min(l.right), l.left.max(l.right)));
            if here == Some((other.left.min(other.right), other.left.max(other.right))) {
                return extra + EDGE_INSET;
            }
            let width = self
                .place_on(next, at.x, at.y)
                .and_then(|p| self.half_widths(next, p.along))
                .map_or(0.0, |(l, r)| l + r);
            extra += width;
            line = self.far_line(other, line, at);
            lane = next;
        }
        extra
    }
}
