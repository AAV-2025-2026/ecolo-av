//! A Lanelet2 map (read by [`LaneletMap::from_osm`]) as a lane layer: the importer
//! (`lanemap-import`). Lanelet2 stays only as this: an `.osm` read once, never at run time
//! (Ben, 14 Dec).
//!
//! | Lanelet2 | Lane layer |
//! |---|---|
//! | a lanelet's left and right ways | its `left`, `right` lines; `line_thin` dashed, solid; `curbstone` kerb; `virtual` none |
//! | following (lines meet) | `next`; none: `dead_end` |
//! | beside over a crossable line | `left_lane`, `right_lane` |
//! | a stop sign's rule and its `ref_line` | a stop line, its `lanes`; each lane's `stop` |
//! | `speed_limit`, `name` | `speed` (m/s), `road` |
//! | `highway`; `service=parking_aisle` | `kind`: the `highway` value; `parking_aisle` for a lot's aisle ([`crate::PARKING_AISLE`]) |
//! | two lanes' lines lying on each other, drawn opposite ways (a two-way road's middle, drawn once a way) | one line, kept as the first lane drew it; the other lane `reversed` with every line of its own, and the two `opposite` |
//!
//! Ids are the `.osm`'s (ways' and relations' share one space in maps
//! `tools/campus_lanelet.py` writes); points to 1 cm.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::yaml::{LaneItem, LaneLayer, LineItem, Paint, StopItem};
use crate::{Id, LaneletMap};

/// What the importer did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Import {
    /// Lanes written.
    pub lanes: usize,
    /// Lines written.
    pub lines: usize,
    /// Stop lines written.
    pub stops: usize,
    /// Two-way roads' middles drawn twice, made one line (`opposite` lanes).
    pub middles: usize,
    /// Lanes made `reversed` for that.
    pub reversed: usize,
    /// Stop lines standing before their lane (a lane too short to reach its line, on a
    /// short road), given to the lane leading in that they lie across.
    pub stops_moved: usize,
}

/// A line's points to the centimetre, as a key.
fn key(points: &[[f64; 2]]) -> Vec<(i64, i64)> {
    points
        .iter()
        .map(|p| ((p[0] * 100.0).round() as i64, (p[1] * 100.0).round() as i64))
        .collect()
}

fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

impl LaneLayer {
    /// The lane layer of a Lanelet2 map (the table above), and what was done.
    #[must_use]
    pub fn import(map: &LaneletMap) -> (Self, Import) {
        let mut layer = Self::default();
        let mut line_ids: BTreeSet<Id> = BTreeSet::new();
        let mut stops: BTreeMap<Id, StopItem> = BTreeMap::new();
        for l in map.lanelets() {
            line_ids.insert(l.left);
            line_ids.insert(l.right);
            let (mut left_lane, mut right_lane) = (None, None);
            for &b in map.beside(l.id) {
                if let Some(other) = map.lanelet(b) {
                    if other.right == l.left {
                        left_lane = Some(b);
                    } else if other.left == l.right {
                        right_lane = Some(b);
                    }
                }
            }
            let mut stop = None;
            for (_, rule, _) in map.stops_on(&[l.id]) {
                if let Some(r) = map.rule(rule) {
                    for &line in &r.stop_lines {
                        let Some(bar) = map.line(line) else {
                            continue;
                        };
                        stop.get_or_insert(line);
                        stops
                            .entry(line)
                            .or_insert_with(|| StopItem {
                                id: line,
                                lanes: Vec::new(),
                                points: bar
                                    .points
                                    .iter()
                                    .map(|p| [round(p.x), round(p.y)])
                                    .collect(),
                            })
                            .lanes
                            .push(l.id);
                    }
                }
            }
            let next = map.following(l.id).to_vec();
            layer.lanes.push(LaneItem {
                id: l.id,
                left: l.left,
                right: l.right,
                dead_end: next.is_empty(),
                next,
                left_lane,
                right_lane,
                speed: l.speed_limit.map(round),
                stop,
                road: l.road.clone(),
                kind: l.kind.clone(),
                ..LaneItem::default()
            });
        }
        for id in line_ids {
            if let Some(line) = map.line(id) {
                layer.lines.push(LineItem {
                    id,
                    paint: Paint::of(&line.kind),
                    points: line
                        .points
                        .iter()
                        .map(|p| [round(p.x), round(p.y)])
                        .collect(),
                });
            }
        }
        layer.stops = stops.into_values().collect();
        let stops_moved = layer.stops_onto_lanes_in(map);
        let (middles, reversed) = layer.join_middles();
        layer.sort();
        let report = Import {
            lanes: layer.lanes.len(),
            lines: layer.lines.len(),
            stops: layer.stops.len(),
            middles,
            reversed,
            stops_moved,
        };
        (layer, report)
    }

    /// A stop line neither on its lane's end nor across the lane (it stands before the
    /// lane's start: the lane too short to reach it) goes to the lane leading in that it
    /// lies across, the bar where it is. Returns how many moved.
    fn stops_onto_lanes_in(&mut self, map: &LaneletMap) -> usize {
        let centre = |id: Id| -> Vec<[f64; 2]> {
            map.lanelet(id)
                .map(|l| l.centre.iter().map(|p| [p.x, p.y]).collect())
                .unwrap_or_default()
        };
        let mut moves: Vec<(usize, Id, Id)> = Vec::new();
        for (k, stop) in self.stops.iter().enumerate() {
            for &lane in &stop.lanes {
                let line = centre(lane);
                let Some(end) = line.last() else {
                    continue;
                };
                let bar: Vec<crate::Point> = stop
                    .points
                    .iter()
                    .map(|p| crate::Point::new(p[0], p[1]))
                    .collect();
                let at_end = crate::distance_to_line(crate::Point::new(end[0], end[1]), &bar)
                    <= crate::validate::MEET;
                if at_end || crate::validate::lines_cross(&stop.points, &line) {
                    continue;
                }
                let before = self
                    .lanes
                    .iter()
                    .filter(|l| l.next.contains(&lane))
                    .find(|l| crate::validate::lines_cross(&stop.points, &centre(l.id)));
                if let Some(before) = before {
                    moves.push((k, lane, before.id));
                }
            }
        }
        for &(k, from, to) in &moves {
            for id in &mut self.stops[k].lanes {
                if *id == from {
                    *id = to;
                }
            }
            let stop = self.stops[k].id;
            for l in &mut self.lanes {
                if l.id == from && l.stop == Some(stop) {
                    l.stop = None;
                }
                if l.id == to {
                    l.stop = Some(stop);
                }
            }
        }
        moves.len()
    }

    /// Two-way roads' middles drawn twice (one line a way, the same points the other way
    /// round): made one line, the second way's lanes `reversed` with their own lines turned
    /// round, and the two lanes `opposite`. Lanes are grouped by the lines they share (a
    /// road's one way); a group is turned once at most, and never one already kept.
    /// Returns (middles joined, lanes reversed).
    pub(crate) fn join_middles(&mut self) -> (usize, usize) {
        let by_key: HashMap<Vec<(i64, i64)>, Id> =
            self.lines.iter().map(|l| (key(&l.points), l.id)).collect();
        let mut pairs: Vec<(Id, Id)> = Vec::new();
        for l in &self.lines {
            let mut back = l.points.clone();
            back.reverse();
            if let Some(&other) = by_key.get(&key(&back)) {
                if l.id < other && l.points.len() >= 2 {
                    pairs.push((l.id, other));
                }
            }
        }
        // Groups: lanes joined by a shared line.
        let mut users: BTreeMap<Id, Vec<usize>> = BTreeMap::new();
        for (i, lane) in self.lanes.iter().enumerate() {
            users.entry(lane.left).or_default().push(i);
            users.entry(lane.right).or_default().push(i);
        }
        let mut group = vec![usize::MAX; self.lanes.len()];
        let mut groups: Vec<Vec<usize>> = Vec::new();
        for start in 0..self.lanes.len() {
            if group[start] != usize::MAX {
                continue;
            }
            let g = groups.len();
            let mut todo = vec![start];
            let mut members = Vec::new();
            group[start] = g;
            while let Some(i) = todo.pop() {
                members.push(i);
                for line in [self.lanes[i].left, self.lanes[i].right] {
                    for &j in users.get(&line).map_or(&[][..], Vec::as_slice) {
                        if group[j] == usize::MAX {
                            group[j] = g;
                            todo.push(j);
                        }
                    }
                }
            }
            groups.push(members);
        }
        let mut settled = vec![false; groups.len()];
        let (mut middles, mut reversed) = (0, 0);
        let mut turn: BTreeSet<Id> = BTreeSet::new();
        let mut drop: BTreeMap<Id, Id> = BTreeMap::new();
        for (kept, gone) in pairs {
            let (Some(a), Some(b)) = (users.get(&kept), users.get(&gone)) else {
                continue;
            };
            let (Some(&ia), Some(&ib)) = (a.first(), b.first()) else {
                continue;
            };
            let (ga, gb) = (group[ia], group[ib]);
            if ga == gb || settled[gb] {
                continue;
            }
            settled[ga] = true;
            settled[gb] = true;
            for &i in &groups[gb] {
                self.lanes[i].reversed = true;
                reversed += 1;
                turn.insert(self.lanes[i].left);
                turn.insert(self.lanes[i].right);
            }
            drop.insert(gone, kept);
            for &i in a {
                for &j in b {
                    self.lanes[i].opposite = Some(self.lanes[j].id);
                    self.lanes[j].opposite = Some(self.lanes[i].id);
                }
            }
            middles += 1;
        }
        for line in &mut self.lines {
            if turn.contains(&line.id) {
                line.points.reverse();
            }
        }
        self.lines.retain(|l| !drop.contains_key(&l.id));
        for lane in &mut self.lanes {
            for side in [&mut lane.left, &mut lane.right] {
                if let Some(&kept) = drop.get(side) {
                    *side = kept;
                }
            }
        }
        (middles, reversed)
    }
}
