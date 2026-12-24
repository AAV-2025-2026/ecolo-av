//! Directions on the campus: a road graph from its OpenStreetMap file, routes on it, and
//! its named places. `campus_graph.py`'s rules, rule for rule.
//!
//! 1. Read: every `highway=*` way of a kind the site file lets the car use, not in a
//!    tunnel, not `access=no`. One-way roads are kept one way.
//! 2. Snap: the start and the destination go to the nearest point on any road (the foot
//!    of a perpendicular), within `max_snap` metres.
//! 3. Search: Dijkstra over the corners, with the two snapped points as extra corners.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::path::Path;

use serde_json::Value;

use crate::geo::{self, LatLon};
use crate::osrm::StreetRoute;
use crate::{py_repr, RouteError};

/// The road kinds `tools/campus_world.py` draws as free (its ROAD_WIDTHS).
pub const DRAWN_ROADS: [&str; 10] = [
    "trunk",
    "trunk_link",
    "primary",
    "primary_link",
    "secondary",
    "secondary_link",
    "tertiary",
    "unclassified",
    "residential",
    "service",
];
/// m: further than this from any road, no route.
pub const MAX_SNAP: f64 = 60.0;
const CLOSED: [&str; 2] = ["no", "private_no"];

/// An element's tags.
pub type Tags = HashMap<String, String>;

/// What the routes need from an .osm file.
#[derive(Debug, Clone, Default)]
pub struct Osm {
    /// Node id to (lat, lon).
    pub nodes: HashMap<String, LatLon>,
    /// The ways, in the file's order: tags and node ids.
    pub ways: Vec<(String, Tags, Vec<String>)>,
    /// The relations: tags and their outer ways' ids.
    pub relations: Vec<(Tags, Vec<String>)>,
}

fn tags(element: roxmltree::Node<'_, '_>) -> Tags {
    element
        .descendants()
        .filter(|t| t.has_tag_name("tag"))
        .filter_map(|t| Some((t.attribute("k")?.to_owned(), t.attribute("v")?.to_owned())))
        .collect()
}

/// Reads an .osm file's text.
///
/// # Errors
///
/// [`RouteError`] when it isn't XML, or a node's lat or lon isn't a number.
pub fn read_osm(text: &str) -> Result<Osm, RouteError> {
    let doc = roxmltree::Document::parse(text)
        .map_err(|e| RouteError(format!("not an .osm file: {e}")))?;
    let mut osm = Osm::default();
    for n in doc.descendants() {
        if n.has_tag_name("node") {
            let number = |key| {
                n.attribute(key)
                    .and_then(|v| v.trim().parse::<f64>().ok())
                    .ok_or_else(|| RouteError(format!("a node's {key} is not a number")))
            };
            let id = n.attribute("id").unwrap_or_default().to_owned();
            osm.nodes.insert(id, (number("lat")?, number("lon")?));
        } else if n.has_tag_name("way") {
            let id = n.attribute("id").unwrap_or_default().to_owned();
            let refs = n
                .descendants()
                .filter(|c| c.has_tag_name("nd"))
                .filter_map(|c| c.attribute("ref").map(str::to_owned))
                .collect();
            // A repeated id replaces the earlier way, in its place (as a dict does).
            let way = (id.clone(), tags(n), refs);
            match osm.ways.iter_mut().find(|w| w.0 == id) {
                Some(w) => *w = way,
                None => osm.ways.push(way),
            }
        } else if n.has_tag_name("relation") {
            let outer = n
                .descendants()
                .filter(|m| {
                    m.has_tag_name("member")
                        && m.attribute("type") == Some("way")
                        && m.attribute("role") == Some("outer")
                })
                .filter_map(|m| m.attribute("ref").map(str::to_owned))
                .collect();
            osm.relations.push((tags(n), outer));
        }
    }
    Ok(osm)
}

fn tag<'a>(tags: &'a Tags, key: &str) -> Option<&'a str> {
    tags.get(key).map(String::as_str)
}

/// True for a road under the ground or indoors: never the car's.
#[must_use]
pub fn underground(tags: &Tags) -> bool {
    let layer = tag(tags, "layer").map_or(0, |l| l.trim().parse::<i64>().unwrap_or(0));
    layer < 0
        || tag(tags, "tunnel").is_some_and(|t| t != "no")
        || tag(tags, "indoor") == Some("yes")
        || tag(tags, "location") == Some("underground")
}

/// True for a way the car may drive: a road kind in `roads`, open to cars.
#[must_use]
pub fn drivable(tags: &Tags, roads: &[String]) -> bool {
    let closed = |key| tag(tags, key).is_some_and(|v| CLOSED.contains(&v));
    tag(tags, "highway").is_some_and(|h| roads.iter().any(|r| r == h))
        && !underground(tags)
        && !closed("access")
        && !closed("motor_vehicle")
        && tag(tags, "area") != Some("yes")
}

/// Which way a road may be driven.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OneWay {
    /// Along the way's nodes only.
    Along,
    /// Against them only.
    Against,
    /// Both ways.
    Both,
}

/// The way's `oneway` tag.
#[must_use]
pub fn one_way(tags: &Tags) -> OneWay {
    match tag(tags, "oneway").unwrap_or("no") {
        "yes" | "true" | "1" => OneWay::Along,
        "-1" => OneWay::Against,
        _ => OneWay::Both,
    }
}

/// A named building or parking lot.
#[derive(Debug, Clone, PartialEq)]
pub struct Place {
    /// Its name.
    pub name: String,
    /// Its middle, degrees.
    pub lat: f64,
    /// Its middle, degrees.
    pub lon: f64,
    /// `building` or `parking`.
    pub kind: String,
    /// Where the car pulls up, if the site file says.
    pub stop: Option<LatLon>,
}

impl Place {
    /// Where a route to it ends: its stop, else its middle (snapped to a road).
    #[must_use]
    pub fn target(&self) -> LatLon {
        self.stop.unwrap_or((self.lat, self.lon))
    }
}

/// Places by name, in the order they were added; a name added again replaces the first
/// in its place (as the Python's dict).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Places(Vec<Place>);

impl Places {
    fn get(&self, name: &str) -> Option<&Place> {
        self.0.iter().find(|p| p.name == name)
    }

    /// Adds or replaces a place.
    pub fn insert(&mut self, place: Place) {
        match self.0.iter_mut().find(|p| p.name == place.name) {
            Some(p) => *p = place,
            None => self.0.push(place),
        }
    }

    /// Adds a place unless one has its name (the Python's setdefault).
    fn insert_new(&mut self, place: Place) {
        if self.get(&place.name).is_none() {
            self.0.push(place);
        }
    }

    /// The places, in order.
    pub fn iter(&self) -> impl Iterator<Item = &Place> {
        self.0.iter()
    }

    /// How many.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// True with none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// The place a person means: exact (any case) first, then the only name that starts
    /// with the text, then the only one that holds it.
    ///
    /// # Errors
    ///
    /// [`RouteError`] saying what's close, or that nothing is.
    pub fn find(&self, text: &str) -> Result<&Place, RouteError> {
        let wanted = text
            .split_whitespace()
            .collect::<Vec<_>>()
            .join(" ")
            .to_lowercase();
        if wanted.is_empty() {
            return Err(RouteError("no place named".into()));
        }
        let mut by_key: Vec<(String, &Place)> = Vec::new();
        for p in &self.0 {
            let key = p.name.to_lowercase();
            match by_key.iter_mut().find(|(k, _)| *k == key) {
                Some(entry) => entry.1 = p,
                None => by_key.push((key, p)),
            }
        }
        if let Some((_, p)) = by_key.iter().find(|(k, _)| *k == wanted) {
            return Ok(p);
        }
        let tests: [fn(&str, &str) -> bool; 2] = [|k, w| k.starts_with(w), |k, w| k.contains(w)];
        for test in tests {
            let mut found: Vec<&(String, &Place)> =
                by_key.iter().filter(|(k, _)| test(k, &wanted)).collect();
            found.sort_by(|a, b| a.0.cmp(&b.0));
            match found.as_slice() {
                [] => {}
                [(_, p)] => return Ok(p),
                many => {
                    let names: Vec<&str> =
                        many.iter().take(5).map(|(_, p)| p.name.as_str()).collect();
                    return Err(RouteError(format!(
                        "{} could be {}: say which",
                        py_repr(text),
                        names.join(", ")
                    )));
                }
            }
        }
        Err(RouteError(format!(
            "no place called {} (pixi run campus-route --list)",
            py_repr(text)
        )))
    }
}

fn mean(points: &[LatLon]) -> LatLon {
    let n = points.len() as f64;
    let (lat, lon) = points
        .iter()
        .fold((0.0, 0.0), |(a, b), p| (a + p.0, b + p.1));
    (lat / n, lon / n)
}

fn add_place(out: &mut Places, tags: &Tags, points: &[LatLon]) {
    if points.is_empty() || underground(tags) {
        return;
    }
    let kind = if tag(tags, "building").unwrap_or("no") != "no" {
        "building"
    } else if tag(tags, "amenity") == Some("parking") {
        "parking"
    } else {
        return;
    };
    let name = tag(tags, "name")
        .filter(|n| !n.is_empty())
        .or_else(|| tag(tags, "ref"))
        .unwrap_or_default();
    if name.is_empty() || name.chars().all(|c| c.is_numeric()) {
        return;
    }
    let closed = points.len() > 1 && points[0] == points[points.len() - 1];
    let (lat, lon) = mean(if closed {
        &points[..points.len() - 1]
    } else {
        points
    });
    out.insert_new(Place {
        name: name.to_owned(),
        lat,
        lon,
        kind: kind.to_owned(),
        stop: None,
    });
}

/// Every named building and parking lot, at the middle of its corners. A lot is named by
/// its `name`, else its `ref` ("P4"). Underground ones are left out.
#[must_use]
pub fn places_from_osm(osm: &Osm) -> Places {
    let points_of = |refs: &[String]| -> Vec<LatLon> {
        refs.iter()
            .filter_map(|r| osm.nodes.get(r))
            .copied()
            .collect()
    };
    let mut out = Places::default();
    for (_, tags, refs) in &osm.ways {
        add_place(&mut out, tags, &points_of(refs));
    }
    for (tags, outer) in &osm.relations {
        let points: Vec<LatLon> = outer
            .iter()
            .filter_map(|r| osm.ways.iter().find(|w| w.0 == *r))
            .flat_map(|w| points_of(&w.2))
            .collect();
        add_place(&mut out, tags, &points);
    }
    out
}

/// Where a point lands on the graph: on the segment a-b, a share `t` of the way along.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Snap {
    /// Corner index.
    pub a: usize,
    /// Corner index.
    pub b: usize,
    /// 0 at a, 1 at b.
    pub t: f64,
    /// Degrees.
    pub lat: f64,
    /// Degrees.
    pub lon: f64,
    /// m from the point asked.
    pub off: f64,
}

/// The roads the car may use, as corners and one-way edges.
#[derive(Debug, Clone, Default)]
pub struct CampusGraph {
    points: Vec<LatLon>,
    /// From each corner: (corner, metres), in the order they were added.
    edges: Vec<Vec<(usize, f64)>>,
    /// Each road piece once, for snapping.
    segments: Vec<(usize, usize)>,
    origin: LatLon,
    xy: Vec<(f64, f64)>,
}

/// A corner in the search: the two snapped ends, or a graph corner.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Corner {
    Start,
    End,
    At(usize),
}

/// A queue entry: cost, then the order pushed (the Python's heap tuple).
#[derive(Debug, Clone, Copy)]
struct Entry {
    cost: f64,
    count: u64,
    here: Corner,
}

impl PartialEq for Entry {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}
impl Eq for Entry {}
impl PartialOrd for Entry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Entry {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reversed: BinaryHeap pops the largest; the cheapest, first pushed, comes first.
        other
            .cost
            .total_cmp(&self.cost)
            .then(other.count.cmp(&self.count))
    }
}

/// A corner and the metres to it.
type Step = (usize, f64);

impl CampusGraph {
    /// The graph from its corners and one-way edges (corner indices).
    #[must_use]
    pub fn new(points: Vec<LatLon>, edges: &[(usize, usize)]) -> Self {
        let mut adjacency = vec![Vec::new(); points.len()];
        let mut segments = Vec::new();
        let mut seen = HashSet::new();
        for &(i, j) in edges {
            let length = geo::distance(points[i], points[j]);
            let out: &mut Vec<(usize, f64)> = &mut adjacency[i];
            match out.iter_mut().find(|(k, _)| *k == j) {
                Some(e) => e.1 = length,
                None => out.push((j, length)),
            }
            if !seen.contains(&(j, i)) {
                segments.push((i, j));
            }
            seen.insert((i, j));
        }
        let origin = points.first().copied().unwrap_or((0.0, 0.0));
        let xy = points.iter().map(|&p| geo::east_north(origin, p)).collect();
        Self {
            points,
            edges: adjacency,
            segments,
            origin,
            xy,
        }
    }

    /// The graph of an .osm file's roads of the kinds in `roads`; `oneway` false drives
    /// one-way roads both ways.
    #[must_use]
    pub fn from_osm(osm: &Osm, roads: &[String], oneway: bool) -> Self {
        let mut index: HashMap<&str, usize> = HashMap::new();
        let mut points = Vec::new();
        let mut edges = Vec::new();
        for (_, tags, refs) in &osm.ways {
            if !drivable(tags, roads) {
                continue;
            }
            let direction = if oneway { one_way(tags) } else { OneWay::Both };
            let mut corners = Vec::new();
            for (r, &p) in refs
                .iter()
                .filter_map(|r| Some((r.as_str(), osm.nodes.get(r)?)))
            {
                let i = *index.entry(r).or_insert_with(|| {
                    points.push(p);
                    points.len() - 1
                });
                corners.push(i);
            }
            for pair in corners.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                if a == b {
                    continue;
                }
                if direction != OneWay::Against {
                    edges.push((a, b));
                }
                if direction != OneWay::Along {
                    edges.push((b, a));
                }
            }
        }
        Self::new(points, &edges)
    }

    /// How many corners.
    #[must_use]
    pub fn len(&self) -> usize {
        self.points.len()
    }

    /// True with no corners.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    fn edge(&self, from: usize, to: usize) -> Option<f64> {
        self.edges[from].iter().find(|(k, _)| *k == to).map(|e| e.1)
    }

    /// The nearest point on any road to `point`.
    ///
    /// # Errors
    ///
    /// [`RouteError`] with no roads, or none within `max_snap` metres.
    pub fn snap(&self, point: LatLon, max_snap: f64) -> Result<Snap, RouteError> {
        let p = geo::east_north(self.origin, point);
        let mut best: Option<(f64, usize, usize, f64)> = None;
        for &(a, b) in &self.segments {
            let ((ax, ay), (bx, by)) = (self.xy[a], self.xy[b]);
            let (dx, dy) = (bx - ax, by - ay);
            let length2 = dx * dx + dy * dy;
            let t = if length2 == 0.0 {
                0.0
            } else {
                (((p.0 - ax) * dx + (p.1 - ay) * dy) / length2).clamp(0.0, 1.0)
            };
            let off = (p.0 - ax - t * dx).hypot(p.1 - ay - t * dy);
            if best.is_none_or(|b| off < b.0) {
                best = Some((off, a, b, t));
            }
        }
        let Some((off, a, b, t)) = best else {
            return Err(RouteError("the campus graph has no roads".into()));
        };
        if off > max_snap {
            return Err(RouteError(format!(
                "{off:.0} m from the nearest road the car may use (more than {max_snap:.0} m)"
            )));
        }
        let ((la, oa), (lb, ob)) = (self.points[a], self.points[b]);
        Ok(Snap {
            a,
            b,
            t,
            lat: la + (lb - la) * t,
            lon: oa + (ob - oa) * t,
            off,
        })
    }

    /// The corners a snapped point leaves to, and arrives from, with metres.
    fn ends(&self, s: &Snap) -> (Vec<Step>, Vec<Step>) {
        let (ab, ba) = (self.edge(s.a, s.b), self.edge(s.b, s.a));
        let length = ab.or(ba).unwrap_or(0.0);
        let (mut leave, mut arrive) = (Vec::new(), Vec::new());
        if ab.is_some() {
            leave.push((s.b, (1.0 - s.t) * length));
            arrive.push((s.a, s.t * length));
        }
        if ba.is_some() {
            leave.push((s.a, s.t * length));
            arrive.push((s.b, (1.0 - s.t) * length));
        }
        (leave, arrive)
    }

    /// Metres from s to e on their one road piece, if its direction allows.
    fn along(&self, s: &Snap, e: &Snap) -> Option<f64> {
        let length = self.edge(s.a, s.b).or_else(|| self.edge(s.b, s.a))?;
        if e.t >= s.t && self.edge(s.a, s.b).is_some() {
            return Some((e.t - s.t) * length);
        }
        if e.t <= s.t && self.edge(s.b, s.a).is_some() {
            return Some((s.t - e.t) * length);
        }
        None
    }

    /// The shortest drive from `start` to `end`; its duration is length / `speed` (m/s).
    ///
    /// # Errors
    ///
    /// [`RouteError`] if either end is far from a road, or no road joins them.
    pub fn route(
        &self,
        start: LatLon,
        end: LatLon,
        speed: f64,
        max_snap: f64,
    ) -> Result<StreetRoute, RouteError> {
        let (s, e) = (self.snap(start, max_snap)?, self.snap(end, max_snap)?);
        let (leave, _) = self.ends(&s);
        let (_, arrive) = self.ends(&e);
        let mut best: HashMap<Corner, f64> = HashMap::from([(Corner::Start, 0.0)]);
        let mut before: HashMap<Corner, Corner> = HashMap::new();
        let mut queue = BinaryHeap::from([Entry {
            cost: 0.0,
            count: 0,
            here: Corner::Start,
        }]);
        let mut count = 1u64;
        if (s.a, s.b) == (e.a, e.b) {
            if let Some(along) = self.along(&s, &e) {
                best.insert(Corner::End, along);
                before.insert(Corner::End, Corner::Start);
                queue.push(Entry {
                    cost: along,
                    count,
                    here: Corner::End,
                });
            }
        }
        while let Some(Entry { cost, here, .. }) = queue.pop() {
            if here == Corner::End {
                break;
            }
            if cost > best.get(&here).copied().unwrap_or(f64::INFINITY) {
                continue;
            }
            let mut nexts: Vec<(Corner, f64)> = match here {
                Corner::Start => leave.iter().map(|&(c, m)| (Corner::At(c), m)).collect(),
                Corner::At(i) => self.edges[i]
                    .iter()
                    .map(|&(c, m)| (Corner::At(c), m))
                    .collect(),
                Corner::End => Vec::new(),
            };
            if let Corner::At(i) = here {
                if let Some(&(_, m)) = arrive.iter().find(|(c, _)| *c == i) {
                    nexts.push((Corner::End, m));
                }
            }
            for (there, length) in nexts {
                let total = cost + length;
                if total < best.get(&there).copied().unwrap_or(f64::INFINITY) {
                    best.insert(there, total);
                    before.insert(there, here);
                    count += 1;
                    queue.push(Entry {
                        cost: total,
                        count,
                        here: there,
                    });
                }
            }
        }
        let Some(&length) = best.get(&Corner::End) else {
            return Err(RouteError(
                "no road the car may use joins these two places".into(),
            ));
        };
        let mut corners = Vec::new();
        let mut here = Corner::End;
        while here != Corner::Start {
            let Some(&prev) = before.get(&here) else {
                return Err(RouteError("the search lost its way back".into()));
            };
            here = prev;
            if let Corner::At(i) = here {
                corners.push(i);
            }
        }
        corners.reverse();
        let mut points = vec![(s.lat, s.lon)];
        points.extend(corners.iter().map(|&i| self.points[i]));
        points.push((e.lat, e.lon));
        points.dedup();
        if points.len() < 2 {
            points = vec![points[0], points[0]];
        }
        Ok(StreetRoute {
            points,
            length,
            duration: length / speed.max(1e-3),
        })
    }

    /// How many separate road networks there are (1: all joined).
    #[must_use]
    pub fn parts(&self) -> usize {
        let mut neighbours: Vec<HashSet<usize>> = self
            .edges
            .iter()
            .map(|js| js.iter().map(|e| e.0).collect())
            .collect();
        for (i, js) in self.edges.iter().enumerate() {
            for &(j, _) in js {
                neighbours[j].insert(i);
            }
        }
        let mut seen = vec![false; self.points.len()];
        let mut count = 0;
        for i in 0..self.points.len() {
            if seen[i] {
                continue;
            }
            count += 1;
            let mut stack = vec![i];
            while let Some(k) = stack.pop() {
                if !std::mem::replace(&mut seen[k], true) {
                    stack.extend(neighbours[k].iter().filter(|&&n| !seen[n]));
                }
            }
        }
        count
    }
}

/// The site file's parts that directions use (`config/campus_site.yaml`).
#[derive(Debug, Clone, PartialEq)]
pub struct Site {
    /// Must be navsat.yaml's.
    pub datum: LatLon,
    /// The .osm file, from the repo's root.
    pub osm: String,
    /// Highway kinds the car may use.
    pub roads: Vec<String>,
    /// One-way roads driven one way.
    pub oneway: bool,
    /// m.
    pub max_snap: f64,
    /// The site's own places.
    pub places: Places,
    /// OpenStreetMap's name to the site file's, for the same place.
    pub aliases: HashMap<String, String>,
}

/// Reads a site file's text.
///
/// # Errors
///
/// [`RouteError`] if a part is missing or wrong.
pub fn read_site(text: &str, path: &str) -> Result<Site, RouteError> {
    let bad = |why: &str| RouteError(format!("{path}: not a site file ({why})"));
    let data: Value = serde_saphyr::from_str(text).map_err(|e| bad(&e.to_string()))?;
    let number = |v: Option<&Value>, what: &str| {
        v.and_then(|v| v.as_f64().or_else(|| v.as_str()?.trim().parse().ok()))
            .ok_or_else(|| bad(what))
    };
    let pair = |v: &Value, what: &str| -> Result<LatLon, RouteError> {
        Ok((number(v.get(0), what)?, number(v.get(1), what)?))
    };
    let mut places = Places::default();
    let mut aliases = HashMap::new();
    for entry in data
        .get("places")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let name = entry
            .get("name")
            .and_then(Value::as_str)
            .ok_or_else(|| bad("a place with no name"))?;
        let stop = match entry.get("stop") {
            Some(s) if !s.is_null() => Some(pair(s, "stop")?),
            _ => None,
        };
        places.insert(Place {
            name: name.to_owned(),
            lat: number(entry.get("lat"), "lat")?,
            lon: number(entry.get("lon"), "lon")?,
            kind: entry
                .get("kind")
                .and_then(Value::as_str)
                .unwrap_or("building")
                .to_owned(),
            stop,
        });
        if let Some(osm) = entry
            .get("osm")
            .and_then(Value::as_str)
            .filter(|o| !o.is_empty())
        {
            aliases.insert(osm.to_owned(), name.to_owned());
        }
    }
    let roads = match data.get("roads").and_then(Value::as_array) {
        Some(r) if !r.is_empty() => r
            .iter()
            .map(|v| v.as_str().map(str::to_owned).ok_or_else(|| bad("roads")))
            .collect::<Result<_, _>>()?,
        _ => DRAWN_ROADS.iter().map(|r| (*r).to_owned()).collect(),
    };
    Ok(Site {
        datum: pair(data.get("datum").ok_or_else(|| bad("datum"))?, "datum")?,
        osm: data
            .get("osm")
            .and_then(Value::as_str)
            .ok_or_else(|| bad("osm"))?
            .to_owned(),
        roads,
        oneway: data.get("oneway").and_then(Value::as_bool).unwrap_or(true),
        max_snap: match data.get("max_snap") {
            Some(v) => number(Some(v), "max_snap")?,
            None => MAX_SNAP,
        },
        places,
        aliases,
    })
}

/// The graph and the places: everything directions need, from a site file and its .osm.
#[derive(Debug, Clone)]
pub struct Campus {
    /// The site file.
    pub site: Site,
    /// The roads.
    pub graph: CampusGraph,
    /// OpenStreetMap's places (less the aliases), then the site file's.
    pub places: Places,
}

impl Campus {
    /// Reads `site_path`; its .osm path starts at `root`.
    ///
    /// # Errors
    ///
    /// [`RouteError`] when a file is missing or wrong.
    pub fn load(site_path: &Path, root: &Path) -> Result<Self, RouteError> {
        let text = std::fs::read_to_string(site_path)
            .map_err(|e| RouteError(format!("{}: {e}", site_path.display())))?;
        let site = read_site(&text, &site_path.display().to_string())?;
        let osm_path = root.join(&site.osm);
        let Ok(osm_text) = std::fs::read_to_string(&osm_path) else {
            return Err(RouteError(format!(
                "no {}: make it with pixi run campus",
                site.osm
            )));
        };
        let osm = read_osm(&osm_text)?;
        Ok(Self::from_parts(site, &osm))
    }

    /// The campus from a site and its map, already read.
    #[must_use]
    pub fn from_parts(site: Site, osm: &Osm) -> Self {
        let graph = CampusGraph::from_osm(osm, &site.roads, site.oneway);
        let mut places = Places::default();
        for p in places_from_osm(osm).iter() {
            if !site.aliases.contains_key(&p.name) {
                places.insert(p.clone());
            }
        }
        for p in site.places.iter() {
            places.insert(p.clone());
        }
        Self {
            site,
            graph,
            places,
        }
    }

    /// The place a person means ([`Places::find`]).
    ///
    /// # Errors
    ///
    /// [`RouteError`] saying what's close, or that nothing is.
    pub fn find(&self, text: &str) -> Result<&Place, RouteError> {
        self.places.find(text)
    }

    /// The route from `start` to `end`, with the site's snap.
    ///
    /// # Errors
    ///
    /// [`RouteError`] from [`CampusGraph::route`].
    pub fn route(&self, start: LatLon, end: LatLon, speed: f64) -> Result<StreetRoute, RouteError> {
        self.graph.route(start, end, speed, self.site.max_snap)
    }
}
