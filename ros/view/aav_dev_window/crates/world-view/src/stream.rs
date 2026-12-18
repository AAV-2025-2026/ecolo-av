//! The chunk streamer (the screens in the browser, step 3; section 9 of
//! `docs/designs/2026-12-05_screens-in-the-browser.md`): which chunk files the browser
//! fetches, in what order, which it cancels and which it lets go. No Bevy, no files, no
//! clock: the model ([`crate::view::ViewModel`]) asks [`rings`] what is wanted and
//! [`Streamer::step`] what to do about it, each frame.
//!
//! ```text
//!   the focus (camera) ─┐
//!   the car, its route ─┼─▶ rings ─▶ [Want] nearest first ─▶ Streamer::step ─▶ start / cancel / drop
//!   the map's layers ───┘                                       ▲
//!                                     arrived(key, bytes) ───────┘
//! ```
//!
//! | Ring round the focus | Layers |
//! |---|---|
//! | the car's own: 3 × 3 chunks and its route [`CAR_AHEAD`] m ahead (`map_chunks::wanted`) | fine costmap; NDT only while its key is on; everything in the next row |
//! | to [`NEAR_REACH`] m; [`FAR_REACH`] m when the camera is above [`HIGH_CAMERA`] m | coarse costmap, lanes, stops, objects, scene |
//!
//! * **Order:** nearest first (by the chunk's square, from the focus or the car, whichever
//!   is nearer); at most `max_in_flight` requests at once (6 on HTTP/1.1, 16 on HTTP/2).
//! * **Cancel:** a request whose chunk has left every ring. A focus jump cancels the old
//!   focus's and starts again from the new one, nearest first.
//! * **Cap:** at most [`CACHE_BYTES`] of chunk data held, the farthest dropped first; what
//!   would go over the cap isn't asked for (so nothing is fetched to be dropped).

use std::collections::{BTreeMap, BTreeSet};

use map_chunks::{ChunkKey, Detail, Grid, Point};

/// The focus ring's reach, m (the views' `CHUNK_REACH`).
pub const NEAR_REACH: f64 = 200.0;
/// Its reach with the camera high up, m.
pub const FAR_REACH: f64 = 400.0;
/// Above this the camera sees the far ring, m.
pub const HIGH_CAMERA: f64 = 100.0;
/// How far along its route the car's own chunks reach, m (`CHUNKS_AHEAD`).
pub const CAR_AHEAD: f64 = 100.0;
/// The chunk data held at most, bytes.
pub const CACHE_BYTES: usize = 64 * 1024 * 1024;
/// Requests at once over HTTP/1.1 (the browser's own limit a host).
pub const IN_FLIGHT_HTTP1: usize = 6;
/// Requests at once over HTTP/2 (one connection, many streams).
pub const IN_FLIGHT_HTTP2: usize = 16;

/// A layer of a RavenTiles folder, as the browser fetches it: the same folder names as
/// `map-tiles`' own `Layer` (a name it doesn't know is skipped, R3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Layer {
    /// The costmap, 0.25 m cells (`.pgm`).
    Fine,
    /// The costmap, 1 m cells (`.pgm`).
    Coarse,
    /// NDT's points (`.pcd`).
    Ndt,
    /// The stop lines (`.yaml`).
    Stops,
    /// The static objects (`.yaml`): the map's buildings.
    Objects,
    /// The world's meshes (`.bin`, `map_chunks::scene`).
    Scene,
    /// The static 1 m cells (`.bin`, `tools/map_cells.py`): NDT's cubes, the signs.
    Cells,
    /// The street lamps (`.yaml`, `tools/campus_world.py`): drawn by the world view.
    Lamps,
    /// The lane layer (`.yaml`, lanelet-map's; the lane layer plan): the lane lines drawn.
    /// (Lanelet2's `lanes/` went on 18 Dec, the plan's step 10: a map's `lanes` is skipped.)
    Lanemap,
}

impl Layer {
    /// Every layer.
    pub const ALL: [Self; 9] = [
        Self::Fine,
        Self::Coarse,
        Self::Ndt,
        Self::Stops,
        Self::Objects,
        Self::Scene,
        Self::Cells,
        Self::Lamps,
        Self::Lanemap,
    ];

    /// Its folder.
    #[must_use]
    pub fn dir(self) -> &'static str {
        match self {
            Self::Fine => "fine",
            Self::Coarse => "coarse",
            Self::Ndt => "ndt",
            Self::Stops => "stops",
            Self::Objects => "objects",
            Self::Scene => "scene",
            Self::Cells => "cells",
            Self::Lamps => "lamps",
            Self::Lanemap => "lanemap",
        }
    }

    /// Its files' extension.
    #[must_use]
    pub fn extension(self) -> &'static str {
        match self {
            Self::Fine | Self::Coarse => "pgm",
            Self::Ndt => "pcd",
            Self::Stops | Self::Objects | Self::Lamps | Self::Lanemap => "yaml",
            Self::Scene | Self::Cells => "bin",
        }
    }

    /// The layer a manifest names; `None` for one this doesn't know.
    #[must_use]
    pub fn named(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|l| l.dir() == name)
    }

    /// A first guess at one chunk's size, before any has come (measured 4 Dec on the
    /// campus; the scene's 5 Dec): what the cap counts until the real sizes are known.
    #[must_use]
    pub fn guess_bytes(self) -> usize {
        match self {
            Self::Fine => 67_000,
            Self::Coarse => 4_000,
            Self::Ndt => 200_000,
            Self::Stops => 1_000,
            Self::Objects => 8_000,
            Self::Scene => 200_000,
            Self::Cells => 7_000,
            Self::Lamps => 1_500,
            Self::Lanemap => 10_000,
        }
    }

    /// Which first, of two at the same distance: the small costmap, then what is drawn.
    fn rank(self) -> u8 {
        match self {
            Self::Coarse => 0,
            Self::Scene => 1,
            Self::Objects => 2,
            Self::Lanemap => 3,
            Self::Stops => 4,
            Self::Fine => 5,
            Self::Ndt => 6,
            Self::Cells => 7,
            Self::Lamps => 8,
        }
    }
}

/// One chunk file: a layer and a chunk.
pub type Key = (Layer, ChunkKey);

/// A chunk file's path under the map's folder: `chunks/<layer>/<i>_<j>.<ext>`.
#[must_use]
pub fn path((layer, key): Key) -> String {
    format!(
        "chunks/{}/{}_{}.{}",
        layer.dir(),
        key.i,
        key.j,
        layer.extension()
    )
}

/// A path back into its chunk file; `None` for any other path.
#[must_use]
pub fn parse_path(path: &str) -> Option<Key> {
    let rest = path.strip_prefix("chunks/")?;
    let (dir, file) = rest.split_once('/')?;
    let layer = Layer::named(dir)?;
    let stem = file.strip_suffix(&format!(".{}", layer.extension()))?;
    let (i, j) = stem.split_once('_')?;
    Some((layer, ChunkKey::new(i.parse().ok()?, j.parse().ok()?)))
}

/// Where the views look, and what the car needs.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Focus {
    /// The point on the ground the camera is over (m, map).
    pub at: [f64; 2],
    /// The camera's height (m): above [`HIGH_CAMERA`] the far ring.
    pub height: f64,
    /// The car, if one is heard (m, map).
    pub car: Option<[f64; 2]>,
    /// Its route ahead (the plan), m.
    pub route: Vec<[f64; 2]>,
    /// NDT's layer wanted (its key is on).
    pub ndt: bool,
}

/// One chunk file wanted, and how far it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Want {
    /// Which file.
    pub key: Key,
    /// m from the focus or the car (whichever is nearer) to the chunk's square.
    pub distance: f64,
}

/// The far layers: every ring has them.
const OUTER: [Layer; 7] = [
    Layer::Coarse,
    Layer::Lanemap,
    Layer::Stops,
    Layer::Objects,
    Layer::Scene,
    Layer::Cells,
    Layer::Lamps,
];

/// m from a point to a chunk's square (0 inside it).
fn to_square(grid: &Grid, key: ChunkKey, p: [f64; 2]) -> f64 {
    let c = grid.corner(key);
    let s = grid.size();
    let dx = p[0] - p[0].clamp(c.x, c.x + s);
    let dy = p[1] - p[1].clamp(c.y, c.y + s);
    dx.hypot(dy)
}

/// Every chunk file wanted now, of the layers in `layers` (the map's, and those the views
/// draw), nearest first; each once.
#[must_use]
pub fn rings(grid: &Grid, focus: &Focus, layers: &BTreeSet<Layer>) -> Vec<Want> {
    let mut found: BTreeMap<Key, f64> = BTreeMap::new();
    let distance = |key: ChunkKey| {
        let d = to_square(grid, key, focus.at);
        focus.car.map_or(d, |car| d.min(to_square(grid, key, car)))
    };
    let mut add = |layer: Layer, key: ChunkKey| {
        if layers.contains(&layer) {
            found.entry((layer, key)).or_insert_with(|| distance(key));
        }
    };
    // The car's own: what the car itself loads.
    if let Some(car) = focus.car {
        let route: Vec<Point> = focus.route.iter().map(|p| Point::new(p[0], p[1])).collect();
        let at = Point::new(car[0], car[1]);
        for (key, detail) in map_chunks::wanted(grid, at, &route, CAR_AHEAD) {
            if detail == Detail::Fine {
                add(Layer::Fine, key);
                if focus.ndt {
                    add(Layer::Ndt, key);
                }
            }
            OUTER.iter().for_each(|&l| add(l, key));
        }
    }
    // The focus's own: the browser's.
    let reach = if focus.height > HIGH_CAMERA {
        FAR_REACH
    } else {
        NEAR_REACH
    };
    let here = grid.key_at(Point::new(focus.at[0], focus.at[1]));
    let n = (reach / grid.size()).ceil() as i32;
    for di in -n..=n {
        for dj in -n..=n {
            let key = ChunkKey::new(here.i + di, here.j + dj);
            if to_square(grid, key, focus.at) <= reach {
                OUTER.iter().for_each(|&l| add(l, key));
            }
        }
    }
    let mut out: Vec<Want> = found
        .into_iter()
        .map(|(key, distance)| Want { key, distance })
        .collect();
    out.sort_by(|a, b| {
        a.distance
            .total_cmp(&b.distance)
            .then(a.key.0.rank().cmp(&b.key.0.rank()))
            .then(a.key.1.cmp(&b.key.1))
    });
    out
}

/// What to do now.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Step {
    /// Ask for these, in this order.
    pub start: Vec<Key>,
    /// Stop these requests: their chunks left every ring.
    pub cancel: Vec<Key>,
    /// Let these go (the farthest first): over the cap, or out of every ring.
    pub drop: Vec<Key>,
}

/// The counts so far, for the status line and the checks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Requests started.
    pub asked: u64,
    /// Answers kept (a file, or none there).
    pub arrived: u64,
    /// Requests cancelled.
    pub cancelled: u64,
    /// Chunks let go.
    pub dropped: u64,
    /// Bytes of the answers kept.
    pub bytes: u64,
}

/// The streamer's state: what is asked for, what is held, what isn't there.
#[derive(Clone, Debug)]
pub struct Streamer {
    /// The chunk data held at most, bytes.
    pub cap: usize,
    /// Requests at once at most.
    pub max_in_flight: usize,
    in_flight: BTreeSet<Key>,
    held: BTreeMap<Key, usize>,
    absent: BTreeSet<Key>,
    sizes: BTreeMap<Layer, (u64, u64)>,
    /// The counts so far.
    pub counts: Counts,
}

impl Default for Streamer {
    fn default() -> Self {
        Self::new(CACHE_BYTES, IN_FLIGHT_HTTP1)
    }
}

impl Streamer {
    /// Nothing asked for yet.
    #[must_use]
    pub fn new(cap: usize, max_in_flight: usize) -> Self {
        Self {
            cap,
            max_in_flight,
            in_flight: BTreeSet::new(),
            held: BTreeMap::new(),
            absent: BTreeSet::new(),
            sizes: BTreeMap::new(),
            counts: Counts::default(),
        }
    }

    /// A chunk file's size: its own once held, else the layer's mean so far, else a guess.
    fn estimate(&self, key: Key) -> usize {
        if let Some(&b) = self.held.get(&key) {
            return b;
        }
        if self.absent.contains(&key) {
            return 0;
        }
        match self.sizes.get(&key.0) {
            Some(&(total, n)) if n > 0 => usize::try_from(total / n).unwrap_or(usize::MAX),
            _ => key.0.guess_bytes(),
        }
    }

    /// What to start, cancel and drop for what is wanted now (nearest first, [`rings`]).
    pub fn step(&mut self, wanted: &[Want]) -> Step {
        let mut step = Step::default();
        let distance: BTreeMap<Key, f64> = wanted.iter().map(|w| (w.key, w.distance)).collect();
        // Cancel what left every ring.
        let gone: Vec<Key> = self
            .in_flight
            .iter()
            .filter(|k| !distance.contains_key(k))
            .copied()
            .collect();
        for key in gone {
            self.in_flight.remove(&key);
            self.counts.cancelled += 1;
            step.cancel.push(key);
        }
        // The nearest that fit under the cap.
        let mut budget = 0usize;
        let mut keep: BTreeSet<Key> = BTreeSet::new();
        for w in wanted {
            let size = self.estimate(w.key);
            if budget + size > self.cap {
                break;
            }
            budget += size;
            keep.insert(w.key);
        }
        // Over the cap: let go the farthest first (out of every ring before all).
        let mut held: usize = self.held.values().sum();
        if held > self.cap {
            let mut by_far: Vec<(f64, Key)> = self
                .held
                .keys()
                .filter(|k| !keep.contains(k))
                .map(|k| (distance.get(k).copied().unwrap_or(f64::INFINITY), *k))
                .collect();
            by_far.sort_by(|a, b| b.0.total_cmp(&a.0).then(b.1.cmp(&a.1)));
            for (_, key) in by_far {
                if held <= self.cap {
                    break;
                }
                held -= self.held.remove(&key).unwrap_or(0);
                self.counts.dropped += 1;
                step.drop.push(key);
            }
        }
        // Start the nearest not yet here.
        for w in wanted {
            if self.in_flight.len() >= self.max_in_flight {
                break;
            }
            let k = w.key;
            if !keep.contains(&k) {
                break;
            }
            if self.held.contains_key(&k) || self.in_flight.contains(&k) || self.absent.contains(&k)
            {
                continue;
            }
            self.in_flight.insert(k);
            self.counts.asked += 1;
            step.start.push(k);
        }
        step
    }

    /// An answer: its bytes, or `None` (no file there: nothing in that chunk). Returns
    /// whether to keep it: an answer to a cancelled request is dropped as it comes.
    pub fn arrived(&mut self, key: Key, bytes: Option<usize>) -> bool {
        if !self.in_flight.remove(&key) {
            return false;
        }
        self.counts.arrived += 1;
        match bytes {
            Some(b) => {
                self.held.insert(key, b);
                self.counts.bytes += b as u64;
                let entry = self.sizes.entry(key.0).or_insert((0, 0));
                entry.0 += b as u64;
                entry.1 += 1;
            }
            None => {
                self.absent.insert(key);
            }
        }
        true
    }

    /// Forget everything (a new map, or a new `rev`): the requests to cancel and the
    /// chunks to let go.
    pub fn reset(&mut self) -> Step {
        let step = Step {
            start: Vec::new(),
            cancel: std::mem::take(&mut self.in_flight).into_iter().collect(),
            drop: std::mem::take(&mut self.held).into_keys().collect(),
        };
        self.absent.clear();
        self.counts.cancelled += step.cancel.len() as u64;
        self.counts.dropped += step.drop.len() as u64;
        step
    }

    /// Whether a chunk file is held.
    #[must_use]
    pub fn is_held(&self, key: Key) -> bool {
        self.held.contains_key(&key)
    }

    /// Whether a chunk has no file in that layer (asked, and none there).
    #[must_use]
    pub fn is_absent(&self, key: Key) -> bool {
        self.absent.contains(&key)
    }

    /// Whether a request for it is out.
    #[must_use]
    pub fn is_asked(&self, key: Key) -> bool {
        self.in_flight.contains(&key)
    }

    /// The chunk data held, bytes.
    #[must_use]
    pub fn held_bytes(&self) -> usize {
        self.held.values().sum()
    }

    /// Chunk files held.
    #[must_use]
    pub fn held_count(&self) -> usize {
        self.held.len()
    }

    /// Requests out.
    #[must_use]
    pub fn in_flight(&self) -> usize {
        self.in_flight.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid() -> Grid {
        Grid::new(Point::new(-900.0, -900.0), 64.0).expect("a grid")
    }

    fn all() -> BTreeSet<Layer> {
        Layer::ALL.into_iter().collect()
    }

    fn drawn() -> BTreeSet<Layer> {
        [Layer::Coarse, Layer::Objects, Layer::Scene]
            .into_iter()
            .collect()
    }

    #[test]
    fn a_path_names_its_chunk_file() {
        let key = (Layer::Scene, ChunkKey::new(14, -3));
        assert_eq!(path(key), "chunks/scene/14_-3.bin");
        assert_eq!(parse_path("chunks/scene/14_-3.bin"), Some(key));
        assert_eq!(parse_path("chunks/weather/1_1.bin"), None);
        assert_eq!(parse_path("campus.sdf"), None);
        assert_eq!(
            parse_path("chunks/coarse/0_0.pgm"),
            Some((Layer::Coarse, ChunkKey::new(0, 0)))
        );
    }

    #[test]
    fn the_rings_come_nearest_first() {
        let focus = Focus {
            at: [0.0, 0.0],
            height: 30.0,
            ..Focus::default()
        };
        let want = rings(&grid(), &focus, &drawn());
        assert!(want.windows(2).all(|w| w[0].distance <= w[1].distance));
        // The chunk under the focus first: (0 + 900) / 64 = 14.06.
        assert_eq!(want[0].key, (Layer::Coarse, ChunkKey::new(14, 14)));
        assert_eq!(want[1].key, (Layer::Scene, ChunkKey::new(14, 14)));
        assert!(want.iter().all(|w| w.distance <= NEAR_REACH));
        let near = want.len();
        // High up: the far ring, about four times the chunks.
        let high = rings(
            &grid(),
            &Focus {
                height: 150.0,
                ..focus
            },
            &drawn(),
        );
        assert!(high.len() > 3 * near, "{} against {near}", high.len());
        assert!(high.iter().any(|w| w.distance > NEAR_REACH));
    }

    #[test]
    fn ndt_only_with_its_key_and_fine_only_round_the_car() {
        let mut focus = Focus {
            at: [500.0, 500.0],
            car: Some([0.0, 0.0]),
            ..Focus::default()
        };
        let want = rings(&grid(), &focus, &all());
        let count = |l: Layer, w: &[Want]| w.iter().filter(|w| w.key.0 == l).count();
        assert_eq!(count(Layer::Fine, &want), 9, "the car's 3 x 3");
        assert_eq!(count(Layer::Ndt, &want), 0);
        focus.ndt = true;
        let want = rings(&grid(), &focus, &all());
        assert_eq!(count(Layer::Ndt, &want), 9);
        // The car's chunks are near (by the car), though the focus is 700 m off.
        let car_chunk = want
            .iter()
            .find(|w| w.key == (Layer::Fine, ChunkKey::new(14, 14)))
            .expect("the car's chunk");
        assert_eq!(car_chunk.distance, 0.0);
        // A layer the map hasn't got is never asked for.
        let want = rings(&grid(), &focus, &drawn());
        assert_eq!(count(Layer::Ndt, &want) + count(Layer::Fine, &want), 0);
    }

    #[test]
    fn a_focus_jump_cancels_the_old_and_starts_the_new_nearest_first() {
        let mut s = Streamer::new(CACHE_BYTES, IN_FLIGHT_HTTP1);
        let here = Focus {
            at: [0.0, 0.0],
            height: 30.0,
            ..Focus::default()
        };
        let first = s.step(&rings(&grid(), &here, &drawn()));
        assert_eq!(first.start.len(), IN_FLIGHT_HTTP1);
        assert_eq!(first.start[0], (Layer::Coarse, ChunkKey::new(14, 14)));
        // One answer in; then a jump 2 km away.
        assert!(s.arrived(first.start[0], Some(4_000)));
        let there = Focus {
            at: [2000.0, 0.0],
            ..here.clone()
        };
        let want = rings(&grid(), &there, &drawn());
        let jump = s.step(&want);
        assert_eq!(jump.cancel.len(), IN_FLIGHT_HTTP1 - 1, "the old focus's");
        assert_eq!(jump.start.len(), IN_FLIGHT_HTTP1);
        assert_eq!(jump.start[0], want[0].key, "the new focus's nearest first");
        // A cancelled answer that comes anyway is dropped as it comes.
        assert!(!s.arrived(first.start[1], Some(100)));
        assert!(!s.is_held(first.start[1]));
        assert_eq!(s.counts.cancelled, (IN_FLIGHT_HTTP1 - 1) as u64);
    }

    #[test]
    fn never_over_the_cap_the_farthest_let_go_first() {
        let cap = 2_000_000;
        let mut s = Streamer::new(cap, IN_FLIGHT_HTTP2);
        let mut focus = Focus {
            at: [0.0, 0.0],
            height: 30.0,
            ..Focus::default()
        };
        let mut most = 0;
        // Fly east in steps of 30 m; every answer 150 KB.
        for step in 0..200 {
            focus.at[0] = f64::from(step) * 30.0;
            let want = rings(&grid(), &focus, &drawn());
            let done = s.step(&want);
            for key in done.start {
                s.arrived(key, Some(150_000));
            }
            most = most.max(s.held_bytes());
            assert!(
                s.held_bytes() <= cap + 150_000 * IN_FLIGHT_HTTP2,
                "{}",
                s.held_bytes()
            );
        }
        // After a step's drops, never over the cap.
        let want = rings(&grid(), &focus, &drawn());
        s.step(&want);
        assert!(s.held_bytes() <= cap, "{}", s.held_bytes());
        assert!(s.counts.dropped > 0);
        // What is held is near: the far west was let go.
        assert!(!s.is_held((Layer::Scene, ChunkKey::new(14, 14))));
        assert!(most > cap / 2);
    }

    #[test]
    fn a_30_m_s_flight_misses_no_chunk_within_200_m_for_over_2_s() {
        // Sim time, 0.05 s a frame; each answer 0.15 s after its request (WiFi), sizes as
        // the campus's (the scene the biggest); 6 requests at once (HTTP/1.1).
        let dt = 0.05;
        let latency = 0.15;
        let mut s = Streamer::default();
        let mut out: Vec<(f64, Key)> = Vec::new();
        let mut missing_since: BTreeMap<Key, f64> = BTreeMap::new();
        let mut worst: f64 = 0.0;
        let start_x = -600.0;
        let mut focus = Focus {
            at: [start_x, 100.0],
            height: 30.0,
            ..Focus::default()
        };
        // First the start's chunks in (the loading screen), then the flight.
        let mut t = 0.0;
        let mut flying_from = None;
        while t < 60.0 {
            if let Some(t0) = flying_from {
                focus.at[0] = start_x + 30.0 * (t - t0);
            }
            let want = rings(&grid(), &focus, &drawn());
            let step = s.step(&want);
            out.extend(step.start.into_iter().map(|k| (t + latency, k)));
            let (now, later): (Vec<_>, Vec<_>) = out.into_iter().partition(|(at, _)| *at <= t);
            out = later;
            for (_, key) in now {
                let size = match key.0 {
                    Layer::Scene => 300_000,
                    Layer::Objects => 8_000,
                    _ => 4_000,
                };
                s.arrived(key, Some(size));
            }
            if flying_from.is_none() && want.iter().all(|w| s.is_held(w.key)) {
                flying_from = Some(t + dt);
            } else if flying_from.is_some() {
                for w in want.iter().filter(|w| w.distance <= NEAR_REACH) {
                    if s.is_held(w.key) {
                        missing_since.remove(&w.key);
                    } else {
                        let since = *missing_since.entry(w.key).or_insert(t);
                        worst = worst.max(t - since);
                    }
                }
            }
            t += dt;
        }
        assert!(flying_from.is_some_and(|t0| t0 < 15.0), "{flying_from:?}");
        assert!(worst <= 2.0, "a chunk within 200 m missing {worst:.2} s");
        assert!(s.held_bytes() <= CACHE_BYTES);
    }

    #[test]
    fn a_missing_file_is_asked_once_and_a_reset_forgets_all() {
        let mut s = Streamer::new(CACHE_BYTES, 1);
        let focus = Focus::default();
        let want = rings(&grid(), &focus, &drawn());
        let first = s.step(&want).start;
        s.arrived(first[0], None);
        assert!(s.is_absent(first[0]));
        let next = s.step(&want).start;
        assert_ne!(next, first, "not asked again");
        s.arrived(next[0], Some(10));
        let reset = s.reset();
        assert_eq!(reset.drop, next);
        assert!(!s.is_absent(first[0]));
        assert_eq!(s.step(&want).start, first, "a new rev asks again");
    }
}
