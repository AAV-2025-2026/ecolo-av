//! Virtual things into a car (section 6): which bodies are let in, and what the car's stack
//! reads of them. **They only ever add caution.**
//!
//! | Rule | Value |
//! |---|---|
//! | switch on | only while the car stands (under 0.1 m/s); off any time |
//! | a new body | let in only while the car stands, or beyond its stopping distance + 2 m |
//! | a body on the car | refused while within 0.3 m of the car's outline |
//! | in, then near | stays in: walking into the car's path is the test |
//! | at most | 64, the nearest |
//! | the car's pose older than 0.5 s | no scan at all: the stop zone's silence stops the car |
//!
//! [`scan`] is what a perfect lidar at `base_link` would see of them: 1,440 rays (0.25°),
//! so a 0.5 m person 30 m away still gives the stop zone its 3 points.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use std::fmt;

use crate::body::{Body, BodyKind, Shape, Size};
use crate::link::CarShape;

/// Rays in [`scan`]: one every 0.25°.
pub const RAYS: usize = 1440;
/// m: the scan's longest range.
pub const RANGE_MAX: f64 = 60.0;
/// m/s: under this the car stands.
pub const STANDING: f64 = 0.1;
/// m beyond the stopping distance a new body must be.
pub const MARGIN: f64 = 2.0;
/// m from the car's outline: closer, a new body is refused.
pub const ON_CAR: f64 = 0.3;
/// At most this many virtual things.
pub const MAX_THINGS: usize = 64;
/// s: the car's pose older than this, no scan.
pub const POSE_STALE: f64 = 0.5;
/// The first id in `/world/virtual/things`: never clashes with `aav_things`'.
pub const FIRST_ID: u32 = 1_000_000;

/// The car now, in the map frame (`/localization/odom/global`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarNow {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// m/s, forward.
    pub speed: f64,
    /// s since that pose was true (the car's own clock).
    pub age: f64,
}

/// The car, measured: its outline and how hard it brakes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Car {
    pub shape: CarShape,
    /// m/s²: the softer of the brakes the car may use (`vehicle.yaml`).
    pub braking: f64,
}

impl Car {
    /// m: the car's stopping distance at `speed`.
    #[must_use]
    pub fn stopping(&self, speed: f64) -> f64 {
        speed * speed / (2.0 * self.braking.max(0.1))
    }

    /// m from a point in `base_link` to the car's outline (0 inside).
    #[must_use]
    pub fn outline_distance(&self, x: f64, y: f64) -> f64 {
        let rear = -self.shape.rear_overhang;
        let front = rear + self.shape.size.length;
        let half = self.shape.size.width / 2.0;
        let dx = (rear - x).max(0.0).max(x - front);
        let dy = (y.abs() - half).max(0.0);
        dx.hypot(dy)
    }
}

/// Why switching on was refused.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SwitchRefusal {
    /// The car moves at this speed: on only while it stands.
    Moving(f64),
}

impl fmt::Display for SwitchRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Moving(v) => write!(f, "the car moves ({v:.2} m/s): on only while it stands"),
        }
    }
}

/// Why a body waits outside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Waiting {
    /// Inside the stopping distance + 2 m while the car moves.
    TooNear { gap: f64, need: f64 },
    /// On the car's own outline: it would hold the car for ever.
    OnCar,
}

impl fmt::Display for Waiting {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooNear { gap, need } => {
                write!(f, "waits: {gap:.1} m away, needs {need:.1} m while moving")
            }
            Self::OnCar => write!(f, "refused: on the car"),
        }
    }
}

/// A body let in, in `base_link`, with its id in `/world/virtual/things`.
#[derive(Clone, Debug, PartialEq)]
pub struct Inside {
    pub number: u32,
    pub body: Body,
    /// `base_link`: x, y, yaw; vx, vy (m/s over the ground, in `base_link`'s axes).
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub vx: f64,
    pub vy: f64,
}

/// The virtual things a car holds: on or off, who is in, who waits.
#[derive(Clone, Debug)]
pub struct VirtualThings {
    car: Car,
    on: bool,
    /// Body id -> its number in `/world/virtual/things`.
    inside: BTreeMap<String, u32>,
    waiting: BTreeMap<String, Waiting>,
    next: u32,
}

/// A point of the map in `base_link`.
fn to_base(car: &CarNow, x: f64, y: f64) -> (f64, f64) {
    let (s, c) = car.yaw.sin_cos();
    let (dx, dy) = (x - car.x, y - car.y);
    (c * dx + s * dy, -s * dx + c * dy)
}

impl VirtualThings {
    /// Off, nobody in: `start_on` switches on at once (the car stands at start-up).
    #[must_use]
    pub fn new(car: Car, start_on: bool) -> Self {
        Self {
            car,
            on: start_on,
            inside: BTreeMap::new(),
            waiting: BTreeMap::new(),
            next: FIRST_ID,
        }
    }

    /// On or off now.
    #[must_use]
    pub fn is_on(&self) -> bool {
        self.on
    }

    /// Switch on (only while standing) or off (any time). Off empties the list.
    ///
    /// # Errors
    ///
    /// On while the car moves.
    pub fn switch(&mut self, on: bool, speed: f64) -> Result<(), SwitchRefusal> {
        if on && speed.abs() >= STANDING {
            return Err(SwitchRefusal::Moving(speed));
        }
        self.on = on;
        if !on {
            self.inside.clear();
            self.waiting.clear();
        }
        Ok(())
    }

    /// The bodies heard now (map frame) and the car: who is in, in `base_link`, nearest
    /// first. Off: nobody. A body gone from the list leaves.
    pub fn update(&mut self, bodies: &[Body], car: &CarNow) -> Vec<Inside> {
        if !self.on {
            return Vec::new();
        }
        let heard: BTreeSet<&str> = bodies.iter().map(|b| b.id.as_str()).collect();
        self.inside.retain(|id, _| heard.contains(id.as_str()));
        self.waiting.retain(|id, _| heard.contains(id.as_str()));
        let standing = car.speed.abs() < STANDING;
        let front = self.car.shape.size.length - self.car.shape.rear_overhang;
        let mut out = Vec::new();
        for body in bodies {
            let (x, y) = to_base(car, body.state.x, body.state.y);
            let radius = body.size.radius(body.shape);
            if !self.inside.contains_key(&body.id) {
                // A new body: on the car never; near only while standing.
                let verdict = if self.car.outline_distance(x, y) - radius < ON_CAR {
                    Some(Waiting::OnCar)
                } else {
                    let gap = (x.hypot(y) - radius - front).max(0.0);
                    let need = self.car.stopping(car.speed) + MARGIN;
                    (!standing && gap < need).then_some(Waiting::TooNear { gap, need })
                };
                if let Some(why) = verdict {
                    self.waiting.insert(body.id.clone(), why);
                    continue;
                }
                self.waiting.remove(&body.id);
                self.inside.insert(body.id.clone(), self.next);
                self.next = self.next.wrapping_add(1).max(FIRST_ID);
            }
            let (s, c) = car.yaw.sin_cos();
            out.push(Inside {
                number: self.inside[&body.id],
                body: body.clone(),
                x,
                y,
                yaw: crate::body::wrap(body.state.yaw - car.yaw),
                vx: c * body.state.vx + s * body.state.vy,
                vy: -s * body.state.vx + c * body.state.vy,
            });
        }
        out.sort_by(|a, b| a.x.hypot(a.y).total_cmp(&b.x.hypot(b.y)));
        out.truncate(MAX_THINGS);
        out
    }

    /// Who waits outside, and why.
    #[must_use]
    pub fn waiting(&self) -> &BTreeMap<String, Waiting> {
        &self.waiting
    }
}

/// How many of each kind, as words: `2 people, 1 cone`.
#[must_use]
pub fn count_words(inside: &[Inside]) -> String {
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for i in inside {
        let word = match i.body.kind {
            BodyKind::Person => "person",
            BodyKind::Cyclist => "cyclist",
            BodyKind::Car => "car",
            BodyKind::Cone => "cone",
            BodyKind::Drone => "drone",
            BodyKind::Other => "thing",
        };
        *counts.entry(word).or_default() += 1;
    }
    if counts.is_empty() {
        return "nothing".into();
    }
    counts
        .into_iter()
        .map(|(word, n)| match (word, n) {
            ("person", 1) => "1 person".to_owned(),
            ("person", n) => format!("{n} people"),
            (w, 1) => format!("1 {w}"),
            (w, n) => format!("{n} {w}s"),
        })
        .collect::<Vec<_>>()
        .join(", ")
}

/// The word `/world/virtual/things` gives a kind (the camera's names, as `aav_things`).
#[must_use]
pub fn kind_word(kind: BodyKind) -> &'static str {
    match kind {
        BodyKind::Person => "person",
        BodyKind::Cyclist => "bicycle",
        BodyKind::Car => "car",
        BodyKind::Cone => "cone",
        BodyKind::Drone => "drone",
        BodyKind::Other => "unknown",
    }
}

/// Where a ray from `base_link` at `angle` first meets a body (m), if it does.
fn hit(inside: &Inside, angle: f64) -> Option<f64> {
    let (dx, dy) = (angle.cos(), angle.sin());
    match inside.body.shape {
        Shape::Cylinder => {
            let r = inside.body.size.length / 2.0;
            // |t d - p|² = r²: t² - 2 t (d·p) + |p|² - r² = 0.
            let along = dx * inside.x + dy * inside.y;
            let c = inside.x * inside.x + inside.y * inside.y - r * r;
            let disc = along * along - c;
            if disc < 0.0 {
                return None;
            }
            let root = disc.sqrt();
            let t = if c <= 0.0 { 0.0 } else { along - root };
            (t >= 0.0).then_some(t)
        }
        Shape::Box => {
            // The ray in the box's own frame, then the slabs.
            let (s, c) = inside.yaw.sin_cos();
            let (ox, oy) = (-inside.x, -inside.y);
            let (px, py) = (c * ox + s * oy, -s * ox + c * oy);
            let (qx, qy) = (c * dx + s * dy, -s * dx + c * dy);
            let half = [inside.body.size.length / 2.0, inside.body.size.width / 2.0];
            let mut near = f64::NEG_INFINITY;
            let mut far = f64::INFINITY;
            for (p, q, h) in [(px, qx, half[0]), (py, qy, half[1])] {
                if q.abs() < 1e-12 {
                    if p.abs() > h {
                        return None;
                    }
                } else {
                    let (a, b) = ((-h - p) / q, (h - p) / q);
                    near = near.max(a.min(b));
                    far = far.min(a.max(b));
                }
            }
            (near <= far && far >= 0.0).then_some(near.max(0.0))
        }
    }
}

/// The scan a perfect lidar at `base_link` would see of the things: [`RAYS`] ranges from
/// -π, `inf` where nothing is. `None` when the car's pose is older than [`POSE_STALE`]:
/// then nothing is sent, and the stop zone's silence stops the car.
#[must_use]
pub fn scan(inside: &[Inside], car: &CarNow) -> Option<Vec<f32>> {
    if !(car.age.is_finite() && car.age <= POSE_STALE) {
        return None;
    }
    let step = TAU / RAYS as f64;
    Some(
        (0..RAYS)
            .map(|k| {
                let angle = -PI + step * k as f64;
                let range = inside
                    .iter()
                    .filter_map(|i| hit(i, angle))
                    .fold(f64::INFINITY, f64::min);
                if range <= RANGE_MAX {
                    range as f32
                } else {
                    f32::INFINITY
                }
            })
            .collect(),
    )
}

/// A person's size and shape, for a test or a crowd.
#[must_use]
pub fn person(id: &str, x: f64, y: f64) -> Body {
    Body {
        id: id.into(),
        kind: BodyKind::Person,
        shape: Shape::Cylinder,
        size: Size::PERSON,
        state: crate::body::State::at(x, y, 0.0),
        colour: String::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAR: Car = Car {
        shape: CarShape {
            size: Size {
                length: 2.121,
                width: 1.015,
                height: 1.72,
            },
            rear_overhang: 0.40,
        },
        braking: 2.0,
    };

    fn car(speed: f64, age: f64) -> CarNow {
        CarNow {
            x: 10.0,
            y: 5.0,
            yaw: 0.0,
            speed,
            age,
        }
    }

    fn hits(ranges: &[f32]) -> Vec<(f64, f32)> {
        ranges
            .iter()
            .enumerate()
            .filter(|(_, r)| r.is_finite())
            .map(|(k, r)| (-PI + TAU / RAYS as f64 * k as f64, *r))
            .collect()
    }

    #[test]
    fn a_person_five_metres_ahead_is_in_the_scan_straight_ahead() {
        let mut v = VirtualThings::new(CAR, true);
        let inside = v.update(&[person("lap/crowd/a", 15.0, 5.0)], &car(0.0, 0.05));
        let ranges = scan(&inside, &car(0.0, 0.05)).expect("a fresh pose");
        assert_eq!(ranges.len(), RAYS);
        let seen = hits(&ranges);
        assert!(!seen.is_empty());
        let ahead = seen
            .iter()
            .min_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
            .expect("rays");
        assert!(ahead.0.abs() < 0.01);
        assert!((f64::from(ahead.1) - 4.75).abs() < 0.01, "{ahead:?}");
    }

    #[test]
    fn a_person_thirty_metres_away_still_gives_three_points() {
        let mut v = VirtualThings::new(CAR, true);
        let inside = v.update(&[person("lap/crowd/a", 40.0, 5.0)], &car(0.0, 0.05));
        let ranges = scan(&inside, &car(0.0, 0.05)).expect("a fresh pose");
        assert!(hits(&ranges).len() >= 3, "{}", hits(&ranges).len());
    }

    #[test]
    fn nothing_is_an_all_inf_scan_and_a_stale_pose_none() {
        let mut v = VirtualThings::new(CAR, true);
        let inside = v.update(&[], &car(0.0, 0.05));
        let ranges = scan(&inside, &car(0.0, 0.05)).expect("a fresh pose");
        assert!(ranges.iter().all(|r| r.is_infinite()));
        assert!(scan(&inside, &car(0.0, 0.6)).is_none());
    }

    #[test]
    fn switching_on_is_refused_while_moving_and_off_empties() {
        let mut v = VirtualThings::new(CAR, false);
        assert!(v
            .update(&[person("p/a", 30.0, 5.0)], &car(0.0, 0.0))
            .is_empty());
        assert_eq!(v.switch(true, 1.0), Err(SwitchRefusal::Moving(1.0)));
        assert!(v.switch(true, 0.05).is_ok());
        assert_eq!(
            v.update(&[person("p/a", 30.0, 5.0)], &car(0.0, 0.0)).len(),
            1
        );
        assert!(v.switch(false, 2.0).is_ok());
        assert!(v
            .update(&[person("p/a", 30.0, 5.0)], &car(2.0, 0.0))
            .is_empty());
    }

    #[test]
    fn a_new_body_inside_the_stopping_distance_waits_until_the_car_stands() {
        let mut v = VirtualThings::new(CAR, true);
        // 3 m/s, 2 m/s²: 2.25 m to stop, + 2 m; 3 m ahead of the bumper is too near.
        let near = person("p/a", 10.0 + 1.721 + 0.25 + 3.0, 5.0);
        assert!(v
            .update(std::slice::from_ref(&near), &car(3.0, 0.0))
            .is_empty());
        assert!(matches!(v.waiting()["p/a"], Waiting::TooNear { .. }));
        // Far enough: in.
        assert_eq!(
            v.update(&[person("p/b", 30.0, 5.0)], &car(3.0, 0.0)).len(),
            1
        );
        // The car stands: the near one comes in.
        assert_eq!(v.update(&[near], &car(0.0, 0.0)).len(), 1);
    }

    #[test]
    fn a_body_in_stays_in_when_it_walks_into_the_path() {
        let mut v = VirtualThings::new(CAR, true);
        assert_eq!(
            v.update(&[person("p/a", 30.0, 5.0)], &car(3.0, 0.0)).len(),
            1
        );
        let close = person("p/a", 14.0, 5.0);
        assert_eq!(v.update(&[close], &car(3.0, 0.0)).len(), 1);
    }

    #[test]
    fn a_body_on_the_car_is_refused() {
        let mut v = VirtualThings::new(CAR, true);
        assert!(v
            .update(&[person("p/a", 10.5, 5.0)], &car(0.0, 0.0))
            .is_empty());
        assert_eq!(v.waiting()["p/a"], Waiting::OnCar);
    }

    #[test]
    fn ids_start_at_a_million_and_counts_read_as_words() {
        let mut v = VirtualThings::new(CAR, true);
        let mut cone = person("p/c", 25.0, 9.0);
        cone.kind = BodyKind::Cone;
        let inside = v.update(
            &[person("p/a", 30.0, 5.0), person("p/b", 20.0, 0.0), cone],
            &car(0.0, 0.0),
        );
        assert!(inside.iter().all(|i| i.number >= FIRST_ID));
        assert_eq!(count_words(&inside), "1 cone, 2 people");
    }

    #[test]
    fn a_box_is_hit_on_its_near_face() {
        let mut v = VirtualThings::new(CAR, true);
        let mut parked = person("p/car", 20.0, 5.0);
        parked.shape = Shape::Box;
        parked.size = Size {
            length: 4.0,
            width: 2.0,
            height: 1.5,
        };
        let inside = v.update(&[parked], &car(0.0, 0.0));
        let ranges = scan(&inside, &car(0.0, 0.0)).expect("fresh");
        let ahead = ranges[RAYS / 2];
        assert!((f64::from(ahead) - 8.0).abs() < 1e-3, "{ahead}");
    }
}
