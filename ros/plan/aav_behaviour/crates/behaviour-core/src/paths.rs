//! Where the stops are: along the plan, in the lane ahead (`behaviour.py`'s helpers).
//!
//! ```text
//!  car ●──foot──────────── the plan ─────────────► end      path_left: (to the end, off it)
//!      │◄── front ──►│ lane: |y| <= half_width │◄ reach    lane_ahead, moving_ahead
//! ```

use crate::{hypot, py_max, py_min, py_sum};

/// A point (x, y), m.
pub type Point = (f64, f64);

/// Whose plan the car is driving.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Whose {
    /// A drive to a point's line A → B (it outranks Nav2 in twist_mux).
    Point,
    /// Nav2's `/plan`.
    Nav,
    /// No plan.
    Nobody,
}

/// The plan the car is driving, and whose: the point driver's line while it runs (two or
/// more points), else Nav2's plan if fresh, else nothing.
#[must_use]
pub fn active_plan<'a>(
    point: &'a [Point],
    nav: &'a [Point],
    nav_fresh: bool,
) -> (&'a [Point], Whose) {
    if point.len() >= 2 {
        (point, Whose::Point)
    } else if !nav.is_empty() && nav_fresh {
        (nav, Whose::Nav)
    } else {
        (&[], Whose::Nobody)
    }
}

/// (metres along the path from the car's foot to its end, the car's distance off it).
#[must_use]
pub fn path_left(points: &[Point], x: f64, y: f64) -> (f64, f64) {
    match points {
        [] => (f64::INFINITY, f64::INFINITY),
        [p] => {
            let d = hypot(p.0 - x, p.1 - y);
            (d, d)
        }
        _ => {
            let lengths: Vec<f64> = points
                .windows(2)
                .map(|w| hypot(w[1].0 - w[0].0, w[1].1 - w[0].1))
                .collect();
            let total = py_sum(lengths.iter().copied());
            let (mut best, mut best_s, mut done) = (f64::INFINITY, 0.0, 0.0);
            for (w, &length) in points.windows(2).zip(&lengths) {
                let (a, b) = (w[0], w[1]);
                let t = if length > 0.0 {
                    let t = ((x - a.0) * (b.0 - a.0) + (y - a.1) * (b.1 - a.1)) / (length * length);
                    py_min(1.0, py_max(0.0, t))
                } else {
                    0.0
                };
                let (px, py) = (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
                let d = hypot(px - x, py - y);
                if d < best {
                    best = d;
                    best_s = done + t * length;
                }
                done += length;
            }
            (total - best_s, best)
        }
    }
}

/// The metres along the path from the car's foot to the first point where `bad(x, y)`;
/// infinity if no point on the rest of the path is bad.
pub fn along_until(points: &[Point], x: f64, y: f64, mut bad: impl FnMut(f64, f64) -> bool) -> f64 {
    if points.is_empty() {
        return f64::INFINITY;
    }
    let (left, _) = path_left(points, x, y);
    let total = py_sum(
        points
            .windows(2)
            .map(|w| hypot(w[1].0 - w[0].0, w[1].1 - w[0].1)),
    );
    let start = total - left;
    let mut done = 0.0;
    for (i, p) in points.iter().enumerate() {
        if i > 0 {
            let q = points[i - 1];
            done += hypot(p.0 - q.0, p.1 - q.1);
        }
        if done >= start && bad(p.0, p.1) {
            return done - start;
        }
    }
    f64::INFINITY
}

/// m: the lane ahead's reach.
pub const REACH: f64 = 30.0;

/// The nearest x (m, base_link) of a scan point in the lane straight ahead, or infinity.
///
/// `ranges`: a LaserScan in base_link; the lane is |y| <= `half_width`, from the front
/// bumper (`front` m ahead of base_link) out to `reach`.
#[must_use]
pub fn lane_ahead(
    ranges: &[f64],
    angle_min: f64,
    angle_increment: f64,
    front: f64,
    half_width: f64,
    reach: f64,
) -> f64 {
    let mut nearest = f64::INFINITY;
    for (i, &r) in ranges.iter().enumerate() {
        if !r.is_finite() || r <= 0.0 {
            continue;
        }
        let a = angle_min + i as f64 * angle_increment;
        let (px, py) = (r * a.cos(), r * a.sin());
        if front < px && px <= reach && py.abs() <= half_width {
            nearest = py_min(nearest, px);
        }
    }
    nearest
}

/// The metres from base_link, along the road ahead, to the nearest kerb on it; infinity
/// if none (`kerb_ahead()`, TODO 219).
///
/// `steps`: the voxels node's kerbs (`/perception/voxels/steps`, x y in base_link, those
/// under every beam remembered). One counts within `half_width` of the road ahead's line
/// (`road`, base_link; fewer than 2 points: straight ahead), past the bumper (`front`)
/// and within `reach` along it; the first stretch of line that near is its place. A kerb
/// beside the road, off the line, never slows the car.
#[must_use]
pub fn kerb_ahead(steps: &[Point], road: &[Point], front: f64, half_width: f64, reach: f64) -> f64 {
    let straight = [(0.0, 0.0), (reach, 0.0)];
    let line = if road.len() >= 2 { road } else { &straight[..] };
    let start = hypot(line[0].0, line[0].1);
    let mut nearest = f64::INFINITY;
    for &(px, py) in steps {
        if !(px.is_finite() && py.is_finite()) {
            continue;
        }
        let mut done = start;
        for pair in line.windows(2) {
            let ((ax, ay), (bx, by)) = (pair[0], pair[1]);
            let (dx, dy) = (bx - ax, by - ay);
            let length = hypot(dx, dy);
            let t = if length > 0.0 {
                py_min(
                    1.0,
                    py_max(0.0, ((px - ax) * dx + (py - ay) * dy) / (length * length)),
                )
            } else {
                0.0
            };
            let along = done + t * length;
            if hypot(px - (ax + t * dx), py - (ay + t * dy)) <= half_width
                && front < along
                && along <= reach
            {
                nearest = py_min(nearest, along);
                break;
            }
            done += length;
        }
    }
    nearest
}

/// One thing from `/world/things`, in odom: centre, speed over the ground, size (m, m/s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m/s.
    pub vx: f64,
    /// m/s.
    pub vy: f64,
    /// m along x.
    pub length: f64,
    /// m along y.
    pub width: f64,
}

/// m/s over the ground: slower is parked (the planner goes round it).
pub const MOVING: f64 = 0.3;

/// When a thing beside the lane counts as in it: it will walk in before the car comes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crossing {
    /// m/s towards the lane, at least: slower is walking along it.
    pub across: f64,
    /// s: in the lane up to this long after the car would reach it.
    pub slack: f64,
    /// s: no further ahead than this.
    pub horizon: f64,
}

impl Default for Crossing {
    fn default() -> Self {
        Crossing {
            across: 0.2,
            slack: 2.0,
            horizon: 6.0,
        }
    }
}

/// The car, in odom: (x, y, yaw).
pub type Car = (f64, f64, f64);

/// The lane straight ahead of the car, in base_link: |y| <= `half_width`, from the front
/// bumper out to `reach`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lane {
    /// m ahead of base_link: the front bumper, where the lane starts.
    pub front: f64,
    /// m each side of the car's centre line.
    pub half_width: f64,
    /// m ahead of base_link: where the lane ends.
    pub reach: f64,
}

/// The nearest x (m, base_link) of a moving thing in the lane straight ahead, or
/// infinity, as `moving_ahead()`.
///
/// The `lane` is widened by each thing's half width. A thing slower than `moving` (m/s)
/// is parked: the planner's. A thing beside the lane, walking into it before the car gets
/// there, counts too (`crossing`; `None`: only what is in the lane now). `speed`: the
/// car's, m/s.
#[must_use]
pub fn moving_ahead(
    things: &[Seen],
    car: Car,
    lane: Lane,
    moving: f64,
    speed: f64,
    crossing: Option<Crossing>,
) -> f64 {
    let Lane {
        front,
        half_width,
        reach,
    } = lane;
    let (cx, cy, yaw) = car;
    let (c, s) = (yaw.cos(), yaw.sin());
    let mut nearest = f64::INFINITY;
    for t in things {
        if hypot(t.vx, t.vy) < moving {
            continue;
        }
        let (dx, dy) = (t.x - cx, t.y - cy);
        let (px, py) = (c * dx + s * dy, -s * dx + c * dy);
        let near = px - t.length / 2.0;
        if !(front < px + t.length / 2.0 && near <= reach) {
            continue;
        }
        let lane = half_width + t.width / 2.0;
        let walks_in = crossing.is_some_and(|crossing| {
            walks_in(
                py,
                -s * t.vx + c * t.vy,
                lane,
                near - front,
                speed - (c * t.vx + s * t.vy),
                crossing,
            )
        });
        if py.abs() <= lane || walks_in {
            nearest = py_min(nearest, py_max(near, front));
        }
    }
    nearest
}

/// Whether a thing `y` m to the side, moving `vy` m/s across, is in the lane in time.
fn walks_in(y: f64, vy: f64, lane: f64, gap: f64, closing: f64, crossing: Crossing) -> bool {
    let towards = -1.0_f64.copysign(y) * vy;
    if towards < crossing.across {
        return false;
    }
    let enters = (y.abs() - lane) / towards;
    let reaches = if closing > 0.0 {
        py_max(0.0, gap) / closing
    } else {
        f64::INFINITY
    };
    enters <= py_min(reaches + crossing.slack, crossing.horizon)
}

/// Which things have moved long enough to hold the car (`MovingFor`): `settle` s at
/// `moving` m/s or more.
///
/// The things' tracker gives a parked box a speed for a moment as the car passes, and a new
/// track a guessed one. A run starts only on a thing seen this cloud (not coasting); a sure
/// thing stays sure while it coasts (it walked into the blind zone), until it is slow or
/// gone. Nor while it grows (a building coming into view): a run starts again while its
/// size goes over [`MovingFor::GROW`] times its smallest plus [`MovingFor::GROW_SLACK`].
/// The node's `settle` is 1.5 s (`behaviour.py`'s `MovingFor` says why).
#[derive(Debug, Clone, PartialEq)]
pub struct MovingFor {
    settle: f64,
    moving: f64,
    /// id -> when its run began, and its smallest and largest size (m) since.
    since: std::collections::HashMap<u32, (f64, f64, f64)>,
    /// The ids that have moved `settle` s.
    sure: std::collections::HashSet<u32>,
}

impl MovingFor {
    /// Its size over this times its smallest in the run: the run starts again.
    pub const GROW: f64 = 1.5;
    /// m.
    pub const GROW_SLACK: f64 = 0.5;

    /// None moving yet.
    #[must_use]
    pub fn new(settle: f64, moving: f64) -> Self {
        MovingFor {
            settle,
            moving,
            since: std::collections::HashMap::new(),
            sure: std::collections::HashSet::new(),
        }
    }

    /// Whether thing `id` counted as moving at the last [`MovingFor::update`].
    #[must_use]
    pub fn is_sure(&self, id: u32) -> bool {
        self.sure.contains(&id)
    }

    /// The things (id, coasting, seen), in order, that count as moving at `now` (s).
    pub fn update(&mut self, now: f64, things: &[(u32, bool, Seen)]) -> Vec<Seen> {
        let mut since = std::collections::HashMap::new();
        let mut sure = std::collections::HashSet::new();
        let mut out = Vec::new();
        for &(id, coasting, t) in things {
            let mut start = self.since.get(&id).copied();
            let mut was = self.sure.contains(&id);
            let size = py_max(t.length, t.width);
            if hypot(t.vx, t.vy) < self.moving {
                start = None;
                was = false;
            } else if !coasting {
                let run = match start {
                    None => (now, size, size),
                    Some((began, low, high)) => {
                        let (low, high) = (py_min(low, size), py_max(high, size));
                        if !was && high > Self::GROW * low + Self::GROW_SLACK {
                            (now, size, size)
                        } else {
                            (began, low, high)
                        }
                    }
                };
                start = Some(run);
                was = was || now - run.0 >= self.settle;
            } else if !was {
                start = None;
            }
            if let Some(run) = start {
                since.insert(id, run);
            }
            if was {
                sure.insert(id);
                out.push(t);
            }
        }
        self.since = since;
        self.sure = sure;
        out
    }
}

/// When a moving thing holds the car (`Nearby`; Ben, 16 Nov: "we should likely just stop").
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nearby {
    /// m from the car: a moving thing this near holds it.
    pub radius: f64,
    /// s: one on the road ahead, at its speed, this soon holds it.
    pub within: f64,
    /// s between the places it is checked at.
    pub step: f64,
    /// m/s over the ground: slower is still (passed, not waited for).
    pub moving: f64,
    /// m along the road from the car: only this stretch of it is the corridor a thing's
    /// path must enter to hold the car (infinity: all of it). People's is short: further
    /// on, the stop for people (`people::safe_speed`) slows the car for them instead.
    pub ahead: f64,
    /// rad: past `ahead`, a thing whose path comes onto the road at least this steeply
    /// across it still holds the car: cross traffic, a person crossing far up the road. One
    /// walking alongside does not, even on a road ahead skewed 0.24 rad (15 Dec). Infinity:
    /// never.
    pub across: f64,
}

impl Default for Nearby {
    fn default() -> Self {
        Nearby {
            radius: 10.0,
            within: 3.0,
            step: 0.25,
            moving: MOVING,
            ahead: f64::INFINITY,
            across: std::f64::consts::FRAC_PI_4,
        }
    }
}

/// A moving thing that keeps the car waiting: a person pacing across the road ahead held
/// it 50-110 s, once over 5 min (s-course-walker, 15 Dec). After `patience` s of an episode
/// of holds, only the tighter gap rule ([`HoldPatience::gap_rule`]) holds the car: the
/// planner and the person stop take the rest. The episode ends once nothing has held the
/// car for `forget` s; the next starts with the full rule again.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HoldPatience {
    /// s of an episode of holds before the gap rule; infinity: never.
    pub patience: f64,
    /// s with nothing holding that ends an episode.
    pub forget: f64,
    /// s: the gap rule looks this far ahead in time ([`Nearby::within`]).
    pub within: f64,
    /// m: and only on the road's first this much ([`Nearby::ahead`]).
    pub ahead: f64,
    began: Option<f64>,
    clear_since: Option<f64>,
}

impl HoldPatience {
    /// No episode yet.
    #[must_use]
    pub const fn new(patience: f64, forget: f64, within: f64, ahead: f64) -> Self {
        Self {
            patience,
            forget,
            within,
            ahead,
            began: None,
            clear_since: None,
        }
    }

    /// At `now` (s), `held`: the full rule holds the car. Whether the gap rule applies.
    pub fn update(&mut self, now: f64, held: bool) -> bool {
        if held {
            self.clear_since = None;
            if self.began.is_none_or(|t| now < t) {
                self.began = Some(now);
            }
        } else if let Some(began) = self.began {
            let clear = *self.clear_since.get_or_insert(now);
            if now - clear >= self.forget || now < began {
                self.began = None;
                self.clear_since = None;
            }
        }
        self.began.is_some_and(|t| now - t >= self.patience)
    }

    /// The tighter rule: nothing near holds the car for being near (radius 0); only
    /// what will be on the road's first `ahead` m within `within` s, however it comes.
    #[must_use]
    pub fn gap_rule(&self, nearby: Nearby) -> Nearby {
        Nearby {
            radius: 0.0,
            within: py_min(self.within, nearby.within),
            ahead: py_min(self.ahead, nearby.ahead),
            across: f64::INFINITY,
            ..nearby
        }
    }
}

/// The metres from the car to the nearest moving thing that holds it, or infinity
/// (`moving_near`).
///
/// `car`: (x, y, yaw) in odom, as the things are; `front`: the front bumper, m ahead of
/// base_link (the car is the line base_link .. front). `road`: the road ahead's line in
/// base_link (empty: none). A thing at least `nearby.moving` m/s holds the car if it is
/// within `nearby.radius` (its centre, less half its narrow side), or if at its speed it
/// is within `half_width` + half its narrow side of the road's line, no more than
/// `nearby.ahead` m along it from the car (further on: only coming onto it at least
/// `nearby.across` rad across it), at some time 0, step, ... up to `nearby.within` s. A
/// still thing never holds it: the planner passes it.
#[must_use]
pub fn moving_near(
    things: &[Seen],
    car: Car,
    front: f64,
    road: &[Point],
    half_width: f64,
    nearby: Nearby,
) -> f64 {
    let (cx, cy, yaw) = car;
    let (c, s) = (yaw.cos(), yaw.sin());
    // Python's int(): towards zero; never below 0 here.
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a count of steps: positive (step > 0), and `as` saturates; NaN gives 0"
    )]
    let steps = if nearby.step > 0.0 {
        (nearby.within / nearby.step + 1e-9) as usize
    } else {
        0
    };
    // m of the road left from the car's foot on it: what is left past `ahead` is beyond.
    let car_left = path_left(road, 0.0, 0.0).0;
    let total = py_sum(
        road.windows(2)
            .map(|w| hypot(w[1].0 - w[0].0, w[1].1 - w[0].1)),
    );
    // Whether a thing moving (vx, vy) where `left` m of the road are left goes across it
    // at least `nearby.across` rad.
    let steep = |left: f64, vx: f64, vy: f64| {
        if road.len() < 2 {
            return false;
        }
        let (_, _, hx, hy) = point_at(road, total - left);
        let sine = (hx * vy - hy * vx).abs() / hypot(vx, vy);
        py_min(1.0, sine).asin() >= nearby.across
    };
    let mut nearest = f64::INFINITY;
    for t in things.iter().filter(|t| hypot(t.vx, t.vy) >= nearby.moving) {
        let (dx, dy) = (t.x - cx, t.y - cy);
        let (px, py) = (c * dx + s * dy, -s * dx + c * dy);
        let (vx, vy) = (c * t.vx + s * t.vy, -s * t.vx + c * t.vy);
        let size = py_min(t.length, t.width) / 2.0;
        let gap = hypot(px - py_min(py_max(px, 0.0), front), py) - size;
        let lane = half_width + size;
        #[expect(clippy::cast_precision_loss, reason = "a step count, far below 2^52")]
        let on_road = |k: usize| {
            let k = k as f64;
            let (left, off) = path_left(road, px + vx * k * nearby.step, py + vy * k * nearby.step);
            off <= lane && (car_left - left <= nearby.ahead || steep(left, vx, vy))
        };
        if gap <= nearby.radius || (!road.is_empty() && (0..=steps).any(on_road)) {
            nearest = py_min(nearest, py_max(0.0, gap));
        }
    }
    nearest
}

/// How the oncoming lane is checked before a pass (`oncoming_near`). m/s, s, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Oncoming {
    /// m/s: what comes towards the car at least this fast is oncoming.
    pub moving: f64,
    /// m/s: the car's speed through the pass is taken as at least this (it may be standing).
    pub pass_speed: f64,
    /// s: the gap kept after the car is back in its lane before the thing gets there.
    pub margin: f64,
    /// m: a thing up to this far left of the road's line (past it: the other lane and its
    /// far side), or `right` right of it, its narrow side's half added, is in the way.
    pub left: f64,
    /// m: see `left`.
    pub right: f64,
    /// m: past the line's end, it runs on straight this far.
    pub reach: f64,
}

impl Default for Oncoming {
    fn default() -> Self {
        Oncoming {
            moving: 1.0,
            pass_speed: 1.0,
            margin: 2.0,
            left: 5.0,
            right: 1.0,
            reach: 60.0,
        }
    }
}

/// The point `along` m on a line (at least two points) and its heading there: (x, y, unit
/// x, unit y). Past either end, its end and that segment's heading.
fn point_at(line: &[Point], along: f64) -> (f64, f64, f64, f64) {
    let mut done = 0.0;
    let mut found = (line[0].0, line[0].1, 1.0, 0.0);
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let length = hypot(b.0 - a.0, b.1 - a.1);
        if length <= 0.0 {
            continue;
        }
        let (hx, hy) = ((b.0 - a.0) / length, (b.1 - a.1) / length);
        let t = py_min(py_max(along - done, 0.0), length);
        found = (a.0 + hx * t, a.1 + hy * t, hx, hy);
        if along <= done + length {
            break;
        }
        done += length;
    }
    found
}

/// Clouds a thing must have been seen in before its speed counts as settled (2 s at 10 Hz).
pub const SETTLED_CLOUDS: u32 = 20;

/// s a thing once counted as oncoming stays counted (`as_oncoming`'s `recent`).
pub const ONCOMING_KEEP: f64 = 5.0;

/// One thing as the oncoming check takes it (Ben, 19 Dec: "unsure = wait"), or none.
///
/// A pass must not begin before the car knows what the oncoming lane holds: the moving
/// hold counts a thing only once it has moved `MovingFor`'s settle, and a box that starts
/// towards the car is a few seconds above `Oncoming::moving` in the tracker's speed (21 Dec,
/// Ravensim: a pass begun earlier was 1.38 m out before the hold). So:
///
/// | the thing | taken as |
/// |---|---|
/// | sure to be moving | itself |
/// | coming towards the car faster than [`MOVING`], not yet sure | coming at `moving` at least |
/// | seen in fewer than [`SETTLED_CLOUDS`] clouds (its speed not settled) | coming at `moving` |
/// | counted in the last [`ONCOMING_KEEP`] s (`recent`) | coming at `moving` |
/// | anything else (parked, going away) | none |
///
/// `recent` keeps a thing counted through a dip in the tracker's speed: one dip let the
/// hold go for 3 s and the car crept 1.01 m out (21 Dec, Ravensim).
/// `yaw`: the car's heading (odom), "towards" is against it. `seen`: the clouds it was in.
#[must_use]
pub fn as_oncoming(
    t: &Seen,
    sure: bool,
    seen: u32,
    recent: bool,
    yaw: f64,
    check: &Oncoming,
) -> Option<Seen> {
    if sure {
        return Some(*t);
    }
    let (c, s) = (yaw.cos(), yaw.sin());
    let towards = -(c * t.vx + s * t.vy);
    if towards <= MOVING && seen >= SETTLED_CLOUDS && !recent {
        return None;
    }
    // Coming at the slowest speed the check counts, or faster if it already is.
    let speed = py_max(towards, check.moving);
    Some(Seen {
        vx: -c * speed,
        vy: -s * speed,
        ..*t
    })
}

/// The metres to the nearest oncoming thing that a pass would meet, or infinity
/// (`oncoming_near`).
///
/// `car`: (x, y, yaw) in odom, as the things are. `road`: the road ahead's line in
/// base_link, from the car; `stretch`: (m along it) where it is in the oncoming lane
/// (`lanes::pass_stretch`). A thing coming towards the car at least `moving` m/s, beside
/// the line (`left`, `right`; past its end, `reach` m more of it straight on) and no nearer
/// than where the pass starts, is met if it would reach
/// the pass's end before the car is back in its lane there and `margin` s more: the car
/// drives the pass at its speed, at least `pass_speed`.
#[must_use]
pub fn oncoming_near(
    things: &[Seen],
    car: Car,
    road: &[Point],
    stretch: (f64, f64),
    speed: f64,
    check: Oncoming,
) -> f64 {
    let (s0, s1) = stretch;
    let [.., a, b] = road else {
        return f64::INFINITY;
    };
    let last = hypot(b.0 - a.0, b.1 - a.1);
    if last <= 0.0 {
        return f64::INFINITY;
    }
    let (ux, uy) = ((b.0 - a.0) / last, (b.1 - a.1) / last);
    let mut line = road.to_vec();
    line.push((b.0 + ux * check.reach, b.1 + uy * check.reach));
    let total = path_left(&line, line[0].0, line[0].1).0;
    let (cx, cy, yaw) = car;
    let (c, s) = (yaw.cos(), yaw.sin());
    let clear = s1 / py_max(speed, check.pass_speed) + check.margin;
    let mut nearest = f64::INFINITY;
    for t in things {
        let (dx, dy) = (t.x - cx, t.y - cy);
        let (px, py) = (c * dx + s * dy, -s * dx + c * dy);
        let vx = c * t.vx + s * t.vy;
        if vx > -check.moving {
            continue;
        }
        let along = total - path_left(&line, px, py).0;
        // m left of the line (- right): across its heading at the thing's foot.
        let (fx, fy, hx, hy) = point_at(&line, along);
        let left = hx * (py - fy) - hy * (px - fx);
        let size = py_min(t.length, t.width) / 2.0;
        if left > check.left + size || left < -check.right - size || along < s0 || along >= total {
            continue;
        }
        if py_max(0.0, along - s1) / -vx < clear {
            nearest = py_min(nearest, along);
        }
    }
    nearest
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_long_hold_by_something_moving_turns_into_a_gap_rule() {
        let mut p = HoldPatience::new(10.0, 10.0, 1.0, 8.0);
        assert!(!p.update(0.0, true));
        // Held on and off (a person pacing): one episode.
        assert!(!p.update(5.0, false));
        assert!(!p.update(9.0, true));
        assert!(p.update(10.0, true));
        // The car goes on with the gap rule; a short clear keeps it.
        assert!(p.update(15.0, false));
        assert!(p.update(19.0, true));
        // Clear for `forget` s: the episode ends, the full rule is back.
        assert!(p.update(20.0, false));
        assert!(!p.update(30.0, false));
        assert!(!p.update(31.0, true));
        // A clock that went back starts again.
        assert!(!p.update(5.0, true));
        let rule = p.gap_rule(Nearby::default());
        assert!(close(rule.radius, 0.0) && close(rule.within, 1.0) && close(rule.ahead, 8.0));
        // Never tighter than asked: a shorter look stays.
        let short = Nearby {
            within: 0.5,
            ahead: 4.0,
            ..Nearby::default()
        };
        let rule = p.gap_rule(short);
        assert!(close(rule.within, 0.5) && close(rule.ahead, 4.0));
        // Infinite patience: never.
        let mut never = HoldPatience::new(f64::INFINITY, 10.0, 1.0, 8.0);
        assert!(!never.update(0.0, true) && !never.update(1e6, true));
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn path_left_and_along_until() {
        let path: Vec<Point> = (0..11).map(|x| (f64::from(x), 0.0)).collect();
        let (left, off) = path_left(&path, 3.2, 0.5);
        assert!(close(left, 6.8) && close(off, 0.5));
        assert!(close(along_until(&path, 3.0, 0.0, |x, _| x >= 7.5), 5.0));
        assert_eq!(along_until(&path, 3.0, 0.0, |_, _| false), f64::INFINITY);
        assert_eq!(path_left(&[], 0.0, 0.0), (f64::INFINITY, f64::INFINITY));
    }

    #[test]
    fn lane_ahead_finds_the_nearest_thing_in_the_lane() {
        let n = 360;
        let inc = 2.0 * std::f64::consts::PI / f64::from(n);
        let mut ranges = vec![f64::INFINITY; n as usize];
        ranges[0] = 8.0;
        ranges[90] = 1.0;
        ranges[5] = 6.0;
        let got = lane_ahead(&ranges, 0.0, inc, 2.0, 0.6, REACH);
        assert!(close(got, 6.0 * (5.0 * inc).cos()));
        let none = vec![f64::INFINITY; n as usize];
        assert_eq!(lane_ahead(&none, 0.0, inc, 2.0, 0.6, REACH), f64::INFINITY);
    }

    #[test]
    fn the_point_drivers_line_outranks_nav2s_plan() {
        let line = [(0.0, 0.0), (20.0, 0.0)];
        let plan = [(0.0, 0.0), (5.0, 5.0)];
        assert_eq!(active_plan(&line, &plan, true), (&line[..], Whose::Point));
        assert_eq!(active_plan(&[], &plan, true), (&plan[..], Whose::Nav));
        assert_eq!(active_plan(&[], &plan, false).1, Whose::Nobody);
        assert_eq!(active_plan(&[(1.0, 1.0)], &[], true).1, Whose::Nobody);
    }

    fn seen(x: f64, y: f64, vx: f64, vy: f64, size: f64) -> Seen {
        Seen {
            x,
            y,
            vx,
            vy,
            length: size,
            width: size,
        }
    }

    fn ahead(things: &[Seen], car: Car, speed: f64, crossing: Option<Crossing>) -> f64 {
        let lane = Lane {
            front: 1.8,
            half_width: 0.6,
            reach: REACH,
        };
        moving_ahead(things, car, lane, MOVING, speed, crossing)
    }

    #[test]
    fn moving_ahead_waits_for_what_moves_and_leaves_parked_things_to_the_planner() {
        let car = (10.0, 5.0, std::f64::consts::FRAC_PI_2);
        let walker = seen(10.3, 15.0, 0.8, 0.0, 0.5);
        let parked = seen(10.0, 9.0, 0.05, 0.0, 1.0);
        let beside = seen(14.0, 12.0, 1.0, 0.0, 0.5);
        let behind = seen(10.0, 2.0, 1.0, 0.0, 0.5);
        let c = Some(Crossing::default());
        assert!(close(
            ahead(&[walker, parked, beside, behind], car, 0.0, c),
            9.75
        ));
        assert_eq!(ahead(&[parked], car, 0.0, c), f64::INFINITY);
        let near = seen(10.0, 6.6, 0.5, 0.0, 0.6);
        assert!(close(ahead(&[near], car, 0.0, c), 1.8));
    }

    #[test]
    fn moving_ahead_counts_a_person_who_will_walk_into_the_lane_before_the_car_comes() {
        let car = (0.0, 0.0, 0.0);
        let c = Some(Crossing::default());
        let walker = seen(5.6, -3.4, 0.0, 0.8, 0.5);
        assert!(close(ahead(&[walker], car, 0.9, c), 5.35));
        assert_eq!(ahead(&[walker], car, 0.9, None), f64::INFINITY);
        let away = seen(5.6, -3.4, 0.0, -0.8, 0.5);
        let along = seen(5.6, -3.4, 1.2, 0.1, 0.5);
        assert_eq!(ahead(&[away, along], car, 0.9, c), f64::INFINITY);
        let left = seen(5.6, 3.4, 0.0, -0.8, 0.5);
        assert!(close(ahead(&[left], car, 0.9, c), 5.35));
        let slow = seen(20.0, -8.0, 0.0, 0.4, 0.5);
        assert_eq!(ahead(&[slow], car, 0.9, c), f64::INFINITY);
        let late = seen(4.0, -2.0, 0.0, 0.4, 0.5);
        let slack = Some(Crossing {
            slack: 1.0,
            ..Crossing::default()
        });
        assert_eq!(ahead(&[late], car, 2.0, slack), f64::INFINITY);
        assert!(close(ahead(&[walker], car, 0.0, c), 5.35));
    }

    #[test]
    fn a_thing_that_grows_as_it_comes_into_view_never_holds() {
        let mut sure = MovingFor::new(1.0, MOVING);
        for (now, size) in [(0.0, 0.8), (0.5, 3.0), (1.0, 4.5), (1.5, 6.0), (1.9, 6.2)] {
            let building = Seen {
                length: size,
                width: 1.0,
                ..seen(20.0, 12.0, 1.5, 0.0, 1.0)
            };
            assert!(sure.update(now, &[(9, false, building)]).is_empty());
        }
        for (now, size) in [(0.0, 0.5), (0.5, 0.8)] {
            let walker = Seen {
                length: size,
                width: 0.4,
                ..seen(5.0, -3.0, 0.0, 0.8, 0.5)
            };
            assert!(sure.update(now, &[(1, false, walker)]).is_empty());
        }
        let walker = Seen {
            length: 0.6,
            width: 0.4,
            ..seen(5.0, -3.0, 0.0, 0.8, 0.5)
        };
        assert_eq!(sure.update(1.0, &[(1, false, walker)]), [walker]);
    }

    #[test]
    fn a_thing_holds_only_once_it_has_moved_settle_s() {
        let mut sure = MovingFor::new(1.0, MOVING);
        let walker = seen(5.0, -3.0, 0.0, 0.8, 0.5);
        let boxed = seen(8.0, 0.0, 0.6, 0.0, 1.0);
        assert!(sure
            .update(0.0, &[(1, false, walker), (2, false, boxed)])
            .is_empty());
        let still = seen(8.0, 0.0, 0.05, 0.0, 1.0);
        assert!(sure
            .update(0.6, &[(1, false, walker), (2, false, still)])
            .is_empty());
        assert_eq!(
            sure.update(1.0, &[(1, false, walker), (2, false, boxed)]),
            [walker]
        );
        assert_eq!(
            sure.update(1.1, &[(1, true, walker), (3, true, boxed)]),
            [walker]
        );
        assert_eq!(
            sure.update(2.5, &[(1, true, walker), (3, true, boxed)]),
            [walker]
        );
        let halt = seen(5.0, -1.0, 0.0, 0.1, 0.5);
        assert!(sure.update(2.6, &[(1, false, halt)]).is_empty());
        assert!(sure.update(2.7, &[(1, false, walker)]).is_empty());
        assert_eq!(sure.update(3.7, &[(1, false, walker)]), [walker]);
    }

    #[test]
    fn moving_near_holds_for_what_moves_near_or_onto_the_road_and_passes_still_things() {
        let car = (0.0, 0.0, 0.0);
        let road: Vec<Point> = (0..80).map(|i| (0.5 * f64::from(i), 0.0)).collect();
        let near = |t: Seen| moving_near(&[t], car, 2.0, &road, 0.6, Nearby::default());
        let thing = |x, y, vx, vy, length, width| Seen {
            x,
            y,
            vx,
            vy,
            length,
            width,
        };
        // An oncoming car in the other lane; a person along the roadside 5 m away.
        assert!(close(
            near(thing(10.0, 3.5, -1.0, 0.0, 4.5, 1.8)),
            hypot(8.0, 3.5) - 0.9
        ));
        assert!(close(near(seen(1.0, -5.0, 1.0, 0.0, 0.5)), 4.75));
        // The parked box: never.
        assert_eq!(near(seen(8.0, 0.0, 0.1, 0.1, 1.0)), f64::INFINITY);
        // Cross traffic 25 m ahead, on the road in 1.5 s; away from it, or 5 s off: not.
        let cross = thing(25.0, -6.0, 0.0, 3.0, 4.5, 1.8);
        assert!(close(near(cross), hypot(23.0, 6.0) - 0.9));
        assert_eq!(near(thing(25.0, -6.0, 0.0, -3.0, 4.5, 1.8)), f64::INFINITY);
        assert_eq!(near(thing(25.0, -16.0, 0.0, 3.0, 4.5, 1.8)), f64::INFINITY);
        let no_road = moving_near(&[cross], car, 2.0, &[], 0.6, Nearby::default());
        assert_eq!(no_road, f64::INFINITY);
    }

    #[test]
    fn a_walker_alongside_far_up_a_skewed_road_does_not_hold_but_one_entering_near_does() {
        // Rung 7's 'parallel' false stop (15 Dec): the global pose 0.24 rad off at the
        // start swung the road ahead (map) right, across a walker 21 m out on the sidewalk
        // (odom). People's corridor is the road's first 10 m; the person stop has the rest.
        let car = (0.0, 0.0, 0.0);
        let road: Vec<Point> = (0..=60)
            .map(|i| {
                let s = 0.5 * f64::from(i);
                (s * 0.237_f64.cos(), -s * 0.237_f64.sin())
            })
            .collect();
        let person = Nearby {
            radius: 0.0,
            ahead: 10.0,
            ..Nearby::default()
        };
        let walker = Seen {
            x: 20.97,
            y: -3.95,
            vx: -1.24,
            vy: -0.05,
            length: 0.61,
            width: 0.68,
        };
        let near = |t: Seen, n: Nearby| moving_near(&[t], car, 1.72, &road, 0.6, n);
        assert!(near(
            walker,
            Nearby {
                radius: 0.0,
                ..Nearby::default()
            }
        )
        .is_finite());
        assert_eq!(near(walker, person), f64::INFINITY);
        // The same walker stepping onto the road 6 m ahead still holds the car.
        let crossing = Seen {
            x: 6.0,
            y: -3.0,
            vx: 0.0,
            vy: 1.2,
            ..walker
        };
        assert!(near(crossing, person).is_finite());
        // ... and one already in the road 4 m ahead, walking along it.
        let along = Seen {
            x: 4.0,
            y: -1.0,
            ..walker
        };
        assert!(near(along, person).is_finite());
        // Past 10 m, one crossing still holds it (sim-check --movers' cross traffic, an
        // unnamed box: a person by its name, 22 m out at 3 m/s; 19 Dec); on the gap rule,
        // not.
        let cross = Seen {
            x: 24.0,
            y: -10.0,
            vx: 0.0,
            vy: 3.0,
            length: 1.0,
            width: 1.0,
        };
        assert!(near(cross, person).is_finite());
        let gap = HoldPatience::new(10.0, 10.0, 1.0, 8.0).gap_rule(person);
        assert_eq!(near(cross, gap), f64::INFINITY);
        // Coming onto it at a slant under 45 degrees (13 degrees to this road), as the skewed
        // walker: the person stop's.
        let slant = Seen {
            y: -7.5,
            vx: -2.0,
            vy: 1.0,
            ..cross
        };
        assert_eq!(near(slant, person), f64::INFINITY);
        let whole_road = Nearby {
            ahead: f64::INFINITY,
            ..person
        };
        assert!(near(slant, whole_road).is_finite());
    }

    #[test]
    fn an_oncoming_car_holds_a_pass_it_would_meet_and_not_one_it_would_miss() {
        let road: Vec<Point> = (0..=60).map(|i| (f64::from(i), 0.0)).collect();
        let car = (0.0, 0.0, 0.0);
        let at = |x: f64, vx: f64| Seen {
            x,
            y: 0.5,
            vx,
            vy: 0.0,
            length: 4.0,
            width: 1.8,
        };
        let check = Oncoming::default();
        // The pass ends 20 m on: standing, 20 s at 1 m/s + 2 s. A car 50 m on at 5 m/s
        // reaches its end in 6 s: met. At 200 m on it would take 36 s: missed.
        let met = oncoming_near(&[at(50.0, -5.0)], car, &road, (8.0, 20.0), 0.0, check);
        assert!((met - 50.0).abs() < 1e-9, "{met}");
        let far = oncoming_near(&[at(200.0, -5.0)], car, &road, (8.0, 20.0), 0.0, check);
        assert!(far.is_infinite());
        // Going the car's way, standing, or behind where the pass starts: never met.
        for t in [at(30.0, 5.0), at(30.0, 0.0), at(5.0, -5.0)] {
            assert!(oncoming_near(&[t], car, &road, (8.0, 20.0), 0.0, check).is_infinite());
        }
        // Off to the side (another road): not in the lane.
        let side = Seen {
            y: 9.0,
            ..at(30.0, -5.0)
        };
        assert!(oncoming_near(&[side], car, &road, (8.0, 20.0), 0.0, check).is_infinite());
        // Faster through the pass, the gap is enough: 20 m at 4 m/s = 5 s + 2 s < 30 m / 4.
        let gap = oncoming_near(&[at(50.0, -1.0)], car, &road, (8.0, 20.0), 4.0, check);
        assert!(gap.is_infinite());
        // Past the line's end (a goal near), it runs on straight: still met. To the right
        // (the car's own side's verge): not the oncoming lane.
        let short: Vec<Point> = (0..=30).map(|i| (f64::from(i), 0.0)).collect();
        let met = oncoming_near(&[at(50.0, -5.0)], car, &short, (8.0, 20.0), 0.0, check);
        assert!((met - 50.0).abs() < 1e-9, "{met}");
        let right = Seen {
            y: -3.0,
            ..at(50.0, -5.0)
        };
        assert!(oncoming_near(&[right], car, &short, (8.0, 20.0), 0.0, check).is_infinite());
    }

    #[test]
    fn what_the_oncoming_check_is_unsure_of_counts_as_coming() {
        // The car heads +x; the oncoming lane's things come in -x.
        let check = Oncoming::default();
        let t = |vx: f64| Seen {
            x: 37.0,
            y: 3.5,
            vx,
            vy: 0.0,
            length: 1.0,
            width: 1.0,
        };
        // Sure to be moving: itself.
        assert_eq!(
            as_oncoming(&t(-0.5), true, 50, false, 0.0, &check),
            Some(t(-0.5))
        );
        // Starting towards the car (0.5 m/s in the tracker, under `moving`), not yet
        // sure: coming at `moving` (21 Dec, Ravensim: the box set off with the goal).
        let starting = as_oncoming(&t(-0.5), false, 50, false, 0.0, &check).expect("counted");
        assert!((starting.vx + check.moving).abs() < 1e-9, "{starting:?}");
        // Already faster: its own speed.
        let fast = as_oncoming(&t(-3.0), false, 50, false, 0.0, &check).expect("counted");
        assert!((fast.vx + 3.0).abs() < 1e-9);
        // Seen only briefly, standing: its speed not settled, so coming at `moving`.
        let young = as_oncoming(&t(0.0), false, SETTLED_CLOUDS - 1, false, 0.0, &check);
        assert!(young.is_some_and(|s| (s.vx + check.moving).abs() < 1e-9));
        // Settled and standing, or going the car's way: none.
        assert_eq!(
            as_oncoming(&t(0.0), false, SETTLED_CLOUDS, false, 0.0, &check),
            None
        );
        assert_eq!(as_oncoming(&t(2.0), false, 50, false, 0.0, &check), None);
        // Counted a moment ago, its speed now dipped: still coming at `moving`.
        let kept = as_oncoming(&t(0.0), false, 50, true, 0.0, &check);
        assert!(kept.is_some_and(|s| (s.vx + check.moving).abs() < 1e-9));
        // The car heading +y: "towards" is -y.
        let turned = Seen {
            vx: 0.0,
            vy: -0.5,
            ..t(0.0)
        };
        let s = as_oncoming(
            &turned,
            false,
            50,
            false,
            std::f64::consts::FRAC_PI_2,
            &check,
        );
        assert!(s.is_some_and(|s| (s.vy + check.moving).abs() < 1e-9 && s.vx.abs() < 1e-9));
        // And the pass then waits: the starting box 37 m on meets a pass ending 28 m on.
        let road: Vec<Point> = (0..=40).map(|i| (f64::from(i), 0.0)).collect();
        let met = oncoming_near(&[starting], (0.0, 0.0, 0.0), &road, (8.0, 28.0), 0.0, check);
        assert!(met.is_finite(), "{met}");
    }
}
