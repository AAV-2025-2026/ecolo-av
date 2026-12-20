//! A small tracker: one constant-velocity Kalman filter per thing.
//!
//! AB3DMOT's finding (Weng et al., 2020): a plain Kalman filter per object and a simple
//! association is a strong baseline. Each thing's state is where it is and how fast it
//! moves over the ground, in odom:
//!
//! ```text
//! state  [x, y, vx, vy]          predict   x += vx dt, y += vy dt  (speed kept)
//! lidar  measures x, y           radar     measures the speed along its ray
//! ```
//!
//! Association is greedy nearest first inside a gate: the closest (thing, group) pair is
//! matched, then the next closest, until none is closer than `gate`. A group nobody
//! claims starts a new thing; a thing nobody saw coasts on its speed.
//!
//! Each pair must also pass three checks (TODO 222: a row of thin posts became things
//! moving 1.5-11 m/s, the match hopping from post to post):
//!
//! | Check | A pair is refused when |
//! |---|---|
//! | where it should be | its Mahalanobis distance² is over `gate_chi2` (9.21: 99 %, two dimensions) |
//! | its speed, if small | a thing and group both no wider than `small_size` would have moved faster than `small_speed` since last seen, give or take `small_slack` m |
//! | its shape | the footprints differ by more than `shape_ratio` times and by more than `shape_slack` m |
//!
//! Memory: a thing seen `confirm` times is kept, coasting on its speed (parked when slower
//! than `still_speed`), for `keep` s after it was last seen; `keep_blind` s inside
//! `blind_range` m of the car, where the lidar can't see it. A thing seen fewer times is
//! dropped after `keep_tentative` s.
//!
//! A speed is foretold only on evidence (17 Dec, `pixi run perception`: pieces of a parked
//! car slid as more of it came into view, then coasted away at 1.5-3 m/s for 3 s):
//!
//! | Unseen, a thing | When |
//! |---|---|
//! | stops (taken as parked) | at its last sighting its speed was not told apart from 0: vᵀ P_v⁻¹ v under `moving_chi2` |
//! | moving is dropped | unseen longer than `mover_keep_ratio` × the time it was followed (`keep` at most), outside the blind zone |
//!
//! A thing coming into view is no motion (19 Dec, TODO 0.8 row 5: a long wall's middle
//! slid along itself as more of it was seen, and its filter learnt a speed). Where a
//! group is more than `grow_slack` longer or shorter (or wider, narrower) than its thing,
//! the edge that moved least holds the thing: its middle shifts by half what the outline
//! grew or lost, without a speed, and the filter measures the place that edge says.
//!
//! ```text
//! thing   |=====|            the near end holds: what grew is more of it in view
//! group   |=========|  ──►   measured: the near end + half the new length, not the middle
//! ```

use std::cmp::Ordering;

use ego_core::hypot;
use nalgebra::{Matrix2, Matrix4, RowVector4, SMatrix, Vector2, Vector4};

use crate::{
    groups::Group,
    memory::{inherit, Lost, Memory, MemoryShape},
    UNKNOWN,
};

/// The tracker's settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackerShape {
    /// m: a group farther than this from a thing is another thing.
    pub gate: f64,
    /// m: one sigma, a group's middle as the lidar sees it.
    pub position_noise: f64,
    /// m/s²: one sigma, how hard a thing may change its speed.
    pub accel_noise: f64,
    /// m/s: one sigma, the radar's speed along its ray.
    pub radar_noise: f64,
    /// m: a radar cluster this close to a thing gives it a speed.
    pub radar_gate: f64,
    /// Times seen before a thing is kept through gaps.
    pub confirm: u32,
    /// s: a confirmed thing stays this long unseen.
    pub keep: f64,
    /// s: ... and this long while it is inside `blind_range`.
    pub keep_blind: f64,
    /// m from the car: where the lidar can't see low.
    pub blind_range: f64,
    /// s: a thing seen fewer than `confirm` times.
    pub keep_tentative: f64,
    /// m/s: how little a new thing's speed is known.
    pub start_speed_sigma: f64,
    /// m/s: an unseen thing slower than this is taken as parked.
    pub still_speed: f64,
    /// Mahalanobis distance², over: not this thing (99 %, 2 dof).
    pub gate_chi2: f64,
    /// A footprint this many times larger or smaller ...
    pub shape_ratio: f64,
    /// m: ... and this much: another thing.
    pub shape_slack: f64,
    /// m: a thing no wider is small (a post, a person) ...
    pub small_size: f64,
    /// m/s: ... and never moves faster than this.
    pub small_speed: f64,
    /// m: a small thing's middle may wander this much a look.
    pub small_slack: f64,
    /// An unseen thing keeps its speed only when the speed is this sure: its
    /// Mahalanobis distance² from standing still (vx, vy against their covariance) is
    /// over this (9.21: 99 %, 2 dof). Under it, the speed may be only the middle of a
    /// half-seen thing sliding as more of it comes into view.
    pub moving_chi2: f64,
    /// A thing moving unseen is kept no longer than this many times as long as it was
    /// followed (and `keep` at most): a speed from a few looks is not foretold for 3 s.
    pub mover_keep_ratio: f64,
    /// m: a group this much longer or shorter (or wider, narrower) than its thing came
    /// into view or went out of it: the edge that moved least holds the thing, and only
    /// that edge's move is measured (infinity: the group's middle, always).
    pub grow_slack: f64,
    /// When a move is real, and when a new thing takes a lost one's memory (TODO 0.8 5e).
    pub memory: MemoryShape,
}

impl Default for TrackerShape {
    fn default() -> Self {
        Self {
            gate: 2.0,
            position_noise: 0.15,
            accel_noise: 1.5,
            radar_noise: 0.3,
            radar_gate: 2.0,
            confirm: 3,
            keep: 3.0,
            keep_blind: 30.0,
            blind_range: 4.0,
            keep_tentative: 0.3,
            start_speed_sigma: 3.0,
            still_speed: 0.5,
            gate_chi2: 9.21,
            shape_ratio: 2.5,
            shape_slack: 0.6,
            small_size: 0.8,
            small_speed: 3.5,
            small_slack: 0.3,
            moving_chi2: 9.21,
            mover_keep_ratio: 1.0,
            grow_slack: 0.3,
            memory: MemoryShape::default(),
        }
    }
}

/// One thing, followed.
#[derive(Clone, Debug, PartialEq)]
pub struct Track {
    /// Kept while it is listed.
    pub id: u32,
    /// [x, y, vx, vy] in odom (m, m/s).
    pub x: Vector4<f64>,
    /// Its covariance.
    pub p: Matrix4<f64>,
    /// m along x (odom).
    pub length: f64,
    /// m along y.
    pub width: f64,
    /// m.
    pub height: f64,
    /// s: when it was first in a cloud.
    pub first_seen: f64,
    /// s: when it was last in a cloud.
    pub last_seen: f64,
    /// Times seen.
    pub seen: u32,
    /// The radar gave its speed.
    pub radar: bool,
    /// Not in the last cloud: moved on its speed.
    pub coasting: bool,
    /// At its last sighting its speed was told apart from standing still
    /// ([`TrackerShape::moving_chi2`]): only then does it keep moving unseen.
    pub speed_sure: bool,
    /// Its name from the cameras, or [`UNKNOWN`].
    pub kind: String,
    /// Has it really moved, how long it has stood, its last name (TODO 0.8 5e).
    pub memory: Memory,
}

impl Track {
    /// m: one sigma of where it is (the mean of x's and y's variances).
    #[must_use]
    pub fn position_sigma(&self) -> f64 {
        ((self.p[(0, 0)] + self.p[(1, 1)]) / 2.0).max(0.0).sqrt()
    }

    /// 0..1: how often it was seen (up to 2 × confirm), less as it goes unseen.
    #[must_use]
    pub fn confidence(&self, now: f64, shape: &TrackerShape) -> f64 {
        let seen = (f64::from(self.seen) / (2.0 * f64::from(shape.confirm))).min(1.0);
        let unseen = (now - self.last_seen).max(0.0);
        seen * (1.0 - unseen / shape.keep_blind).max(0.0)
    }

    /// Where it will be `dt` s on, at its speed.
    fn moved(&self, dt: f64) -> [f64; 2] {
        [self.x[0] + self.x[2] * dt, self.x[1] + self.x[3] * dt]
    }

    /// As a thing lost: where and when it was last seen, its state being at `state_at`.
    fn lost(&self, state_at: f64) -> Lost {
        Lost {
            at_time: self.last_seen,
            at: self.moved(-(state_at - self.last_seen).max(0.0)),
            velocity: [self.x[2], self.x[3]],
            memory: self.memory.clone(),
        }
    }
}

/// The state and covariance moved on by `dt` (s) at constant speed (white acceleration
/// noise: the discrete constant-velocity model).
#[must_use]
pub fn predict(
    x: &Vector4<f64>,
    p: &Matrix4<f64>,
    dt: f64,
    accel_noise: f64,
) -> (Vector4<f64>, Matrix4<f64>) {
    let mut f = Matrix4::identity();
    f[(0, 2)] = dt;
    f[(1, 3)] = dt;
    let a2 = accel_noise.powf(2.0);
    let (q00, q01, q11) = (
        dt.powf(4.0) / 4.0 * a2,
        dt.powf(3.0) / 2.0 * a2,
        dt.powf(2.0) * a2,
    );
    let mut q = Matrix4::zeros();
    for (a, b) in [(0, 2), (1, 3)] {
        q[(a, a)] = q00;
        q[(a, b)] = q01;
        q[(b, a)] = q01;
        q[(b, b)] = q11;
    }
    (f * x, f * p * f.transpose() + q)
}

/// The state and covariance after a linear measurement `z = h x` (noise `r`); `None` if
/// the innovation's covariance can't be inverted. Joseph's form: stays symmetric and
/// positive.
fn update<const M: usize>(
    x: &Vector4<f64>,
    p: &Matrix4<f64>,
    z: &SMatrix<f64, M, 1>,
    h: &SMatrix<f64, M, 4>,
    r: &SMatrix<f64, M, M>,
) -> Option<(Vector4<f64>, Matrix4<f64>)> {
    let s = h * p * h.transpose() + r;
    let k = p * h.transpose() * s.try_inverse()?;
    let x = x + k * (z - h * x);
    let i_kh = Matrix4::identity() - k * h;
    Some((x, i_kh * p * i_kh.transpose() + k * r * k.transpose()))
}

/// One radar cluster, in odom: where, and its speed over the ground along the ray.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadarCluster {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// The unit vector from the radar to the cluster, in odom.
    pub ray_x: f64,
    /// See `ray_x`.
    pub ray_y: f64,
    /// m/s over the ground along the ray (+ away from the radar).
    pub speed: f64,
}

/// A radar speed over the ground along its ray, from the speed it measured.
///
/// The radar measures ray · (v_thing − v_car) (negative while closing); adding ray · v_car
/// leaves ray · v_thing. The car's turning is left out, as the radar stand-in leaves it.
#[must_use]
pub fn ground_radial_speed(measured: f64, ray: [f64; 2], car_velocity: [f64; 2]) -> f64 {
    measured + ray[0] * car_velocity[0] + ray[1] * car_velocity[1]
}

/// Every thing near the car, in odom.
#[derive(Clone, Debug)]
pub struct Tracker {
    /// Its settings.
    pub shape: TrackerShape,
    /// The things, the oldest first.
    pub tracks: Vec<Track>,
    /// s: the last cloud's stamp, `None` before the first.
    pub time: Option<f64>,
    /// Things dropped in the last `memory.inherit_for` s: a new one in a lost one's
    /// place takes its memory.
    pub lost: Vec<Lost>,
    next_id: u32,
}

impl Tracker {
    /// No things yet.
    #[must_use]
    pub fn new(shape: TrackerShape) -> Self {
        Self {
            shape,
            tracks: Vec::new(),
            time: None,
            lost: Vec::new(),
            next_id: 1,
        }
    }

    /// Take one cloud's groups (in odom) seen at `now` (s), the car at `car` (x, y, odom).
    ///
    /// A cloud older than the last is dropped: a Kalman filter can't go back in time.
    pub fn step(&mut self, now: f64, groups: &[Group], car: [f64; 2]) {
        if self.time.is_some_and(|t| now < t) {
            return;
        }
        self.advance(now);
        let sh = self.shape;
        let r = Matrix2::identity() * sh.position_noise.powf(2.0);
        let h = position_h();
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (ti, t) in self.tracks.iter().enumerate() {
            for (gi, g) in groups.iter().enumerate() {
                if self.fits(t, g, &h, &r, now) {
                    pairs.push((hypot(t.x[0] - g.x, t.x[1] - g.y), ti, gi));
                }
            }
        }
        pairs.sort_by(|a, b| {
            a.0.partial_cmp(&b.0)
                .unwrap_or(Ordering::Equal)
                .then(a.1.cmp(&b.1))
                .then(a.2.cmp(&b.2))
        });
        let mut used_t = vec![false; self.tracks.len()];
        let mut used_g = vec![false; groups.len()];
        for (distance, ti, gi) in pairs {
            if distance > sh.gate {
                break;
            }
            if used_t[ti] || used_g[gi] {
                continue;
            }
            used_t[ti] = true;
            used_g[gi] = true;
            let (t, g) = (&mut self.tracks[ti], &groups[gi]);
            // The outline: a little of each new look, so a half-seen side doesn't jump it.
            let length = t.length + 0.3 * (g.length - t.length);
            let width = t.width + 0.3 * (g.width - t.width);
            let along_x = Edges::of(t.x[0], t.length, g.x, g.length).held(length, sh.grow_slack);
            let along_y = Edges::of(t.x[1], t.width, g.y, g.width).held(width, sh.grow_slack);
            t.x[0] += along_x.shift;
            t.x[1] += along_y.shift;
            let z = Vector2::new(along_x.measured, along_y.measured);
            if let Some((x, p)) = update(&t.x, &t.p, &z, &h, &r) {
                (t.x, t.p) = (x, p);
            }
            (t.length, t.width) = (length, width);
            t.height = g.height.max(0.7 * t.height + 0.3 * g.height);
            t.last_seen = now;
            t.seen += 1;
            t.coasting = false;
            t.speed_sure = speed_known(t, sh.moving_chi2);
            t.memory.look(
                now,
                [t.x[0], t.x[1]],
                [t.x[2], t.x[3]],
                t.speed_sure,
                &sh.memory,
            );
        }
        for (t, _) in self.tracks.iter_mut().zip(&used_t).filter(|(_, &u)| !u) {
            t.coasting = true;
            // The lidar's view of a parked thing shifts as the car moves, which reads as a
            // little speed; coasting on it would walk the thing away.
            if hypot(t.x[2], t.x[3]) < sh.still_speed || !t.speed_sure {
                t.x[2] = 0.0;
                t.x[3] = 0.0;
                // Parked, its speed known to be about 0 (TODO 222): otherwise the
                // uncertainty grows while unseen until a neighbour fits its gate.
                if t.seen >= sh.confirm {
                    let mut p = Matrix4::zeros();
                    p.fixed_view_mut::<2, 2>(0, 0)
                        .copy_from(&t.p.fixed_view::<2, 2>(0, 0));
                    p[(2, 2)] = (0.5 * sh.still_speed).powf(2.0);
                    p[(3, 3)] = p[(2, 2)];
                    t.p = p;
                }
            }
        }
        for (g, _) in groups.iter().zip(&used_g).filter(|(_, &u)| !u) {
            let track = self.start(g, now);
            self.tracks.push(track);
        }
        self.expire(now, car);
    }

    /// Give each thing its name: `name(track)` (the cameras' hook, Q22).
    pub fn rename(&mut self, mut name: impl FnMut(&Track) -> String) {
        for t in &mut self.tracks {
            t.kind = name(t);
            t.memory.name(&t.kind);
        }
    }

    /// Whether group `g` may be thing `t`: where it should be, a like shape.
    fn fits(
        &self,
        t: &Track,
        g: &Group,
        h: &SMatrix<f64, 2, 4>,
        r: &Matrix2<f64>,
        now: f64,
    ) -> bool {
        let sh = &self.shape;
        let nu = Vector2::new(g.x - t.x[0], g.y - t.x[1]);
        let s = h * t.p * h.transpose() + r;
        match s.lu().solve(&nu) {
            Some(solved) if nu.dot(&solved) <= sh.gate_chi2 => {}
            _ => return false,
        }
        let (mine, its) = (t.length.max(t.width), g.length.max(g.width));
        if mine.max(its) <= sh.small_size {
            // From where it was last seen: the prediction has already moved it on.
            let since = (now - t.last_seen).max(0.0);
            let seen_at = t.moved(-since);
            let moved = hypot(g.x - seen_at[0], g.y - seen_at[1]);
            if moved > sh.small_speed * since + sh.small_slack {
                return false;
            }
        }
        let (bigger, smaller) = (mine.max(its), mine.min(its).max(1e-3));
        bigger / smaller <= sh.shape_ratio || bigger - smaller <= sh.shape_slack
    }

    /// Give each nearest confirmed thing within `radar_gate` its radar speed along the ray.
    pub fn radar(&mut self, now: f64, clusters: &[RadarCluster]) {
        let Some(time) = self.time else {
            return;
        };
        let sh = self.shape;
        let r = SMatrix::<f64, 1, 1>::new(sh.radar_noise.powf(2.0));
        let dt = (now - time).max(0.0);
        for c in clusters {
            // The last of the nearest wins a tie, as the Python's `<=`.
            let mut best: Option<usize> = None;
            let mut best_d = sh.radar_gate;
            for (i, t) in self.tracks.iter().enumerate() {
                if t.seen < sh.confirm {
                    continue;
                }
                let at = t.moved(dt);
                let d = hypot(at[0] - c.x, at[1] - c.y);
                if d <= best_d {
                    best = Some(i);
                    best_d = d;
                }
            }
            if let Some(t) = best.map(|i| &mut self.tracks[i]) {
                let h = RowVector4::new(0.0, 0.0, c.ray_x, c.ray_y);
                let z = SMatrix::<f64, 1, 1>::new(c.speed);
                if let Some((x, p)) = update(&t.x, &t.p, &z, &h, &r) {
                    (t.x, t.p) = (x, p);
                }
                t.radar = true;
            }
        }
    }

    /// Drop the things unseen for too long (the blind zone remembers longer).
    pub fn expire(&mut self, now: f64, car: [f64; 2]) {
        let sh = self.shape;
        let dt = (now - self.time.unwrap_or(now)).max(0.0);
        let before = std::mem::take(&mut self.tracks);
        let (kept, dropped): (Vec<Track>, Vec<Track>) = before.into_iter().partition(|t| {
            let unseen = now - t.last_seen;
            if t.seen < sh.confirm {
                return unseen <= sh.keep_tentative;
            }
            let at = t.moved(dt);
            if hypot(at[0] - car[0], at[1] - car[1]) <= sh.blind_range {
                unseen <= sh.keep_blind
            } else if hypot(t.x[2], t.x[3]) >= sh.still_speed {
                let followed = (t.last_seen - t.first_seen) * sh.mover_keep_ratio;
                unseen <= sh.keep.min(followed.max(sh.keep_tentative))
            } else {
                unseen <= sh.keep
            }
        });
        self.tracks = kept;
        let state_at = self.time.unwrap_or(now);
        self.lost.extend(
            dropped
                .into_iter()
                .filter(|t| t.seen >= sh.confirm)
                .map(|t| t.lost(state_at)),
        );
        self.lost
            .retain(|l| now - l.at_time <= sh.memory.inherit_for);
    }

    /// The confirmed things as they will be at `now`, without changing the tracker.
    ///
    /// The places move on their speed from the last cloud: the list a screen or planner
    /// reads between clouds.
    #[must_use]
    pub fn at(&self, now: f64) -> Vec<Track> {
        let dt = self.time.map_or(0.0, |t| (now - t).max(0.0));
        self.tracks
            .iter()
            .filter(|t| t.seen >= self.shape.confirm)
            .map(|t| {
                let (x, p) = if dt > 0.0 {
                    self.predict_track(t, dt)
                } else {
                    (t.x, t.p)
                };
                Track {
                    x,
                    p,
                    coasting: t.coasting || dt > 0.5,
                    ..t.clone()
                }
            })
            .collect()
    }

    fn advance(&mut self, now: f64) {
        if let Some(time) = self.time {
            let dt = now - time;
            if dt > 0.0 {
                for i in 0..self.tracks.len() {
                    let moved = self.predict_track(&self.tracks[i], dt);
                    (self.tracks[i].x, self.tracks[i].p) = moved;
                }
            }
        }
        self.time = Some(now);
    }

    /// `t` moved on `dt` s at constant speed.
    pub(crate) fn predict_track(&self, t: &Track, dt: f64) -> (Vector4<f64>, Matrix4<f64>) {
        predict(&t.x, &t.p, dt, self.shape.accel_noise)
    }

    fn start(&mut self, g: &Group, now: f64) -> Track {
        let sh = &self.shape;
        let (pos, speed) = (sh.position_noise.powf(2.0), sh.start_speed_sigma.powf(2.0));
        // In a lost (or unseen) thing's place: its memory (seen behind something, found
        // again as a new thing).
        // Unseen ones too, from where they were last seen: a car stopped behind something.
        let unseen: Vec<Lost> = self
            .tracks
            .iter()
            .filter(|t| t.coasting && t.seen >= sh.confirm)
            .map(|t| t.lost(now))
            .collect();
        let memory = inherit(
            [g.x, g.y],
            now,
            self.lost.iter().chain(&unseen),
            sh.still_speed,
            &sh.memory,
        )
        .unwrap_or_else(|| Memory::new(now));
        let track = Track {
            id: self.next_id,
            x: Vector4::new(g.x, g.y, 0.0, 0.0),
            p: Matrix4::from_diagonal(&Vector4::new(pos, pos, speed, speed)),
            length: g.length,
            width: g.width,
            height: g.height,
            first_seen: now,
            last_seen: now,
            seen: 1,
            radar: false,
            coasting: false,
            speed_sure: false,
            kind: UNKNOWN.to_string(),
            memory,
        };
        self.next_id += 1;
        track
    }
}

impl Default for Tracker {
    /// No things, the default settings.
    fn default() -> Self {
        Self::new(TrackerShape::default())
    }
}

/// One axis of a thing's outline and of the group matched to it: middles and sizes (m).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Edges {
    middle: f64,
    size: f64,
    seen_middle: f64,
    seen_size: f64,
}

/// What one axis of a look does to its thing.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Held {
    /// m: the thing's middle moved by this before the filter sees the look (no speed).
    shift: f64,
    /// m: the place the filter measures.
    measured: f64,
}

impl Edges {
    fn of(middle: f64, size: f64, seen_middle: f64, seen_size: f64) -> Self {
        Self {
            middle,
            size,
            seen_middle,
            seen_size,
        }
    }

    /// The look on this axis, the thing's size becoming `size`: grown or shrunk by more
    /// than `slack`, the edge that moved least holds it; else the group's middle as it is.
    fn held(self, size: f64, slack: f64) -> Held {
        if (self.seen_size - self.size).abs() <= slack {
            return Held {
                shift: 0.0,
                measured: self.seen_middle,
            };
        }
        let low = (self.seen_middle - self.seen_size / 2.0) - (self.middle - self.size / 2.0);
        let high = (self.seen_middle + self.seen_size / 2.0) - (self.middle + self.size / 2.0);
        let half = (size - self.size) / 2.0;
        if low.abs() <= high.abs() {
            Held {
                shift: half,
                measured: self.seen_middle - self.seen_size / 2.0 + size / 2.0,
            }
        } else {
            Held {
                shift: -half,
                measured: self.seen_middle + self.seen_size / 2.0 - size / 2.0,
            }
        }
    }
}

/// Whether `t`'s speed is told apart from standing still: vᵀ P_v⁻¹ v over `chi2`.
fn speed_known(t: &Track, chi2: f64) -> bool {
    let v = Vector2::new(t.x[2], t.x[3]);
    let p = t.p.fixed_view::<2, 2>(2, 2).into_owned();
    p.lu().solve(&v).is_some_and(|solved| v.dot(&solved) > chi2)
}

/// The lidar's measurement: x and y of the state.
fn position_h() -> SMatrix<f64, 2, 4> {
    SMatrix::<f64, 2, 4>::new(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0)
}
