//! The Monitor (the Car tab; TODO 0.8 5j, Ben 20 Dec: "something you can just see what all
//! the sensors and actuators are doing"): one car's actuators, motion and sensors, live.
//! No ROS here: `monitor_ros` hands each message in ([`Monitor::hear`]); the server asks
//! for the page's part ([`Monitor::view`]) and for a camera's picture.
//!
//! | Part | Lines | From |
//! |---|---|---|
//! | actuators | `steer_asked`, `steer`, `throttle_asked`, `throttle`, `brake_asked`, `brake` | `/vehicle/steering`, `/vehicle/throttle`, `/vehicle/brake` (command, measured) |
//! | | `speed_asked`, `speed` | `/ego/actuator_cmd` (ego's speed, within the car's limits); the local EKF's forward speed |
//! | motion | `accel_x`.. `accel_z`, `gyro_x`.. `gyro_z` | the IMU |
//! | | `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr` | `/vehicle/wheels` |
//! | | `yaw_rate` | the local EKF's turn rate |
//! | | `pitch`, `roll`, `pred_pitch`, `pred_roll` | the level body's status (the springs' line with `body_springs`) |
//! | sensors | `gps_sigma`, `lidar_points`, `lidar_hz`, `radar_targets`, `radar_hz`, `battery_v` | the GPS fix, the clouds' sizes and rates, the battery |
//!
//! Lightness: it runs only while a browser asks ([`KEEP`] after the last ask its
//! subscriptions go and it starts again empty); at most one point a line every [`STEP`] s;
//! a first load gets the window thinned to [`MAX_POINTS`] a line (each bucket's lowest and
//! highest, so a spike stays), then only what is new (`since`).
//!
//! Read only: nothing here can send anything to the car.

use std::{
    collections::{BTreeMap, VecDeque},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use hud_core::{
    gps::{Fix, FixKind},
    state::Battery,
};
use serde::Serialize;

use crate::watch::{BodyStatus, BodyView, Lines};

/// s: the longest window kept (2 min).
pub const SPAN: f64 = 120.0;
/// s: one point a line at most this often.
pub const STEP: f64 = 0.1;
/// Points a line on a first load, at most.
pub const MAX_POINTS: usize = 300;
/// How long the Monitor runs after the last browser asked.
pub const KEEP: Duration = Duration::from_secs(10);
/// News older than this shows as quiet.
pub const FRESH: Duration = Duration::from_secs(2);
/// Rates are counted over this.
const RATE_OVER: Duration = Duration::from_secs(2);
/// One camera picture each this often, at most.
pub const PICTURE_EVERY: Duration = Duration::from_secs(1);
/// s: how far back an actuator is judged, at least.
const LOOK: f64 = 3.0;

/// The cameras the Monitor looks for (the contract's).
pub const CAMERAS: [&str; 3] = ["front_left", "front_right", "rear"];

/// The time windows the page offers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Window {
    /// 10 s.
    Short,
    /// 30 s.
    #[default]
    Mid,
    /// 2 min.
    Long,
}

impl Window {
    /// Its length, s.
    #[must_use]
    pub fn secs(self) -> f64 {
        match self {
            Self::Short => 10.0,
            Self::Mid => 30.0,
            Self::Long => SPAN,
        }
    }

    /// From the page's `window=` (10, 30 or 120); anything else is 30 s.
    #[must_use]
    pub fn from_query(text: &str) -> Self {
        match text.trim() {
            "10" => Self::Short,
            "120" => Self::Long,
            _ => Self::Mid,
        }
    }
}

/// What a browser asks of `/api/monitor`: `window=10|30|120`, `since=<id>:<s>` (only
/// what is new since then), `pictures=0` (compact mode: no camera pictures).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Ask {
    pub window: Window,
    pub since: Option<(u64, f64)>,
    pub pictures: bool,
}

impl Ask {
    /// From the query string; anything unreadable is left at its default.
    #[must_use]
    pub fn from_query(query: Option<&str>) -> Self {
        let mut ask = Self {
            pictures: true,
            ..Self::default()
        };
        for pair in query.unwrap_or("").split('&') {
            match pair.split_once('=') {
                Some(("window", w)) => ask.window = Window::from_query(w),
                Some(("since", s)) => {
                    ask.since = s
                        .replace("%3A", ":")
                        .split_once(':')
                        .and_then(|(id, t)| Some((id.parse().ok()?, t.parse().ok()?)))
                        .filter(|(_, t): &(u64, f64)| t.is_finite());
                }
                Some(("pictures", p)) => ask.pictures = p != "0",
                _ => {}
            }
        }
        ask
    }
}

/// A camera's name from `name=`, if it is one the Monitor looks for.
#[must_use]
pub fn query_camera(query: Option<&str>) -> Option<&'static str> {
    let name = query?.split('&').find_map(|p| p.strip_prefix("name="))?;
    CAMERAS.iter().copied().find(|c| *c == name)
}

/// An actuator the Monitor judges, asked against actual.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Actuator {
    Steering,
    Throttle,
    Brake,
    Speed,
}

impl Actuator {
    pub const ALL: [Self; 4] = [Self::Steering, Self::Throttle, Self::Brake, Self::Speed];

    /// Its lines: asked, actual.
    #[must_use]
    pub fn lines(self) -> (&'static str, &'static str) {
        match self {
            Self::Steering => ("steer_asked", "steer"),
            Self::Throttle => ("throttle_asked", "throttle"),
            Self::Brake => ("brake_asked", "brake"),
            Self::Speed => ("speed_asked", "speed"),
        }
    }

    /// Its name on the page.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Steering => "steering",
            Self::Throttle => "throttle",
            Self::Brake => "brake",
            Self::Speed => "speed",
        }
    }

    /// Its unit.
    #[must_use]
    pub fn unit(self) -> &'static str {
        match self {
            Self::Steering => "rad",
            Self::Throttle | Self::Brake => "0-1",
            Self::Speed => "m/s",
        }
    }

    /// s: off by more than its tolerance this long is LAGGING (or STUCK). The speed gets
    /// longer: ego ramps it within the car's acceleration limit.
    #[must_use]
    pub fn lag_after(self) -> f64 {
        match self {
            Self::Steering | Self::Throttle | Self::Brake => 0.6,
            Self::Speed => 5.0,
        }
    }

    /// How far actual may sit from asked and still be following.
    #[must_use]
    pub fn tolerance(self) -> f64 {
        match self {
            Self::Steering => 0.05,
            Self::Throttle | Self::Brake => 0.1,
            Self::Speed => 0.3,
        }
    }
}

/// Does an actuator do what it is asked?
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum Follows {
    /// Within its tolerance, or catching up on a fresh change.
    Ok,
    /// Off by more than its tolerance for a while, but moving.
    Lagging,
    /// Off by more than its tolerance and not moving.
    Stuck,
    /// Asked, but nothing measured.
    NoFeedback,
    /// Measured, but nothing asked (the car's spine decides throttle and brake itself).
    ActualOnly,
    /// Neither heard lately.
    Quiet,
}

/// Judges one actuator: `asked` and `actual` as (s, value), oldest first, `now` on the same
/// clock; off by more than `tol` for `lag_after` s is LAGGING, or STUCK if it isn't moving.
/// Its verdict and why, in words.
#[must_use]
pub fn judge(
    asked: &[(f64, f64)],
    actual: &[(f64, f64)],
    now: f64,
    tol: f64,
    lag_after: f64,
) -> (Follows, String) {
    let look = LOOK.max(2.0 * lag_after);
    let recent = |l: &[(f64, f64)]| -> Vec<(f64, f64)> {
        let quiet = l.last().is_none_or(|(t, _)| now - t > LOOK);
        if quiet {
            return Vec::new();
        }
        l.iter().copied().filter(|(t, _)| now - t <= look).collect()
    };
    let (asked, actual) = (recent(asked), recent(actual));
    match (asked.last(), actual.last()) {
        (None, None) => return (Follows::Quiet, format!("nothing heard in {LOOK} s")),
        (Some(&(_, a)), None) => {
            return (
                Follows::NoFeedback,
                format!("asked {a:.2}, nothing measured"),
            )
        }
        (None, Some(&(_, v))) => return (Follows::ActualOnly, format!("{v:.2}, nothing asked")),
        (Some(_), Some(_)) => {}
    }
    // The error at each measured point, against the last asked at or before it.
    let asked_at = |t: f64| {
        asked
            .iter()
            .take_while(|(ta, _)| *ta <= t)
            .last()
            .or(asked.first())
            .map_or(0.0, |(_, v)| *v)
    };
    let errors: Vec<(f64, f64)> = actual.iter().map(|&(t, v)| (t, v - asked_at(t))).collect();
    let &(t_last, err) = errors.last().unwrap_or(&(now, 0.0));
    if err.abs() <= tol {
        return (Follows::Ok, format!("within {tol} of asked"));
    }
    // How long it has been off: since the last point within the tolerance (or the window).
    let off_since = errors
        .iter()
        .rev()
        .find(|(_, e)| e.abs() <= tol)
        .map_or_else(|| errors.first().map_or(t_last, |e| e.0), |e| e.0);
    let off_for = t_last - off_since;
    if off_for < lag_after {
        return (Follows::Ok, "catching up".into());
    }
    // Moving at all over the last second?
    let last_s: Vec<f64> = actual
        .iter()
        .filter(|(t, _)| t_last - t <= 1.0)
        .map(|(_, v)| *v)
        .collect();
    let range = last_s.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - last_s.iter().copied().fold(f64::INFINITY, f64::min);
    let want = asked_at(t_last);
    let have = actual.last().map_or(0.0, |a| a.1);
    if range < tol * 0.2 {
        (
            Follows::Stuck,
            format!("asked {want:.2}, stays at {have:.2} for {off_for:.1} s"),
        )
    } else {
        (
            Follows::Lagging,
            format!(
                "{:.2} off for {off_for:.1} s (asked {want:.2}, at {have:.2})",
                err.abs()
            ),
        )
    }
}

/// Thins a line to at most `max` points: each bucket's lowest and highest, in time order.
#[must_use]
pub fn thin(points: &[[f64; 2]], max: usize) -> Vec<[f64; 2]> {
    if points.len() <= max || max < 2 {
        return points.to_vec();
    }
    let buckets = max / 2;
    let per = points.len().div_ceil(buckets);
    points
        .chunks(per)
        .flat_map(|c| {
            let lo = c.iter().copied().min_by(|a, b| a[1].total_cmp(&b[1]));
            let hi = c.iter().copied().max_by(|a, b| a[1].total_cmp(&b[1]));
            match (lo, hi) {
                (Some(lo), Some(hi)) if lo[0] <= hi[0] && lo != hi => vec![lo, hi],
                (Some(lo), Some(hi)) if lo != hi => vec![hi, lo],
                (Some(lo), _) => vec![lo],
                _ => Vec::new(),
            }
        })
        .collect()
}

/// Rounds for the browser: 4 decimals (a value), 2 (a time).
fn round(v: f64, places: i32) -> f64 {
    let k = 10f64.powi(places);
    (v * k).round() / k
}

/// Arrival times, for a rate.
#[derive(Debug, Default)]
struct Arrivals(VecDeque<Instant>);

impl Arrivals {
    fn hear(&mut self, now: Instant) {
        self.0.push_back(now);
        while self
            .0
            .front()
            .is_some_and(|t| now.saturating_duration_since(*t) > RATE_OVER)
        {
            self.0.pop_front();
        }
    }

    /// Messages a second over the last 2 s; `None` when quiet.
    fn rate(&self, now: Instant) -> Option<f64> {
        let recent: Vec<Instant> = self
            .0
            .iter()
            .copied()
            .filter(|&t| now.saturating_duration_since(t) <= RATE_OVER)
            .collect();
        let (first, last) = (recent.first()?, recent.last()?);
        let span = last.saturating_duration_since(*first).as_secs_f64();
        (span > 0.0).then(|| (recent.len() - 1) as f64 / span)
    }

    fn last(&self) -> Option<Instant> {
        self.0.back().copied()
    }
}

/// One piece of news from the car.
#[derive(Debug, Clone, PartialEq)]
pub enum News {
    /// An actuator's state: asked, measured (NaN: not known).
    Actuator(Actuator, f64, f64),
    /// What ego asked, m/s.
    SpeedAsked(f64),
    /// The local EKF: forward speed, turn rate.
    Odom { speed: f64, yaw_rate: f64 },
    /// The IMU: m/s² and rad/s, x y z.
    Imu { accel: [f64; 3], gyro: [f64; 3] },
    /// Each wheel, m/s (NaN: not measured): front left, front right, rear left, rear right.
    Wheels([f64; 4]),
    /// The level body's status.
    Body(BodyStatus),
    /// A GPS fix.
    Gps(Fix),
    /// A lidar cloud: its points.
    Lidar(usize),
    /// A radar cloud: its targets.
    Radar(usize),
    /// A camera's frame came (its info, or its picture); a picture, made small, with it.
    Camera(String, Option<Vec<u8>>),
    /// The battery.
    Battery(Battery),
}

#[derive(Debug, Default)]
struct Camera {
    arrivals: Arrivals,
    picture: Option<(Instant, Arc<Vec<u8>>)>,
}

/// One car's Monitor.
#[derive(Debug)]
pub struct Monitor {
    epoch: Instant,
    /// Changes each time it starts again: the page drops what it holds.
    id: u64,
    lines: Lines,
    asked: Option<Instant>,
    pictures_asked: Option<Instant>,
    imu: Option<(Instant, [f64; 3], [f64; 3])>,
    imu_rate: Arrivals,
    wheels: Option<(Instant, [f64; 4])>,
    wheels_rate: Arrivals,
    body: Option<(BodyStatus, Instant)>,
    gps: Option<(Instant, Fix)>,
    gps_rate: Arrivals,
    lidar: (Arrivals, usize),
    radar: (Arrivals, usize),
    cameras: BTreeMap<String, Camera>,
    battery: Option<(Instant, Battery)>,
    odom: Option<(Instant, f64, f64)>,
}

/// A Monitor shared by the server and its car's listener.
pub type Shared = Arc<Mutex<Monitor>>;

impl Monitor {
    #[must_use]
    pub fn new(now: Instant) -> Self {
        // The id: when it started, in ms since the Unix epoch (a fresh one each start).
        let id = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(1, |d| u64::try_from(d.as_millis()).unwrap_or(1));
        Self {
            epoch: now,
            id,
            lines: Lines::new(SPAN, STEP),
            asked: None,
            pictures_asked: None,
            imu: None,
            imu_rate: Arrivals::default(),
            wheels: None,
            wheels_rate: Arrivals::default(),
            body: None,
            gps: None,
            gps_rate: Arrivals::default(),
            lidar: (Arrivals::default(), 0),
            radar: (Arrivals::default(), 0),
            cameras: BTreeMap::new(),
            battery: None,
            odom: None,
        }
    }

    /// A new shared Monitor.
    #[must_use]
    pub fn shared() -> Shared {
        Arc::new(Mutex::new(Self::new(Instant::now())))
    }

    /// A browser asked (with its pictures or without).
    pub fn ask(&mut self, pictures: bool, now: Instant) {
        self.asked = Some(now);
        if pictures {
            self.pictures_asked = Some(now);
        }
    }

    /// Whether a browser asked in the last [`KEEP`]: the listener's subscriptions follow it.
    #[must_use]
    pub fn wanted(&self, now: Instant) -> bool {
        self.asked
            .is_some_and(|t| now.saturating_duration_since(t) < KEEP)
    }

    /// Whether the cameras' pictures are wanted (not in compact mode).
    #[must_use]
    pub fn pictures_wanted(&self, now: Instant) -> bool {
        self.wanted(now)
            && self
                .pictures_asked
                .is_some_and(|t| now.saturating_duration_since(t) < KEEP)
    }

    /// Nobody looking: everything dropped, a new id; the asks kept (still none).
    pub fn reset(&mut self, now: Instant) {
        let (asked, pictures, old) = (self.asked, self.pictures_asked, self.id);
        *self = Self::new(now);
        self.id = self.id.max(old + 1);
        self.asked = asked;
        self.pictures_asked = pictures;
    }

    /// Whether a camera's next picture is wanted: pictures asked for, and its last one
    /// older than [`PICTURE_EVERY`] (the listener makes a picture only then).
    #[must_use]
    pub fn picture_due(&self, camera: &str, now: Instant) -> bool {
        self.pictures_wanted(now)
            && self
                .cameras
                .get(camera)
                .and_then(|c| c.picture.as_ref())
                .is_none_or(|(t, _)| now.saturating_duration_since(*t) >= PICTURE_EVERY)
    }

    /// A camera's last picture (JPEG), while fresh.
    #[must_use]
    pub fn picture(&self, camera: &str, now: Instant) -> Option<Arc<Vec<u8>>> {
        let (t, jpeg) = self.cameras.get(camera)?.picture.as_ref()?;
        (now.saturating_duration_since(*t) <= FRESH + PICTURE_EVERY).then(|| Arc::clone(jpeg))
    }

    /// One piece of news.
    pub fn hear(&mut self, news: News, now: Instant) {
        let push = |lines: &mut Lines, name, v| {
            lines.push(name, v, now);
        };
        match news {
            News::Actuator(a, asked, measured) => {
                let (an, mn) = a.lines();
                push(&mut self.lines, an, asked);
                push(&mut self.lines, mn, measured);
            }
            News::SpeedAsked(v) => push(&mut self.lines, "speed_asked", v),
            News::Odom { speed, yaw_rate } => {
                self.odom = Some((now, speed, yaw_rate));
                push(&mut self.lines, "speed", speed);
                push(&mut self.lines, "yaw_rate", yaw_rate);
            }
            News::Imu { accel, gyro } => {
                self.imu = Some((now, accel, gyro));
                self.imu_rate.hear(now);
                for (name, v) in ["accel_x", "accel_y", "accel_z"].into_iter().zip(accel) {
                    push(&mut self.lines, name, v);
                }
                for (name, v) in ["gyro_x", "gyro_y", "gyro_z"].into_iter().zip(gyro) {
                    push(&mut self.lines, name, v);
                }
            }
            News::Wheels(w) => {
                self.wheels = Some((now, w));
                self.wheels_rate.hear(now);
                for (name, v) in ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]
                    .into_iter()
                    .zip(w)
                {
                    push(&mut self.lines, name, v);
                }
            }
            News::Body(status) => {
                for key in ["pitch", "roll", "pred_pitch", "pred_roll"] {
                    if let Some(v) = status.number(key) {
                        push(&mut self.lines, key, v);
                    }
                }
                self.body = Some((status, now));
            }
            News::Gps(fix) => {
                self.gps_rate.hear(now);
                if let Some(s) = fix.horizontal_sigma {
                    push(&mut self.lines, "gps_sigma", s);
                }
                self.gps = Some((now, fix));
            }
            News::Lidar(n) => {
                self.lidar.0.hear(now);
                self.lidar.1 = n;
                push(&mut self.lines, "lidar_points", n as f64);
                if let Some(hz) = self.lidar.0.rate(now) {
                    push(&mut self.lines, "lidar_hz", hz);
                }
            }
            News::Radar(n) => {
                self.radar.0.hear(now);
                self.radar.1 = n;
                push(&mut self.lines, "radar_targets", n as f64);
                if let Some(hz) = self.radar.0.rate(now) {
                    push(&mut self.lines, "radar_hz", hz);
                }
            }
            News::Camera(name, picture) => {
                let c = self.cameras.entry(name).or_default();
                if let Some(jpeg) = picture {
                    c.picture = Some((now, Arc::new(jpeg)));
                } else {
                    c.arrivals.hear(now);
                }
            }
            News::Battery(b) => {
                if let Some(v) = b.voltage {
                    push(&mut self.lines, "battery_v", f64::from(v));
                }
                self.battery = Some((now, b));
            }
        }
    }

    fn secs(&self, t: Instant) -> f64 {
        t.saturating_duration_since(self.epoch).as_secs_f64()
    }

    fn fresh(now: Instant, t: Instant) -> bool {
        now.saturating_duration_since(t) <= FRESH
    }

    /// What the page draws: the lines since `since` (s on this Monitor's clock, for this
    /// `id`), else the window thinned; and every section's numbers now.
    #[must_use]
    pub fn view(&self, now: Instant, window: Window, since: Option<(u64, f64)>) -> MonitorView {
        let t_now = self.secs(now);
        let since = since.filter(|(id, _)| *id == self.id).map(|(_, t)| t);
        let from = t_now - window.secs();
        let lines = self
            .lines
            .iter()
            .map(|(name, pts)| {
                let all: Vec<[f64; 2]> = pts
                    .iter()
                    .map(|(t, v)| [round(self.secs(*t), 2), round(*v, 4)])
                    .filter(|p| match since {
                        Some(s) => p[0] > s,
                        None => p[0] >= from,
                    })
                    .collect();
                let pts = if since.is_some() {
                    all
                } else {
                    thin(&all, MAX_POINTS)
                };
                (name, pts)
            })
            .filter(|(_, p)| !p.is_empty())
            .collect();
        let line_of = |name: &str| -> Vec<(f64, f64)> {
            self.lines
                .line(name)
                .map(|l| l.iter().map(|(t, v)| (self.secs(*t), *v)).collect())
                .unwrap_or_default()
        };
        let actuators = Actuator::ALL
            .into_iter()
            .map(|a| {
                let (an, mn) = a.lines();
                let (asked, actual) = (line_of(an), line_of(mn));
                let (verdict, why) = judge(&asked, &actual, t_now, a.tolerance(), a.lag_after());
                let last = |l: &[(f64, f64)]| {
                    l.last()
                        .filter(|(t, _)| t_now - t <= FRESH.as_secs_f64())
                        .map(|(_, v)| round(*v, 4))
                };
                ActuatorView {
                    name: a.name(),
                    unit: a.unit(),
                    asked: last(&asked),
                    actual: last(&actual),
                    verdict,
                    why,
                }
            })
            .collect();
        let body = match &self.body {
            Some((s, t)) if Self::fresh(now, *t) => {
                let b = BodyView::of(s);
                BodyNow {
                    on: true,
                    springs: b.pred_pitch.is_some() || b.pred_roll.is_some(),
                    say: format!(
                        "{} · {}",
                        if b.state.is_empty() { "?" } else { &b.state },
                        b.message
                    ),
                    pitch: b.pitch,
                    roll: b.roll,
                }
            }
            Some(_) => BodyNow {
                say: "The level body went quiet: no status for 2 s.".into(),
                ..BodyNow::default()
            },
            None => BodyNow {
                say: "The level body is off: no pitch or roll. Start the car with \
                      level_body:=true (body_springs:=true for the springs' line)."
                    .into(),
                ..BodyNow::default()
            },
        };
        MonitorView {
            id: self.id,
            now: round(t_now, 2),
            window: window.secs(),
            lines,
            actuators,
            imu: self
                .imu
                .filter(|(t, ..)| Self::fresh(now, *t))
                .map(|(_, a, g)| ImuNow {
                    accel: a.map(|v| round(v, 3)),
                    gyro: g.map(|v| round(v, 4)),
                    hz: self.imu_rate.rate(now),
                }),
            wheels: self
                .wheels
                .filter(|(t, _)| Self::fresh(now, *t))
                .map(|(_, w)| WheelsNow {
                    speeds: w.map(|v| v.is_finite().then(|| round(v, 3))),
                    hz: self.wheels_rate.rate(now),
                }),
            yaw_rate: self
                .odom
                .filter(|(t, ..)| Self::fresh(now, *t))
                .map(|(_, _, r)| round(r, 4)),
            body,
            gps: self
                .gps
                .as_ref()
                .filter(|(t, _)| Self::fresh(now, *t))
                .map(|(_, f)| GpsNow {
                    fix: fix_word(f.kind),
                    sigma_m: f.horizontal_sigma.map(|s| round(s, 3)),
                    // NavSatFix carries none: said as "not sent".
                    satellites: None,
                    lat: f.position.map(|p| round(p.0, 7)),
                    lon: f.position.map(|p| round(p.1, 7)),
                    alt: f.altitude.map(|a| round(a, 2)),
                    hz: self.gps_rate.rate(now),
                }),
            lidar: cloud_now(&self.lidar, now),
            radar: cloud_now(&self.radar, now),
            cameras: CAMERAS
                .iter()
                .map(|name| {
                    let c = self.cameras.get(*name);
                    CameraNow {
                        name,
                        hz: c.and_then(|c| c.arrivals.rate(now)),
                        age_s: c
                            .and_then(|c| c.arrivals.last())
                            .map(|t| round(now.saturating_duration_since(t).as_secs_f64(), 1)),
                        picture: c
                            .and_then(|c| c.picture.as_ref())
                            .is_some_and(|(t, _)| Self::fresh(now, *t + PICTURE_EVERY)),
                    }
                })
                .collect(),
            battery: self
                .battery
                .filter(|(t, _)| Self::fresh(now, *t))
                .map(|(_, b)| BatteryNow {
                    volts: b.voltage,
                    amps: b.current,
                    percent: b.percent,
                }),
        }
    }
}

fn fix_word(kind: FixKind) -> String {
    kind.to_string()
}

fn cloud_now(cloud: &(Arrivals, usize), now: Instant) -> CloudNow {
    let fresh = cloud
        .0
        .last()
        .is_some_and(|t| now.saturating_duration_since(t) <= FRESH);
    CloudNow {
        hz: cloud.0.rate(now),
        count: fresh.then_some(cloud.1),
        age_s: cloud
            .0
            .last()
            .map(|t| round(now.saturating_duration_since(t).as_secs_f64(), 1)),
    }
}

/// What the page draws.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct MonitorView {
    /// This run's id: a new one means start again.
    pub id: u64,
    /// s on this Monitor's clock: ask `since` this next time.
    pub now: f64,
    /// s.
    pub window: f64,
    /// Each line's points: [s, value].
    pub lines: BTreeMap<&'static str, Vec<[f64; 2]>>,
    pub actuators: Vec<ActuatorView>,
    pub imu: Option<ImuNow>,
    pub wheels: Option<WheelsNow>,
    /// rad/s, the local EKF's.
    pub yaw_rate: Option<f64>,
    pub body: BodyNow,
    pub gps: Option<GpsNow>,
    pub lidar: CloudNow,
    pub radar: CloudNow,
    pub cameras: Vec<CameraNow>,
    pub battery: Option<BatteryNow>,
}

/// One actuator now.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct ActuatorView {
    pub name: &'static str,
    pub unit: &'static str,
    pub asked: Option<f64>,
    pub actual: Option<f64>,
    pub verdict: Follows,
    pub why: String,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct ImuNow {
    /// m/s², x y z.
    pub accel: [f64; 3],
    /// rad/s: roll, pitch, yaw rates (x y z).
    pub gyro: [f64; 3],
    pub hz: Option<f64>,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct WheelsNow {
    /// m/s: front left, front right, rear left, rear right; null: not measured.
    pub speeds: [Option<f64>; 4],
    pub hz: Option<f64>,
}

/// The level body: on or off, said plainly.
#[derive(Debug, Clone, Serialize, PartialEq, Default)]
pub struct BodyNow {
    pub on: bool,
    /// The springs' line is there (`body_springs`).
    pub springs: bool,
    pub say: String,
    /// rad.
    pub pitch: Option<f64>,
    pub roll: Option<f64>,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct GpsNow {
    pub fix: String,
    /// 1-sigma horizontal, m.
    pub sigma_m: Option<f64>,
    pub satellites: Option<u32>,
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    pub alt: Option<f64>,
    pub hz: Option<f64>,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct CloudNow {
    pub hz: Option<f64>,
    /// Points (lidar) or targets (radar) in the last cloud, while fresh.
    pub count: Option<usize>,
    pub age_s: Option<f64>,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct CameraNow {
    pub name: &'static str,
    pub hz: Option<f64>,
    pub age_s: Option<f64>,
    /// A fresh picture at `/api/monitor/picture?name=`.
    pub picture: bool,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct BatteryNow {
    pub volts: Option<f32>,
    pub amps: Option<f32>,
    pub percent: Option<f32>,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steps(f: impl Fn(f64) -> f64, from: f64, to: f64) -> Vec<(f64, f64)> {
        let n = ((to - from) / 0.1).round() as usize;
        (0..=n)
            .map(|k| {
                let t = from + 0.1 * k as f64;
                (t, f(t))
            })
            .collect()
    }

    #[test]
    fn an_actuator_that_follows_is_ok() {
        let asked = steps(|t| 0.2 * (t * 0.5).sin(), 0.0, 3.0);
        let actual = steps(|t| 0.2 * ((t - 0.05) * 0.5).sin(), 0.0, 3.0);
        assert_eq!(judge(&asked, &actual, 3.0, 0.05, 0.6).0, Follows::Ok);
    }

    #[test]
    fn a_fresh_step_is_catching_up_not_lagging() {
        let asked = steps(|t| if t < 2.8 { 0.0 } else { 0.3 }, 0.0, 3.0);
        let actual = steps(|_| 0.0, 0.0, 3.0);
        assert_eq!(judge(&asked, &actual, 3.0, 0.05, 0.6).0, Follows::Ok);
    }

    #[test]
    fn a_stuck_actuator_is_said_at_a_glance() {
        let asked = steps(|t| if t < 1.0 { 0.0 } else { 0.3 }, 0.0, 3.0);
        let actual = steps(|_| 0.01, 0.0, 3.0);
        let (v, why) = judge(&asked, &actual, 3.0, 0.05, 0.6);
        assert_eq!(v, Follows::Stuck, "{why}");
        assert!(why.contains("stays at 0.01"), "{why}");
    }

    #[test]
    fn a_slow_actuator_is_lagging() {
        // Asked 0.3 at 1 s; actual creeps up at 0.05 a second.
        let asked = steps(|t| if t < 1.0 { 0.0 } else { 0.3 }, 0.0, 3.0);
        let actual = steps(|t| if t < 1.0 { 0.0 } else { 0.05 * (t - 1.0) }, 0.0, 3.0);
        assert_eq!(judge(&asked, &actual, 3.0, 0.05, 0.6).0, Follows::Lagging);
    }

    #[test]
    fn the_speed_may_ramp_longer() {
        // 1.5 m/s asked at 0 s, the car at 0.3 m/s² (as ego ramps it): 4 s in, not lagging.
        let asked = steps(|_| 1.5, 0.0, 4.0);
        let actual = steps(|t| 0.3 * t, 0.0, 4.0);
        let s = Actuator::Speed;
        assert_eq!(
            judge(&asked, &actual, 4.0, s.tolerance(), s.lag_after()).0,
            Follows::Ok
        );
        let actual = steps(|_| 0.0, 0.0, 8.0);
        let asked = steps(|_| 1.5, 0.0, 8.0);
        assert_eq!(
            judge(&asked, &actual, 8.0, s.tolerance(), s.lag_after()).0,
            Follows::Stuck
        );
    }

    #[test]
    fn missing_sides_are_named() {
        let some = steps(|_| 0.1, 0.0, 3.0);
        assert_eq!(judge(&some, &[], 3.0, 0.1, 0.6).0, Follows::NoFeedback);
        assert_eq!(judge(&[], &some, 3.0, 0.1, 0.6).0, Follows::ActualOnly);
        assert_eq!(judge(&[], &[], 3.0, 0.1, 0.6).0, Follows::Quiet);
        // Old news is quiet.
        assert_eq!(judge(&some, &some, 10.0, 0.1, 0.6).0, Follows::Quiet);
    }

    #[test]
    fn thinning_keeps_the_spikes_and_the_order() {
        let mut pts: Vec<[f64; 2]> = (0..1200).map(|k| [f64::from(k) * 0.1, 0.0]).collect();
        pts[777][1] = 5.0;
        pts[300][1] = -3.0;
        let t = thin(&pts, MAX_POINTS);
        assert!(t.len() <= MAX_POINTS, "{}", t.len());
        assert!(t.iter().any(|p| p[1] == 5.0) && t.iter().any(|p| p[1] == -3.0));
        assert!(t.windows(2).all(|w| w[0][0] <= w[1][0]));
        assert_eq!(thin(&pts[..10], MAX_POINTS).len(), 10);
    }

    #[test]
    fn the_browsers_ask() {
        let a = Ask::from_query(Some("car=61&window=120&since=1734%3A12.5&pictures=0"));
        assert_eq!(a.window, Window::Long);
        assert_eq!(a.since, Some((1734, 12.5)));
        assert!(!a.pictures);
        let b = Ask::from_query(None);
        assert_eq!((b.window, b.since, b.pictures), (Window::Mid, None, true));
        assert_eq!(Ask::from_query(Some("since=x:NaN")).since, None);
        assert_eq!(query_camera(Some("car=61&name=rear")), Some("rear"));
        assert_eq!(query_camera(Some("name=../etc")), None);
    }

    #[test]
    fn windows_from_the_page() {
        assert_eq!(Window::from_query("10").secs(), 10.0);
        assert_eq!(Window::from_query("120").secs(), 120.0);
        assert_eq!(Window::from_query("nonsense"), Window::Mid);
    }

    fn fed(t0: Instant) -> Monitor {
        let mut m = Monitor::new(t0);
        for k in 0..400u32 {
            let now = t0 + Duration::from_millis(50 * u64::from(k));
            let t = f64::from(k) * 0.05;
            m.hear(News::Actuator(Actuator::Steering, 0.1, 0.1), now);
            m.hear(
                News::Odom {
                    speed: 1.0,
                    yaw_rate: 0.05,
                },
                now,
            );
            m.hear(News::SpeedAsked(1.0), now);
            m.hear(
                News::Imu {
                    accel: [0.1, 0.0, 9.81],
                    gyro: [0.0, 0.0, 0.05 * t.sin()],
                },
                now,
            );
            m.hear(News::Wheels([1.0, 1.0, f64::NAN, f64::NAN]), now);
            if k % 2 == 0 {
                m.hear(News::Lidar(28_000), now);
                m.hear(News::Camera("front_left".into(), None), now);
            }
        }
        m
    }

    #[test]
    fn the_view_fills_each_section_and_sends_only_whats_new() {
        let t0 = Instant::now();
        let m = fed(t0);
        let now = t0 + Duration::from_millis(50 * 399);
        let v = m.view(now, Window::Short, None);
        assert!(v.lines["accel_z"].len() <= 101 && v.lines["accel_z"].len() >= 95);
        let steer = &v.actuators[0];
        assert_eq!((steer.name, steer.verdict), ("steering", Follows::Ok));
        assert_eq!(v.actuators[1].verdict, Follows::Quiet);
        let imu = v.imu.as_ref().expect("imu");
        assert_eq!(imu.accel[2], 9.81);
        assert!((imu.hz.expect("hz") - 20.0).abs() < 1.0);
        assert_eq!(v.wheels.as_ref().expect("wheels").speeds[2], None);
        assert_eq!(v.lidar.count, Some(28_000));
        assert!((v.lidar.hz.expect("hz") - 10.0).abs() < 1.0);
        assert!((v.cameras[0].hz.expect("hz") - 10.0).abs() < 1.0);
        assert_eq!(v.cameras[1].hz, None);
        assert!(!v.body.on && v.body.say.contains("level_body:=true"));
        assert!(v.gps.is_none() && v.battery.is_none());
        // Then only what is new: nothing since now.
        let again = m.view(now, Window::Short, Some((v.id, v.now)));
        assert!(again.lines.is_empty(), "{:?}", again.lines.keys());
        // Another run's id: the whole window again.
        let other = m.view(now, Window::Short, Some((v.id + 1, v.now)));
        assert!(!other.lines.is_empty());
        // 2 min of a 20 s run: all of it, thinned.
        let long = m.view(now, Window::Long, None);
        assert!(long.lines["accel_z"].len() <= MAX_POINTS);
    }

    #[test]
    fn the_level_body_and_its_springs() {
        let t0 = Instant::now();
        let mut m = Monitor::new(t0);
        let status = BodyStatus {
            level: 0,
            message: "level".into(),
            values: [
                ("state", "LEVEL"),
                ("pitch", "0.02"),
                ("pred_pitch", "0.018"),
            ]
            .iter()
            .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
            .collect(),
        };
        m.hear(News::Body(status), t0);
        let v = m.view(t0, Window::Mid, None);
        assert!(v.body.on && v.body.springs);
        assert_eq!(v.body.pitch, Some(0.02));
        assert!(v.lines.contains_key("pred_pitch"));
        let later = m.view(t0 + Duration::from_secs(3), Window::Mid, None);
        assert!(!later.body.on && later.body.say.contains("quiet"));
    }

    #[test]
    fn pictures_only_when_asked_and_at_most_once_a_second() {
        let t0 = Instant::now();
        let mut m = Monitor::new(t0);
        assert!(!m.wanted(t0) && !m.picture_due("rear", t0));
        m.ask(false, t0);
        assert!(m.wanted(t0) && !m.picture_due("rear", t0));
        m.ask(true, t0);
        assert!(m.picture_due("rear", t0));
        m.hear(News::Camera("rear".into(), Some(vec![0xFF, 0xD8])), t0);
        assert!(!m.picture_due("rear", t0 + Duration::from_millis(500)));
        assert!(m.picture_due("rear", t0 + Duration::from_millis(1000)));
        assert_eq!(m.picture("rear", t0).as_deref(), Some(&vec![0xFF, 0xD8]));
        assert!(!m.wanted(t0 + KEEP));
        let id = m.id;
        m.reset(t0 + KEEP);
        assert_ne!(m.id, id);
        assert!(m.picture("rear", t0 + KEEP).is_none());
    }
}
