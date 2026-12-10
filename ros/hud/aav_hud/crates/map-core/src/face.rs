//! The HUD's campus face (Ben, 10 Dec; TODO 329): what it says, with no drawing.
//!
//! One question first, [`panel`]: what is the car doing, and why? Its answer picks the
//! colour of the state panel and of the trajectory line together.
//!
//! | [`Look`] | Panel | Line | When |
//! |---|---|---|---|
//! | `Clear` | green | blue | the computer drives, and the planner says nothing is ahead |
//! | `Reacting` | orange | orange, to a red bar | slowing, stopped or waiting for something |
//! | `Held` | red | grey | the e-stop, a lock, the gate or the watchdog holds the car |
//! | `Plain` | white | blue | a person or a program we can't speak for drives; backing up |
//! | `Quiet` | grey | grey | standing, not armed, or something was never heard or went silent |
//!
//! **Green is earned.** [`panel`] goes through everything that could be wrong first, in
//! the order a person should see to it, and only what is left is green. So news that never
//! came, or stopped, is never green: the words say which. It asks the rules we have, the
//! GO / STOP panel's ([`hud_core::gate`]) and tap to go's ([`crate::tap::hold`]), and adds
//! to them that never heard is not good enough here.
//!
//! Everything comes from two states fed with the same news: the HUD's own, and the map
//! window's ([`echo`] passes on what both need).

use std::{f64::consts::FRAC_PI_2, time::Instant};

use hud_core::{
    behaviour::{self, State},
    config::Topic as HudTopic,
    format,
    gate::Light,
    health::Health,
    self_test::Readiness,
    state::{EstopReport, HudState, Update as HudUpdate},
    things::{self, Kind, Thing},
    units::MetresPerSecond,
    vehicle::{Mode, VehicleStatus, MOVING},
};

use crate::{
    campus::Campus,
    car::CarShape,
    config::Topic,
    debug::who,
    geom::{Metres, Point, Pose},
    state::{MapState, Remaining, Update},
    streets::distance_to,
    tap::{self, Hold},
    trip::{time_left, Trip},
    view::{PixelsPerMetre, Tilt, View, Viewport},
};

/// How much of the way ahead the line shows, metres.
const LINE_M: f64 = 25.0;
/// The plan goes on from the trace's end only when it passes this close to it, metres.
const JOIN_M: f64 = 2.0;
/// Things farther than this aren't drawn, metres.
const THINGS_M: f64 = 30.0;
/// The place a goal is called after is at most this far from it, metres.
const NEAR_M: f32 = 60.0;
/// A goal this far beside a road is still on it, metres.
const BESIDE_M: f32 = 3.0;
/// Closer than this, something is "here", metres.
const HERE_M: f64 = 1.0;
/// How many metres of ground the window is wide: close up.
const ACROSS_M: f64 = 62.0;
/// The ground's slant: a little lower than the map window's, as through a windscreen.
const SQUASH: f64 = 0.56;
const RISE: f64 = 0.8;

/// What both states need to hear: the map's copy of one of the HUD's updates.
#[must_use]
pub fn echo(update: &HudUpdate) -> Option<Update> {
    match update {
        HudUpdate::Vehicle(v) => Some(Update::Vehicle(*v)),
        HudUpdate::Watchdog(w) => Some(Update::Watchdog(w.clone())),
        HudUpdate::OutputMux(g) => Some(Update::Gate(g.clone())),
        _ => None,
    }
}

/// What the car's state looks like: the module's table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Look {
    /// Just driving, nothing ahead.
    Clear,
    /// Controlling for something.
    Reacting,
    /// Something holds the car until a person sees to it.
    Held,
    /// Driven, but not by what the planner speaks for.
    Plain,
    /// Standing, or nobody knows.
    Quiet,
}

/// The state panel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Panel {
    /// Its colour, and the line's.
    pub look: Look,
    /// One or two words, big: DRIVING, SLOWING.
    pub headline: String,
    /// Why, small: "person ahead".
    pub why: String,
}

impl Panel {
    fn new(look: Look, headline: impl Into<String>, why: impl Into<String>) -> Self {
        Self {
            look,
            headline: headline.into(),
            why: why.into(),
        }
    }
}

/// "never heard", or "silent 3.2 s".
fn silence(health: Health) -> String {
    health.age().map_or_else(
        || "never heard".to_owned(),
        |age| format!("silent {}", format::age(age)),
    )
}

/// What the car is doing, and why. See the module's table, and its rule on green.
#[must_use]
pub fn panel(hud: &HudState, map: &MapState, now: Instant) -> Panel {
    stopped_by(hud, map, now)
        .or_else(|| not_heard(hud, map, now))
        .unwrap_or_else(|| driving(hud, map, now))
}

/// What holds the car, or keeps us from knowing: the first thing a person must see to.
fn stopped_by(hud: &HudState, map: &MapState, now: Instant) -> Option<Panel> {
    let hold = tap::hold(map, now);
    if hold == Some(Hold::EStop) {
        return Some(Panel::new(Look::Held, "E-STOP ON", "nothing moves the car"));
    }
    let car = hud.health(HudTopic::VehicleStatus, now);
    if !car.is_ok() {
        let why = format!("the car: {}", silence(car));
        return Some(Panel::new(Look::Quiet, "NO DATA", why));
    }
    let verdict = hud.verdict(now);
    let look = match verdict.light {
        Light::Go => None,
        Light::Wait => Some(Look::Reacting),
        Light::Stop => Some(Look::Held),
        Light::Unknown => Some(Look::Quiet),
    };
    if let Some(look) = look {
        return Some(Panel::new(look, verdict.headline, verdict.reason));
    }
    match hold {
        Some(Hold::Lock(which)) => {
            let why = format!("lock: {}", which.to_lowercase());
            Some(Panel::new(Look::Held, "LOCKED", why))
        }
        Some(why) => Some(Panel::new(Look::Quiet, "NO DATA", why.to_string())),
        None => None,
    }
}

/// What the rules above let pass when it was never heard, as not every run has it. Here
/// it must have been heard.
fn not_heard(hud: &HudState, map: &MapState, now: Instant) -> Option<Panel> {
    if let Some(Readiness::NotReady(why)) = hud.readiness(now) {
        let why = why.strip_prefix("NOT READY: ").unwrap_or(&why).to_owned();
        return Some(Panel::new(Look::Quiet, "NOT READY", why));
    }
    [
        ("the watchdog", hud.health(HudTopic::Watchdog, now)),
        ("who drives", map.health(Topic::MuxState, now)),
        ("the position", map.health(Topic::Odom, now)),
        ("ego", hud.health(HudTopic::Trace, now)),
    ]
    .into_iter()
    .find(|(_, health)| !health.is_ok())
    .map(|(what, health)| {
        let why = format!("{what}: {}", silence(health));
        Panel::new(Look::Quiet, "NO DATA", why)
    })
}

/// Nothing holds the car: who drives it, and what that driver does.
fn driving(hud: &HudState, map: &MapState, now: Instant) -> Panel {
    let car = hud.vehicle.unwrap_or_default();
    match car.mode {
        Mode::Computer if car.armed => {}
        Mode::Computer => {
            let why = "the car can't move by itself";
            return Panel::new(Look::Quiet, "NOT ARMED", why);
        }
        Mode::Manual => return Panel::new(Look::Plain, "MANUAL", "a person drives"),
        Mode::Rc => return Panel::new(Look::Plain, "RC", "a person drives, by remote"),
        Mode::Test => return Panel::new(Look::Plain, "TEST", "the hardware test mode"),
        Mode::Unknown(_) => {
            return Panel::new(Look::Quiet, "NO DATA", format!("{} is new to me", car.mode))
        }
    }
    let mux = map.debug.mux.as_ref();
    let driver = mux.and_then(|m| m.driver.as_deref());
    let speaks_for = |driver: &str| ["nav", "point"].contains(&driver);
    if let Some(driver) = driver.filter(|d| !speaks_for(d)) {
        let (name, person) = who(driver);
        let kind = if person { "a person" } else { "a program" };
        let headline = if is_moving(&car) {
            "DRIVING"
        } else {
            "STANDING"
        };
        let why = format!("{kind}: {}", name.to_lowercase());
        return Panel::new(Look::Plain, headline, why);
    }
    if !car.faults.is_empty() {
        return Panel::new(Look::Held, "FAULT", car.faults.to_string());
    }
    // The locks that let go by themselves: a stop sign, something in the way.
    let passing = mux.and_then(|m| m.locks.first());
    if let Some(lock) = passing {
        let why = behaviour::why(lock.split(' ').next().unwrap_or_default());
        return Panel::new(Look::Reacting, slowing(&car), why);
    }
    if driver.is_none() {
        return Panel::new(Look::Quiet, "STANDING", "nobody is driving");
    }
    planned(hud, &car, now)
}

fn is_moving(car: &VehicleStatus) -> bool {
    car.speed.0.abs() > MOVING.0
}

fn slowing(car: &VehicleStatus) -> &'static str {
    if is_moving(car) {
        "SLOWING"
    } else {
        "STOPPED"
    }
}

/// The navigator drives: what the behaviour planner says of the road.
fn planned(hud: &HudState, car: &VehicleStatus, now: Instant) -> Panel {
    let health = hud.health(HudTopic::Behaviour, now);
    let report = hud.behaviour.as_ref().filter(|_| health.is_ok());
    let Some((report, state)) = report.and_then(|r| Some((r, r.state?))) else {
        let why = match health {
            Health::Ok(_) => "the planner's state is new to me".to_owned(),
            _ => format!("the road ahead: {}", silence(health)),
        };
        return Panel::new(Look::Quiet, "DRIVING", why);
    };
    let why = behaviour::why(&report.reason);
    let reacting = |headline: &str, why: String| Panel::new(Look::Reacting, headline, why);
    match state {
        State::Approach | State::Stopped => reacting(slowing(car), why),
        State::Wait if is_moving(car) => reacting("SLOWING", why),
        State::Wait => reacting("WAITING", why),
        State::Go => reacting("SETTING OFF", "after a stop".to_owned()),
        State::Ask => reacting("NEEDS YOU", why),
        State::Drive if !report.warnings.is_empty() => {
            reacting("DRIVING", format!("careful: {}", report.warnings))
        }
        State::Drive if car.speed.0 < -MOVING.0 => {
            Panel::new(Look::Plain, "REVERSING", "look behind the car")
        }
        State::Drive if !is_moving(car) => Panel::new(Look::Quiet, "STANDING", "about to drive"),
        State::Drive => Panel::new(Look::Clear, "DRIVING", "road is clear"),
    }
}

/// The trajectory line's colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineLook {
    /// Blue: just driving.
    Driving,
    /// Orange, as the panel.
    Reacting,
    /// Grey: the car may not drive it, or nobody knows.
    Quiet,
}

impl From<Look> for LineLook {
    fn from(look: Look) -> Self {
        match look {
            Look::Clear | Look::Plain => Self::Driving,
            Look::Reacting => Self::Reacting,
            Look::Held | Look::Quiet => Self::Quiet,
        }
    }
}

/// The line on the road.
#[derive(Debug, Clone, PartialEq)]
pub struct Line {
    /// On the map, from the rear axle on.
    pub points: Vec<Point>,
    /// Its colour.
    pub look: LineLook,
    /// Where the front bumper will stop, facing the way the line goes: the red bar.
    pub bar: Option<Pose>,
}

/// The trajectory line: what the car will do in the next 2 s (`/ego/trace`), then the plan
/// from there on, [`LINE_M`] in all. While the planner reacts it ends where the car will
/// stop, at the bar. None with no fresh trace or no fresh position to put it at.
#[must_use]
pub fn line(
    hud: &HudState,
    map: &MapState,
    shape: &CarShape,
    look: Look,
    now: Instant,
) -> Option<Line> {
    if !hud.health(HudTopic::Trace, now).is_ok() || !map.health(Topic::Odom, now).is_ok() {
        return None;
    }
    let car = map.car.as_ref()?.pose;
    let on_map = |&(x, y): &(f64, f64)| car.transform(Point::new(x, y));
    let mut points: Vec<Point> = hud.ahead.trace.iter().map(on_map).collect();
    // A person's line is only the car's own: the plan is the navigator's.
    let plan = matches!(look, Look::Clear | Look::Reacting);
    if plan && map.health(Topic::Plan, now).is_ok() {
        let end = points.last().copied().unwrap_or(car.position);
        if map
            .route
            .progress(end)
            .is_some_and(|p| p.off_path.0 < JOIN_M)
        {
            points.extend(map.route.split(end).1);
        }
    }
    let summary = hud.ahead.summary.as_ref();
    let road = summary
        .filter(|_| hud.health(HudTopic::Ahead, now).is_ok())
        .and_then(|s| s.road.as_ref());
    // The road ahead's room is the rear axle's; the bar is where the bumper ends up.
    let front = shape.length - shape.rear_overhang;
    let stop = road
        .filter(|r| look == Look::Reacting && !r.why.is_empty())
        .map(|r| r.room.max(0.0) + front);
    let (points, end) = cut(&points, stop.unwrap_or(LINE_M).min(LINE_M));
    (points.len() >= 2).then(|| Line {
        points,
        look: look.into(),
        bar: end.filter(|_| stop.is_some_and(|s| s <= LINE_M)),
    })
}

/// The first `metres` of a path, and the pose at its end if it is that long.
fn cut(path: &[Point], metres: f64) -> (Vec<Point>, Option<Pose>) {
    let mut out: Vec<Point> = path.first().copied().into_iter().collect();
    let mut left = metres;
    for w in path.windows(2) {
        let step = w[1] - w[0];
        let length = step.length();
        if length <= 1e-6 {
            continue;
        }
        if length >= left {
            let end = w[0] + step * (left / length);
            out.push(end);
            let yaw = step.y.atan2(step.x);
            return (out, Some(Pose { position: end, yaw }));
        }
        out.push(w[1]);
        left -= length;
    }
    (out, None)
}

/// A thing to draw on the road.
#[derive(Debug, Clone, PartialEq)]
pub struct Seen {
    /// Its middle, on the map.
    pub at: Point,
    /// Its box, on the map.
    pub corners: [Point; 4],
    /// What it is.
    pub kind: Kind,
    /// Its name and how far it is: "person 4 m", from the rear axle as on every screen.
    pub words: String,
    /// The car is reacting to this one.
    pub reacting: bool,
}

/// The things a camera has named within [`THINGS_M`], on the map. The one the planner
/// reacts to, the nearest of its kind ahead, is marked while the panel is orange.
#[must_use]
pub fn things(hud: &HudState, map: &MapState, look: Look, now: Instant) -> Vec<Seen> {
    let car = map
        .car
        .as_ref()
        .filter(|_| map.health(Topic::Odom, now).is_ok());
    let Some(((things, odom), car)) = hud.things_now(now).zip(car) else {
        return Vec::new();
    };
    let on_map = |(x, y): (f64, f64)| car.pose.transform(Point::new(x, y));
    let reason = hud
        .behaviour
        .as_ref()
        .filter(|_| look == Look::Reacting && hud.health(HudTopic::Behaviour, now).is_ok())
        .map_or("", |b| b.reason.as_str());
    let meant = |t: &Thing| match reason {
        "person" => t.kind() == Kind::Person,
        "sign" => t.kind() == Kind::StopSign,
        "moving" => t.vx.hypot(t.vy) > f64::from(MOVING.0),
        _ => false,
    };
    let target = things::named_ahead(things, odom, THINGS_M)
        .into_iter()
        .find(|(t, _)| meant(t))
        .map(|(t, _)| t.id);
    things
        .iter()
        .filter(|t| t.is_named())
        .filter_map(|t| {
            let (x, y) = t.in_base(odom);
            let far = x.hypot(y);
            (far <= THINGS_M).then(|| Seen {
                at: on_map((x, y)),
                corners: t.corners_in_base(odom).map(on_map),
                kind: t.kind(),
                words: format!("{} {far:.0} m", t.name.trim()),
                reacting: target == Some(t.id),
            })
        })
        .collect()
}

/// A tile on the right: a big line, and a small one.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Tile {
    /// Such as "Stop sign".
    pub big: String,
    /// Such as "stop in 38 m".
    pub small: String,
}

impl Tile {
    fn new(big: impl Into<String>, small: impl Into<String>) -> Self {
        Self {
            big: big.into(),
            small: small.into(),
        }
    }
}

/// NEXT: where the road ahead ends, and why (`/ego/ahead`'s `road_m` and `road_why`, the
/// behaviour planner's). "--" when nobody says.
#[must_use]
pub fn next(hud: &HudState, now: Instant) -> Tile {
    let health = hud.health(HudTopic::Ahead, now);
    let summary = hud.ahead.summary.as_ref().filter(|_| health.is_ok());
    match summary.and_then(|s| s.road.as_ref()) {
        Some(r) if r.why.is_empty() => Tile::new("No stop", format!("for {:.0} m", r.room)),
        Some(r) if r.room < HERE_M => Tile::new(behaviour::thing_ahead(&r.why), "here"),
        Some(r) => Tile::new(
            behaviour::thing_ahead(&r.why),
            format!("stop in {:.0} m", r.room),
        ),
        None => Tile::new("--", "road ahead not heard"),
    }
}

/// A building's name as the tile has room for: today's name, or the letters it goes by.
///
/// "Residence Commons (now Teraanga Commons)" is Teraanga Commons, "... in Engineering
/// (Minto CASE)" is Minto CASE; any other note in brackets is left out.
fn short_name(name: &str) -> &str {
    let Some((full, note)) = name
        .strip_suffix(')')
        .and_then(|n| n.split_once(" ("))
        .filter(|(full, _)| !full.is_empty())
    else {
        return name;
    };
    let letters = |w: &str| w.len() > 2 && w.chars().all(|c| c.is_ascii_uppercase());
    if let Some(now) = note.strip_prefix("now ") {
        now
    } else if note.split(' ').any(letters) {
        note
    } else {
        full
    }
}

/// What a place is called after: the campus building it is by, else the road it is on.
#[must_use]
pub fn place_name(campus: &Campus, at: Point) -> Option<String> {
    let p = [at.x as f32, at.y as f32];
    let from = |line: &[[f32; 2]]| {
        line.windows(2)
            .map(|w| distance_to(p, w[0], w[1]))
            .fold(f32::INFINITY, f32::min)
    };
    let building = campus
        .sites()
        .map(|(_, site, building)| {
            let walls = site.walls.iter().map(|w| from(w));
            (walls.fold(f32::INFINITY, f32::min), &building.name)
        })
        .filter(|(far, _)| *far <= NEAR_M)
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, name)| format!("By {}", short_name(name)));
    let road = || {
        let lanes = campus.lanes.as_ref()?;
        let named = lanes
            .roads
            .iter()
            .filter_map(|r| Some((r, r.name.as_ref()?)));
        named
            .map(|(r, name)| (from(&r.points) - r.width_m / 2.0, name))
            .filter(|(off, _)| *off <= BESIDE_M)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, name)| name.clone())
    };
    building.or_else(road)
}

/// GOING TO: the goal's place, how far along the plan and how long at this speed, as the
/// map window works them out. `place`: [`place_name`] of the goal.
#[must_use]
pub fn going_to(map: &MapState, place: Option<&str>, now: Instant) -> Tile {
    let place = place.unwrap_or("A place on the map");
    if map.goal().is_none() {
        return Tile::new("--", "no goal heard");
    }
    if !map.health(Topic::Odom, now).is_ok() {
        return Tile::new(place, "the car's position is old");
    }
    match map.trip(now) {
        Trip::NoGoal => Tile::new("--", "no goal heard"),
        Trip::NoPosition => Tile::new(place, "where is the car?"),
        Trip::Arrived => Tile::new(place, "arrived"),
        Trip::PlanStopped => Tile::new(place, "no new plan"),
        Trip::WaitingForPlan => Tile::new(place, "waiting for a plan"),
        Trip::Driving => {
            let far = map.remaining().map(Remaining::metres).unwrap_or_default();
            let speed = map.car.as_ref().map_or(0.0, |c| f64::from(c.speed.0));
            let time = time_left(far, speed).map(format::age);
            let parts: Vec<String> = std::iter::once(distance(far)).chain(time).collect();
            Tile::new(place, parts.join(" · "))
        }
    }
}

/// "42 m", "1.2 km".
fn distance(d: Metres) -> String {
    if d.0 >= 1000.0 {
        format!("{:.1} km", d.0 / 1000.0)
    } else {
        format!("{:.0} m", d.0)
    }
}

/// A word on the bar along the top.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chip {
    /// The word.
    pub text: String,
    /// It needs a look: drawn in the orange.
    pub warns: bool,
}

/// The bar's chips, left to right: not real data (only then), who drives, the GPS, the
/// battery.
#[must_use]
pub fn chips(hud: &HudState, map: &MapState, now: Instant) -> Vec<Chip> {
    let chip = |text: String, warns| Chip { text, warns };
    let heard = |topic| hud.health(topic, now);
    let car = hud
        .vehicle
        .filter(|_| heard(HudTopic::VehicleStatus).is_ok());
    let mux = map.debug.mux.as_ref();
    let driver = mux
        .filter(|_| map.health(Topic::MuxState, now).is_ok())
        .and_then(|m| m.driver.as_deref());
    let drives = match (car, driver) {
        (None, _) => chip("NO CAR DATA".into(), true),
        (Some(car), Some(driver)) if car.mode == Mode::Computer => chip(who(driver).0, false),
        (Some(car), _) => chip(car.mode.to_string(), false),
    };
    let gps = match (heard(HudTopic::Gps), hud.gps) {
        (Health::Never, _) | (_, None) => chip("NO GPS".into(), true),
        (Health::Stale(_), _) => chip("GPS SILENT".into(), true),
        (Health::Ok(_), Some(fix)) => chip(format!("GPS {}", fix.kind), !fix.kind.has_position()),
    };
    let percent = hud.battery.and_then(|b| b.percent);
    let battery = match (heard(HudTopic::Battery), percent) {
        (Health::Ok(_), Some(p)) => chip(format!("{p:.0} %"), false),
        (Health::Stale(_), _) => chip("BATTERY SILENT".into(), true),
        _ => chip("BATTERY --".into(), false),
    };
    let not_real = hud.origins.banner().map(|b| chip(b, true));
    not_real.into_iter().chain([drives, gps, battery]).collect()
}

/// The car's numbers: None while its status is old or never came.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gauges {
    /// Along the car; negative backwards.
    pub speed: MetresPerSecond,
    /// -1 full right, +1 full left.
    pub steering: f32,
    /// 0 to 1.
    pub throttle: f32,
    /// 0 to 1.
    pub brake: f32,
}

/// The steering bar's ends, rad each way: 30 degrees, as on the classic face.
const STEERING_RANGE: f32 = std::f32::consts::FRAC_PI_6;

/// The numbers to show now.
#[must_use]
pub fn gauges(hud: &HudState, now: Instant) -> Option<Gauges> {
    let car = hud
        .vehicle
        .filter(|_| hud.health(HudTopic::VehicleStatus, now).is_ok())?;
    Some(Gauges {
        speed: car.speed,
        steering: (car.steering_angle.0 / STEERING_RANGE).clamp(-1.0, 1.0),
        throttle: car.throttle.get(),
        brake: car.brake.get(),
    })
}

/// What the e-stop button says under its name: what a press does, or what came of it. On
/// when the car says so, or the command mux's lock does (as the panel reads it).
#[must_use]
pub fn estop_words(hud: &HudState, map: &MapState, now: Instant) -> &'static str {
    let car_says = hud.health(HudTopic::VehicleStatus, now).is_ok()
        && hud.vehicle.is_some_and(|v| v.estop_active);
    let on = car_says || tap::hold(map, now) == Some(Hold::EStop);
    match (hud.estop, on) {
        (Some(EstopReport::Failed | EstopReport::Sent { subscribers: 0 }), _) => {
            "FAILED: press the car's red button!"
        }
        (_, true) => "ON: clear it from a laptop",
        (Some(EstopReport::Sent { .. }), false) => "sent: waiting for the car",
        (None, false) => "tap to stop the car",
    }
}

/// The view: close up, the car at the viewport's middle, its nose up the screen.
#[must_use]
pub fn view(car: Pose, shape: &CarShape, vp: &Viewport) -> View {
    let mut view = View::default();
    view.centre = shape.centre(car);
    view.tilt = Tilt {
        turn: FRAC_PI_2 - car.yaw,
        squash: SQUASH,
        rise: RISE,
    };
    view.set_scale(PixelsPerMetre(vp.width / ACROSS_M));
    view
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use hud_core::{
        ahead::{Road, Summary},
        behaviour::Report,
        config::HudConfig,
        gps::{Fix, RawFix},
        self_test,
        units::Fraction,
        vehicle::Faults,
    };

    use super::*;
    use crate::{config::MapConfig, debug::MuxReport, route::Route, state::Car, view::ScreenPoint};

    /// Both states, fed as the window feeds them.
    struct Heard {
        hud: HudState,
        map: MapState,
        now: Instant,
    }

    impl Heard {
        fn nothing() -> Self {
            Self {
                hud: HudState::new(HudConfig::default()),
                map: MapState::new(MapConfig::default()),
                now: Instant::now(),
            }
        }

        /// The navigator driving at 1 m/s down a clear road, everything well.
        fn driving() -> Self {
            let mut h = Self::nothing();
            h.hear(car());
            h.hear(HudUpdate::OutputMux("OPEN - car: every source REAL".into()));
            h.hear(HudUpdate::Watchdog("OK".into()));
            h.hear(HudUpdate::Trace(
                (0..=20).map(|i| (0.1 * f64::from(i), 0.0)).collect(),
            ));
            h.hear(behaves("DRIVE", "-"));
            h.locks("nav", "none");
            h.map.apply(
                Update::Car(Car {
                    pose: Pose::new(10.0, 20.0, 0.0),
                    speed: MetresPerSecond(1.0),
                    frame: "map".into(),
                }),
                h.now,
            );
            h.map.apply(
                Update::Plan {
                    route: Route::new([Point::new(0.0, 20.0), Point::new(90.0, 20.0)]),
                    frame: "map".into(),
                },
                h.now,
            );
            h
        }

        fn hear(&mut self, update: HudUpdate) {
            if let Some(u) = echo(&update) {
                self.map.apply(u, self.now);
            }
            self.hud.apply(update, self.now);
        }

        fn locks(&mut self, driver: &str, locks: &str) {
            let values = [("driver", driver), ("locks", locks)];
            let mux = MuxReport::from_values("", values);
            self.map.apply(Update::MuxState(mux), self.now);
        }

        fn road(&mut self, why: &str, room: f64) {
            self.hear(HudUpdate::Ahead(Summary {
                road: Some(Road {
                    limit: 0.5,
                    room,
                    why: why.into(),
                }),
                ..Summary::default()
            }));
        }

        fn panel(&self) -> Panel {
            panel(&self.hud, &self.map, self.now)
        }

        fn line(&self) -> Option<Line> {
            let look = self.panel().look;
            line(&self.hud, &self.map, &CarShape::default(), look, self.now)
        }
    }

    fn status() -> VehicleStatus {
        VehicleStatus {
            mode: Mode::Computer,
            armed: true,
            speed: MetresPerSecond(1.0),
            ..VehicleStatus::default()
        }
    }

    fn car() -> HudUpdate {
        HudUpdate::Vehicle(status())
    }

    fn behaves(state: &str, reason: &str) -> HudUpdate {
        HudUpdate::Behaviour(Report::from_values([("state", state), ("reason", reason)]))
    }

    fn says(p: &Panel) -> (Look, &str, &str) {
        (p.look, &p.headline, &p.why)
    }

    #[test]
    fn long_building_names_are_cut_to_what_people_say() {
        for (full, short) in [
            (
                "Residence Commons (now Teraanga Commons)",
                "Teraanga Commons",
            ),
            (
                "Minto Centre for Advanced Studies in Engineering (Minto CASE)",
                "Minto CASE",
            ),
            (
                "Advanced Research and Innovation in Smart Environments (ARISE)",
                "ARISE",
            ),
            ("Parking Garage (P18)", "Parking Garage"),
            ("Gymnasium (Norm Fenn Gym)", "Gymnasium"),
            ("Prescott House", "Prescott House"),
            ("(x)", "(x)"),
        ] {
            assert_eq!(short_name(full), short);
        }
    }

    #[test]
    fn just_driving_is_green_and_the_line_blue() {
        let h = Heard::driving();
        assert_eq!(says(&h.panel()), (Look::Clear, "DRIVING", "road is clear"));
        let line = h.line().expect("a line");
        assert_eq!((line.look, line.bar), (LineLook::Driving, None));
        // The trace, then the plan from its end: 25 m in all, from the rear axle.
        assert_eq!(line.points.first(), Some(&Point::new(10.0, 20.0)));
        let end = line.points.last().expect("an end");
        assert!((end.x - 35.0).abs() < 1e-6, "{end:?}");
    }

    #[test]
    fn a_person_ahead_is_orange_to_a_bar_where_the_car_stops() {
        let mut h = Heard::driving();
        h.hear(behaves("APPROACH", "person"));
        h.road("person", 3.0);
        let person = |id, x: f64| Thing {
            id,
            name: "person".into(),
            x,
            length: 0.5,
            width: 0.5,
            height: 1.7,
            ..Thing::default()
        };
        h.hear(HudUpdate::Things(vec![person(1, 9.0), person(2, 4.0)]));
        h.hear(HudUpdate::CarPose((0.0, 0.0, 0.0)));
        let p = h.panel();
        assert_eq!(says(&p), (Look::Reacting, "SLOWING", "person ahead"));
        let line = h.line().expect("a line");
        assert_eq!(line.look, LineLook::Reacting);
        let bar = line.bar.expect("a bar");
        let shape = CarShape::default();
        let bumper = shape.length - shape.rear_overhang;
        assert!((bar.position.x - (13.0 + bumper)).abs() < 1e-6, "{bar:?}");
        assert_eq!(line.points.last(), Some(&bar.position));
        // The nearest person is the one it reacts to.
        let seen = things(&h.hud, &h.map, p.look, h.now);
        let words: Vec<_> = seen
            .iter()
            .map(|s| (s.words.as_str(), s.reacting))
            .collect();
        assert_eq!(words, [("person 9 m", false), ("person 4 m", true)]);
        assert_eq!(seen[1].at, Point::new(14.0, 20.0));
    }

    #[test]
    fn standing_for_something_says_so() {
        let mut h = Heard::driving();
        h.hear(HudUpdate::Vehicle(VehicleStatus {
            speed: MetresPerSecond(0.0),
            ..status()
        }));
        for (state, headline) in [
            ("APPROACH", "STOPPED"),
            ("STOPPED", "STOPPED"),
            ("WAIT", "WAITING"),
            ("GO", "SETTING OFF"),
            ("ASK", "NEEDS YOU"),
        ] {
            h.hear(behaves(state, "sign"));
            let p = h.panel();
            assert_eq!((p.look, p.headline.as_str()), (Look::Reacting, headline));
        }
        h.hear(behaves("DRIVE", "-"));
        assert_eq!(h.panel().look, Look::Quiet);
        // twist_mux holds the navigator at a sign: nobody drives then, but it isn't idle.
        h.locks("none", "stop_sign 20");
        assert_eq!(
            says(&h.panel()),
            (Look::Reacting, "STOPPED", "stop sign ahead")
        );
    }

    /// Whatever may not move the car, or isn't known, is never green, and says why.
    #[test]
    fn green_is_earned() {
        let estop = VehicleStatus {
            estop_active: true,
            ..status()
        };
        let disarmed = VehicleStatus {
            armed: false,
            ..status()
        };
        let broken = VehicleStatus {
            faults: Faults(16),
            ..status()
        };
        let gate = "STOP - target car needs REAL - gps is SIM (sim_adapter) - latched: /x";
        let cases: [(HudUpdate, Look, &str); 11] = [
            (HudUpdate::Vehicle(estop), Look::Held, "E-STOP ON"),
            (HudUpdate::Vehicle(disarmed), Look::Quiet, "NOT ARMED"),
            (HudUpdate::Vehicle(broken), Look::Held, "FAULT"),
            (HudUpdate::OutputMux(gate.into()), Look::Held, "STOP"),
            (
                HudUpdate::OutputMux("WAIT - car: settling for 2 s".into()),
                Look::Reacting,
                "WAIT",
            ),
            (
                HudUpdate::Watchdog("STOP: gps STALE (2 s)".into()),
                Look::Held,
                "AUTO STOP",
            ),
            (
                HudUpdate::SelfTest(self_test::Report::from_status(2, "NOT READY - gps")),
                Look::Quiet,
                "NOT READY",
            ),
            (behaves("FLY", "-"), Look::Quiet, "DRIVING"),
            (
                HudUpdate::Behaviour(Report::from_values([
                    ("state", "DRIVE"),
                    ("warnings", "odometry stale"),
                ])),
                Look::Reacting,
                "DRIVING",
            ),
            (
                HudUpdate::Vehicle(VehicleStatus {
                    mode: Mode::Manual,
                    ..status()
                }),
                Look::Plain,
                "MANUAL",
            ),
            (
                HudUpdate::Vehicle(VehicleStatus {
                    speed: MetresPerSecond(-0.5),
                    ..status()
                }),
                Look::Plain,
                "REVERSING",
            ),
        ];
        for (news, look, headline) in cases {
            let mut h = Heard::driving();
            h.hear(news.clone());
            let p = h.panel();
            assert_eq!((p.look, p.headline.as_str()), (look, headline), "{news:?}");
            assert!(!p.why.is_empty(), "{news:?}");
        }
        for locks in ["geofence 60", "estop 255", "sensors 30 silent", "new_one 9"] {
            let mut h = Heard::driving();
            h.locks("nav", locks);
            let p = h.panel();
            assert_eq!(p.look, Look::Held, "{locks}: {p:?}");
            assert_ne!(h.line().expect("a line").look, LineLook::Driving);
        }
    }

    #[test]
    fn a_person_driving_is_not_ours_to_call_clear() {
        let mut h = Heard::driving();
        h.locks("joy", "stop_sign 20");
        assert_eq!(
            says(&h.panel()),
            (Look::Plain, "DRIVING", "a person: joystick")
        );
        // Their line is the car's own 2 s, not the navigator's plan.
        let end = h.line().and_then(|l| l.points.last().copied());
        assert_eq!(end, Some(Point::new(12.0, 20.0)));
        h.locks("none", "none");
        assert_eq!(h.panel().look, Look::Quiet);
    }

    /// Each thing green needs, silent while the rest goes on talking: never green.
    #[test]
    fn old_news_is_never_green() {
        type Say = fn(&mut Heard);
        let ways: [(&str, Say); 7] = [
            ("car", |h| h.hear(car())),
            ("gate", |h| {
                h.hear(HudUpdate::OutputMux("OPEN - car: every source REAL".into()))
            }),
            ("watchdog", |h| h.hear(HudUpdate::Watchdog("OK".into()))),
            ("mux", |h| h.locks("nav", "none")),
            ("position", |h| {
                let pose = h.map.car.clone().expect("a car");
                h.map.apply(Update::Car(pose), h.now);
            }),
            ("trace", |h| {
                h.hear(HudUpdate::Trace(vec![(0.0, 0.0), (2.0, 0.0)]))
            }),
            ("behaviour", |h| h.hear(behaves("DRIVE", "-"))),
        ];
        for silent in ways.map(|(name, _)| name) {
            // Gone quiet.
            let mut h = Heard::driving();
            h.now += Duration::from_secs(5);
            // Never heard at all.
            let mut never = Heard::driving();
            never.hud = HudState::new(HudConfig::default());
            let pose = never.map.car.clone();
            never.map = MapState::new(MapConfig::default());
            if silent != "position" {
                never.map.car = pose;
            }
            for (name, say) in ways {
                if name != silent {
                    say(&mut h);
                    say_if_known(&mut never, name, say);
                }
            }
            for (kind, p) in [("quiet", h.panel()), ("never", never.panel())] {
                assert!(
                    matches!(p.look, Look::Quiet | Look::Held),
                    "{silent} {kind}: {p:?}"
                );
                assert!(!p.why.is_empty());
            }
        }
        // All of them again: green, so the loop above tested what it says.
        let mut h = Heard::driving();
        h.now += Duration::from_secs(5);
        for (_, say) in ways {
            say(&mut h);
        }
        assert_eq!(h.panel().look, Look::Clear);
    }

    fn say_if_known(h: &mut Heard, name: &str, say: fn(&mut Heard)) {
        if name != "position" || h.map.car.is_some() {
            say(h);
        }
    }

    #[test]
    fn nothing_heard_says_so_everywhere() {
        let h = Heard::nothing();
        assert_eq!(
            says(&h.panel()),
            (Look::Quiet, "NO DATA", "the car: never heard")
        );
        assert_eq!(h.line(), None);
        assert_eq!(gauges(&h.hud, h.now), None);
        assert_eq!(next(&h.hud, h.now).big, "--");
        assert_eq!(going_to(&h.map, None, h.now).big, "--");
        let chips = chips(&h.hud, &h.map, h.now);
        let words: Vec<_> = chips.iter().map(|c| c.text.as_str()).collect();
        assert_eq!(words, ["NO CAR DATA", "NO GPS", "BATTERY --"]);
    }

    #[test]
    fn the_tiles_read() {
        let mut h = Heard::driving();
        h.road("sign", 38.2);
        let tile = |big: &str, small: &str| Tile::new(big, small);
        assert_eq!(next(&h.hud, h.now), tile("Stop sign", "stop in 38 m"));
        h.road("sign", 0.4);
        assert_eq!(next(&h.hud, h.now), tile("Stop sign", "here"));
        h.road("", 40.0);
        assert_eq!(next(&h.hud, h.now), tile("No stop", "for 40 m"));
        // 80 m of plan left, at 1 m/s.
        assert_eq!(
            going_to(&h.map, Some("By Health Sciences"), h.now),
            tile("By Health Sciences", "80 m · 80 s")
        );
        assert_eq!(distance(Metres(1234.0)), "1.2 km");
        h.hear(HudUpdate::Gps(Fix::from(RawFix {
            status: -1,
            ..RawFix::default()
        })));
        let gps = &chips(&h.hud, &h.map, h.now)[1];
        assert_eq!((gps.text.as_str(), gps.warns), ("GPS NO FIX", true));
    }

    #[test]
    fn the_button_says_what_came_of_a_press() {
        let mut h = Heard::driving();
        assert_eq!(estop_words(&h.hud, &h.map, h.now), "tap to stop the car");
        h.hear(HudUpdate::Estop(EstopReport::Sent { subscribers: 0 }));
        assert!(estop_words(&h.hud, &h.map, h.now).starts_with("FAILED"));
        h.hear(HudUpdate::Estop(EstopReport::Sent { subscribers: 2 }));
        assert!(estop_words(&h.hud, &h.map, h.now).starts_with("sent"));
        h.hear(HudUpdate::Vehicle(VehicleStatus {
            estop_active: true,
            ..status()
        }));
        assert!(estop_words(&h.hud, &h.map, h.now).starts_with("ON"));
    }

    /// Pressed on another screen: the button agrees with the panel (the simulator, 10 Dec).
    #[test]
    fn the_button_says_on_whoever_pressed_it() {
        let mut h = Heard::driving();
        h.locks("none", "estop 255");
        assert_eq!(h.panel().headline, "E-STOP ON");
        assert!(estop_words(&h.hud, &h.map, h.now).starts_with("ON"));
    }

    #[test]
    fn the_gauges_stay_on_their_scales() {
        let mut h = Heard::driving();
        h.hear(HudUpdate::Vehicle(VehicleStatus {
            steering_angle: hud_core::units::Radians(-2.0),
            throttle: Fraction::new(0.4),
            ..status()
        }));
        let g = gauges(&h.hud, h.now).expect("numbers");
        assert_eq!((g.steering, g.throttle, g.brake), (-1.0, 0.4, 0.0));
    }

    #[test]
    fn the_cars_nose_is_up_the_screen() {
        let vp = Viewport {
            x: 0.0,
            y: 50.0,
            width: 1280.0,
            height: 900.0,
        };
        let shape = CarShape::default();
        for yaw in [0.0, 1.0, -2.5, 3.1] {
            let car = Pose::new(12.0, -7.0, yaw);
            let v = view(car, &shape, &vp);
            let ScreenPoint { x, y } = v.to_screen(car.transform(Point::new(10.0, 0.0)), &vp);
            assert!((x - 640.0).abs() < 1e-6 && y < 500.0, "{yaw}: {x} {y}");
            // Left of the car is left on the screen.
            let left = v.to_screen(car.transform(Point::new(0.0, 5.0)), &vp);
            assert!(left.x < 640.0);
        }
    }

    #[test]
    fn a_cut_path_ends_where_it_is_cut() {
        let path = [(0.0, 0.0), (0.0, 0.0), (3.0, 0.0), (3.0, 4.0)].map(|(x, y)| Point::new(x, y));
        let (points, end) = cut(&path, 5.0);
        assert_eq!(end, Some(Pose::new(3.0, 2.0, FRAC_PI_2)));
        assert_eq!(points.len(), 3);
        assert_eq!(cut(&path, 50.0).1, None);
        assert_eq!(cut(&[], 5.0), (Vec::new(), None));
    }
}
