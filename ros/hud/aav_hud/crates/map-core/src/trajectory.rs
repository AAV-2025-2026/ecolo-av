//! The trajectory line (Ben, 10 Dec; TODO 16): one rule for every screen that draws it,
//! the HUD's campus face and the web page's views. No drawing here.
//!
//! | Part | What | From |
//! |---|---|---|
//! | **bold** | where the car will drive: the plan from the car on, cut at the road ahead's stop ([`LINE_M`] at most) | `/plan`, `/ego/ahead`'s `road_m` |
//! | **faint** | the car model's own next 2 s | `/ego/trace` |
//! | its colour | the car's intent: blue just driving, orange controlling for something, grey held or unknown ([`Intent`]) | the state panel's [`Look`] |
//! | the red bar | where the front bumper stops, while it controls for something | the bold line's end |
//! | the **capsule** | the thing it controls for, as the MPC's keep-out pill (`scene-core`), orange, with its name and distance | `/world/things`, the planner's reason |
//!
//! With no plan (a person drives) the bold line is the car model's own, and there is no
//! faint one. Light is the default look on every screen; night only when asked.

use hud_core::behaviour::{self, Report, State};
use hud_core::things::Kind;
use hud_core::vehicle::MOVING;

use crate::geom::{Point, Pose};
use crate::route::Route;

/// How much of the way ahead the line shows, metres.
pub const LINE_M: f64 = 25.0;
/// Things farther than this are never the one in the way, metres.
pub const THINGS_M: f64 = 30.0;
/// How far on a moving thing's capsule reaches, seconds (the web page's Monitor's).
const CAPSULE_LOOK_S: f64 = 1.0;

/// What the car's state looks like (the HUD's state panel, `face`'s table).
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

/// The trajectory line's colour: the car's intent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Intent {
    /// Blue: just driving.
    Driving,
    /// Orange, as the panel: controlling for something.
    Reacting,
    /// Grey: the car may not drive it, or nobody knows.
    Quiet,
}

impl From<Look> for Intent {
    fn from(look: Look) -> Self {
        match look {
            Look::Clear | Look::Plain => Self::Driving,
            Look::Reacting => Self::Reacting,
            Look::Held | Look::Quiet => Self::Quiet,
        }
    }
}

/// What the panel says: its look, one or two big words, and why.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Said {
    /// Its colour, and the line's.
    pub look: Look,
    /// DRIVING, SLOWING, WAITING...
    pub headline: String,
    /// "road is clear", "person ahead".
    pub why: String,
}

impl Said {
    /// A panel's words.
    #[must_use]
    pub fn new(look: Look, headline: impl Into<String>, why: impl Into<String>) -> Self {
        Self {
            look,
            headline: headline.into(),
            why: why.into(),
        }
    }
}

fn moving(speed: f64) -> bool {
    speed.abs() > f64::from(MOVING.0)
}

/// "SLOWING" while moving, else "STOPPED".
#[must_use]
pub fn slowing(speed: f64) -> &'static str {
    if moving(speed) {
        "SLOWING"
    } else {
        "STOPPED"
    }
}

/// The navigator drives: what the behaviour planner's fresh word means (`speed`, m/s, +
/// forward). The HUD asks its other rules first (the e-stop, the locks, who drives); the
/// web page's views have only this.
#[must_use]
pub fn planner(report: &Report, speed: f64) -> Said {
    let Some(state) = report.state else {
        return Said::new(Look::Quiet, "DRIVING", "the planner's state is new to me");
    };
    let why = behaviour::why(&report.reason);
    let reacting = |headline: &str, why: String| Said::new(Look::Reacting, headline, why);
    match state {
        State::Approach | State::Stopped => reacting(slowing(speed), why),
        State::Wait if moving(speed) => reacting("SLOWING", why),
        State::Wait => reacting("WAITING", why),
        State::Go => reacting("SETTING OFF", "after a stop".to_owned()),
        State::Ask => reacting("NEEDS YOU", why),
        State::Drive if !report.warnings.is_empty() => {
            reacting("DRIVING", format!("careful: {}", report.warnings))
        }
        State::Drive if speed < -f64::from(MOVING.0) => {
            Said::new(Look::Plain, "REVERSING", "look behind the car")
        }
        State::Drive if !moving(speed) => Said::new(Look::Quiet, "STANDING", "about to drive"),
        State::Drive => Said::new(Look::Clear, "DRIVING", "road is clear"),
    }
}

/// The line on the road.
#[derive(Debug, Clone, PartialEq)]
pub struct Trajectory {
    /// Where the car will drive, on the map, from the car on: the plan, cut at the stop.
    pub bold: Vec<Point>,
    /// The car model's next 2 s, on the map; empty when the bold line is that already.
    pub faint: Vec<Point>,
    /// The colour of both.
    pub intent: Intent,
    /// Where the front bumper will stop, facing the way the line goes: the red bar. Only
    /// while the car controls for something.
    pub bar: Option<Pose>,
}

/// Where the bold line is cut: the road ahead's room (from the rear axle) and the front
/// bumper past it, metres. None with no stop ahead (`why` empty).
#[must_use]
pub fn stop_at(room: f64, why: &str, front: f64) -> Option<f64> {
    (!why.is_empty() && room.is_finite()).then(|| room.max(0.0) + front)
}

/// The trajectory line. `car`: the car on the map; `plan`: the planner's path on the map
/// (empty: none); `trace`: the car model's next 2 s on the map; `stop`: [`stop_at`]'s. A
/// person's line ([`Look::Plain`] and the rest) is only the car's own: the plan is the
/// navigator's. None with fewer than two points to draw.
#[must_use]
pub fn trajectory(
    car: Point,
    plan: &[Point],
    trace: &[Point],
    look: Look,
    stop: Option<f64>,
) -> Option<Trajectory> {
    let planned = matches!(look, Look::Clear | Look::Reacting) && plan.len() >= 2;
    let (bold, faint) = if planned {
        let ahead = Route::new(plan.iter().copied()).split(car).1;
        (ahead, cut(trace, LINE_M).0)
    } else {
        (trace.to_vec(), Vec::new())
    };
    let (bold, end) = cut(&bold, stop.unwrap_or(LINE_M).min(LINE_M));
    let bar = end.filter(|_| look == Look::Reacting && stop.is_some_and(|s| s <= LINE_M));
    (bold.len() >= 2).then(|| Trajectory {
        bold,
        faint,
        intent: look.into(),
        bar,
    })
}

/// The first `metres` of a path, and the pose at its end if it is that long.
#[must_use]
pub fn cut(path: &[Point], metres: f64) -> (Vec<Point>, Option<Pose>) {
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

/// A thing on the map, as a screen knows it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thing<'a> {
    /// The camera's name for it (`person`); empty or `unknown`: none.
    pub name: &'a str,
    /// Its middle on the map.
    pub at: Point,
    /// m/s over the ground, on the map's axes.
    pub velocity: Point,
    /// m along the map's x, and its y.
    pub size: Point,
}

/// Whether the planner's reason (`/drivers/nav/behaviour/state`'s `reason`) is about a
/// thing like this one: a person for `person`, a stop sign for `sign`, anything moving
/// for `moving` and `oncoming lane` (behaviour's pass that waits for a gap), anything at
/// all for `obstacle`.
#[must_use]
pub fn meant(reason: &str, thing: &Thing) -> bool {
    match reason {
        "person" => Kind::of(thing.name) == Kind::Person,
        "sign" | "stop_sign" => Kind::of(thing.name) == Kind::StopSign,
        "moving" | "oncoming lane" => thing.velocity.length() > f64::from(MOVING.0),
        "obstacle" | "stop_zone" => true,
        _ => false,
    }
}

/// Which of `things` the car controls for: the nearest the reason is about, ahead of the
/// rear axle (within 45 degrees either side), within [`THINGS_M`]; its index and metres.
#[must_use]
pub fn in_the_way(car: Pose, reason: &str, things: &[Thing]) -> Option<(usize, f64)> {
    things
        .iter()
        .enumerate()
        .filter(|(_, t)| meant(reason, t))
        .filter_map(|(i, t)| {
            let local = (t.at - car.position).rotated(-car.yaw);
            let far = local.length();
            (local.x > 0.0 && local.y.abs() <= local.x && far <= THINGS_M).then_some((i, far))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// Every point within `radius` of the segment `a`-`b`, on the map: the MAP's keep-out
/// pill round a thing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capsule {
    /// One end of its line.
    pub a: Point,
    /// The other (the same as `a` for a circle).
    pub b: Point,
    /// m.
    pub radius: f64,
}

/// The thing's capsule: the MPC's keep-out pill by its kind (`scene_core::Pill`), as the
/// web page's Monitor draws it. None for a box that isn't one.
#[must_use]
pub fn capsule(thing: &Thing) -> Option<Capsule> {
    let seen = scene_core::Seen {
        x: thing.at.x,
        y: thing.at.y,
        vx: thing.velocity.x,
        vy: thing.velocity.y,
        length: thing.size.x,
        width: thing.size.y,
    };
    let pill = scene_core::Pill::of(scene_core::Kind::of(thing.name), &seen, CAPSULE_LOOK_S)?;
    Some(Capsule {
        a: Point::new(pill.a.0, pill.a.1),
        b: Point::new(pill.b.0, pill.b.1),
        radius: pill.radius,
    })
}

/// The capsule's words: its name and how far it is, "person 4 m"; "something" with no name.
#[must_use]
pub fn words(name: &str, metres: f64) -> String {
    let name = name.trim();
    let name = if Kind::of(name) == Kind::Unknown {
        "something"
    } else {
        name
    };
    format!("{name} {metres:.0} m")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(n: usize, step: f64) -> Vec<Point> {
        (0..n).map(|i| Point::new(i as f64 * step, 0.0)).collect()
    }

    fn report(state: &str, reason: &str) -> Report {
        Report::from_values([("state", state), ("reason", reason), ("warnings", "-")])
    }

    #[test]
    fn the_planners_word_picks_the_look() {
        assert_eq!(planner(&report("DRIVE", "-"), 2.0).look, Look::Clear);
        assert_eq!(planner(&report("DRIVE", "-"), 2.0).why, "road is clear");
        let slowing = planner(&report("APPROACH", "person"), 2.0);
        assert_eq!(
            (
                slowing.look,
                slowing.headline.as_str(),
                slowing.why.as_str()
            ),
            (Look::Reacting, "SLOWING", "person ahead")
        );
        assert_eq!(planner(&report("WAIT", "sign"), 0.0).headline, "WAITING");
        assert_eq!(planner(&report("DRIVE", "-"), 0.0).look, Look::Quiet);
        assert_eq!(planner(&report("DRIVE", "-"), -1.0).look, Look::Plain);
        assert_eq!(planner(&report("FLY", "-"), 1.0).look, Look::Quiet);
    }

    #[test]
    fn bold_is_the_plan_cut_at_the_stop_and_faint_the_trace() {
        let plan = line(60, 1.0);
        let trace = line(5, 1.0);
        let clear =
            trajectory(Point::new(0.0, 0.0), &plan, &trace, Look::Clear, None).expect("a line");
        assert_eq!(clear.intent, Intent::Driving);
        assert!((clear.bold.last().expect("points").x - LINE_M).abs() < 1e-9);
        assert_eq!(clear.faint, trace);
        assert!(clear.bar.is_none(), "no bar while just driving");
        let stop = stop_at(8.0, "person", 3.0);
        let slowing =
            trajectory(Point::new(0.0, 0.0), &plan, &trace, Look::Reacting, stop).expect("a line");
        assert_eq!(slowing.intent, Intent::Reacting);
        let bar = slowing.bar.expect("a red bar");
        assert!((bar.position.x - 11.0).abs() < 1e-9 && bar.yaw.abs() < 1e-9);
        assert!((slowing.bold.last().expect("points").x - 11.0).abs() < 1e-9);
    }

    #[test]
    fn no_stop_reason_no_cut() {
        assert_eq!(stop_at(8.0, "", 3.0), None);
        assert_eq!(stop_at(-2.0, "sign", 3.0), Some(3.0));
        assert_eq!(stop_at(f64::NAN, "sign", 3.0), None);
    }

    #[test]
    fn a_persons_line_is_the_cars_own() {
        let plan = line(60, 1.0);
        let trace = line(5, 0.5);
        let t = trajectory(Point::new(0.0, 0.0), &plan, &trace, Look::Plain, None).expect("a line");
        assert_eq!((&t.bold, t.faint.len()), (&trace, 0));
        let held = trajectory(Point::new(0.0, 0.0), &plan, &trace, Look::Held, None);
        assert_eq!(held.map(|t| t.intent), Some(Intent::Quiet));
        assert!(trajectory(Point::new(0.0, 0.0), &[], &[], Look::Clear, None).is_none());
    }

    #[test]
    fn a_cut_path_ends_where_it_is_cut() {
        let path = [(0.0, 0.0), (0.0, 0.0), (3.0, 0.0), (3.0, 4.0)].map(|(x, y)| Point::new(x, y));
        let (points, end) = cut(&path, 5.0);
        assert_eq!(end, Some(Pose::new(3.0, 2.0, std::f64::consts::FRAC_PI_2)));
        assert_eq!(points.len(), 3);
        assert_eq!(cut(&path, 50.0).1, None);
        assert_eq!(cut(&[], 5.0), (Vec::new(), None));
        assert_eq!(cut(&line(4, 2.0), 3.0).0.len(), 3);
    }

    fn thing(name: &str, x: f64, y: f64) -> Thing<'_> {
        Thing {
            name,
            at: Point::new(x, y),
            velocity: Point::new(0.0, 0.0),
            size: Point::new(0.5, 0.5),
        }
    }

    #[test]
    fn the_thing_in_the_way_is_the_nearest_ahead_the_reason_is_about() {
        let car = Pose::new(0.0, 0.0, 0.0);
        let things = [
            thing("person", 12.0, 1.0),
            thing("person", 6.0, 0.5),
            thing("person", -3.0, 0.0),
            thing("car", 4.0, 0.0),
            thing("stop sign", 20.0, -3.0),
        ];
        assert_eq!(
            in_the_way(car, "person", &things),
            Some((1, 6.0f64.hypot(0.5)))
        );
        assert_eq!(in_the_way(car, "sign", &things).map(|w| w.0), Some(4));
        assert_eq!(in_the_way(car, "obstacle", &things).map(|w| w.0), Some(3));
        assert_eq!(in_the_way(car, "goal", &things), None);
        // Turned round, the person behind is ahead.
        let back = Pose::new(0.0, 0.0, std::f64::consts::PI);
        assert_eq!(in_the_way(back, "person", &things).map(|w| w.0), Some(2));
    }

    #[test]
    fn the_capsule_is_the_mpcs_pill() {
        let standing = capsule(&thing("person", 5.0, 1.0)).expect("a pill");
        assert_eq!(standing.a, standing.b);
        assert!((standing.radius - 0.25).abs() < 1e-9);
        let car = Thing {
            size: Point::new(4.0, 1.8),
            ..thing("car", 10.0, 0.0)
        };
        let long = capsule(&car).expect("a pill");
        assert!((long.a.distance(long.b).0 - 2.2).abs() < 1e-9);
        assert!((long.radius - 0.9).abs() < 1e-9);
        let walking = Thing {
            velocity: Point::new(0.0, 1.2),
            ..thing("person", 5.0, 1.0)
        };
        let w = capsule(&walking).expect("a pill");
        assert!((w.b.y - 2.2).abs() < 1e-9, "a second on along its way");
        assert_eq!(words("person", 4.4), "person 4 m");
        assert_eq!(words("unknown", 7.0), "something 7 m");
    }
}
