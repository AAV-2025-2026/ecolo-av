//! The trajectory line in the browser's views (TODO 16): map-core's `trajectory` rule, the
//! HUD's, on what `aav_web` sends. No Bevy, tested; `aav_web_views` draws it.
//!
//! | Drawn | From |
//! |---|---|
//! | bold: where the car will drive, cut at the stop | the `plan` frame, the `ahead` frame's `stop_m` |
//! | faint: the car model's next 2 s | the `ahead` frame's `trace` |
//! | the colour: blue, orange, grey | the `ahead` frame's `look` (the behaviour planner, read by `aav_web` as the HUD reads it) |
//! | the red bar | the bold line's end, while the car controls for something |
//! | the orange capsule, its name and distance | the `things` frame: the one the planner's `reason` is about |
//! | the panel: DRIVING, road is clear | the `ahead` frame's `headline` and `why` |
//!
//! An `ahead` frame older than [`STALE_S`] is no news: the panel says so, the line goes grey.

use map_core::{
    geom::{Point, Pose},
    trajectory::{self, Capsule, Look, Trajectory},
};

use crate::view::ViewModel;

/// An `ahead` frame older than this, seconds, is no news (it comes at 10 Hz).
pub const STALE_S: f64 = 1.0;

/// What a view draws for the line.
#[derive(Debug, Clone, PartialEq)]
pub struct LineView {
    /// The panel's colour, and the line's.
    pub look: Look,
    /// One or two big words.
    pub headline: String,
    /// Why, small.
    pub why: String,
    /// The line itself; `None` with nothing to draw.
    pub line: Option<Trajectory>,
    /// The thing in the way: its capsule on the map, and its words ("person 4 m").
    pub capsule: Option<(Capsule, String)>,
}

/// A look's word from the wire; an unknown one is grey.
#[must_use]
pub fn look_of(word: &str) -> Look {
    match word {
        "clear" => Look::Clear,
        "reacting" => Look::Reacting,
        "held" => Look::Held,
        "plain" => Look::Plain,
        _ => Look::Quiet,
    }
}

/// The line, the panel and the capsule, now (the feed's seconds). `None` with no car.
#[must_use]
pub fn line(model: &ViewModel, now: f64) -> Option<LineView> {
    let car = model.car_now(now)?;
    let car = Pose::new(car.x, car.y, car.yaw);
    let fresh = model
        .ahead
        .as_ref()
        .filter(|(_, at)| now - at <= STALE_S)
        .map(|(a, _)| a);
    let Some(ahead) = fresh else {
        let why = if model.ahead.is_some() {
            "the road ahead: silent"
        } else {
            "the road ahead: never heard"
        };
        return Some(LineView {
            look: Look::Quiet,
            headline: "NO DATA".into(),
            why: why.into(),
            line: None,
            capsule: None,
        });
    };
    let look = look_of(&ahead.look);
    let point = |p: &[f64; 2]| Point::new(p[0], p[1]);
    let plan: Vec<Point> = model.plan.iter().map(point).collect();
    let trace: Vec<Point> = ahead.trace.iter().map(point).collect();
    let line = trajectory::trajectory(car.position, &plan, &trace, look, ahead.stop_m);
    let capsule = (look == Look::Reacting)
        .then(|| in_the_way(model, car, &ahead.reason))
        .flatten();
    Some(LineView {
        look,
        headline: ahead.headline.clone(),
        why: ahead.why.clone(),
        line,
        capsule,
    })
}

/// The thing the planner's reason is about, as its capsule on the map and its words.
fn in_the_way(model: &ViewModel, car: Pose, reason: &str) -> Option<(Capsule, String)> {
    let things: Vec<trajectory::Thing> = model
        .things
        .iter()
        .map(|t| trajectory::Thing {
            name: &t.kind,
            at: Point::new(t.x, t.y),
            velocity: Point::new(t.yaw.cos(), t.yaw.sin()) * t.speed,
            size: Point::new(t.l, t.w),
        })
        .collect();
    let (i, far) = trajectory::in_the_way(car, reason, &things)?;
    let thing = &model.things[i];
    // The pill in the thing's own frame (its box along x), then turned onto the map.
    let own = trajectory::Thing {
        at: Point::new(0.0, 0.0),
        ..things[i]
    };
    let pill = trajectory::capsule(&own)?;
    let place = Pose::new(thing.x, thing.y, thing.yaw);
    let capsule = Capsule {
        a: place.transform(pill.a),
        b: place.transform(pill.b),
        radius: pill.radius,
    };
    Some((capsule, trajectory::words(&thing.kind, far)))
}

#[cfg(test)]
mod tests {
    use views_wire::{Ahead, Pose as WirePose, Thing};

    use super::*;

    fn model(look: &str, reason: &str, stop: Option<f64>) -> ViewModel {
        let mut m = ViewModel::default();
        m.car = Some((
            WirePose {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
                v: 0.0,
                stamp: 0.0,
            },
            10.0,
        ));
        m.plan = (0..60).map(|i| [f64::from(i), 0.0]).collect();
        m.things = vec![Thing {
            id: 3,
            kind: "car".into(),
            x: 12.0,
            y: 0.0,
            l: 4.0,
            w: 1.8,
            yaw: std::f64::consts::FRAC_PI_2,
            speed: 0.0,
        }];
        m.ahead = Some((
            Ahead {
                look: look.into(),
                headline: "SLOWING".into(),
                why: "something in the way".into(),
                reason: reason.into(),
                stop_m: stop,
                trace: vec![[0.0, 0.0], [1.0, 0.0], [2.0, 0.1]],
            },
            10.0,
        ));
        m
    }

    #[test]
    fn reacting_is_orange_to_the_bar_round_the_thing_in_the_way() {
        let v = line(&model("reacting", "obstacle", Some(9.0)), 10.2).expect("a view");
        assert_eq!(v.look, Look::Reacting);
        let l = v.line.expect("a line");
        assert_eq!(l.intent, trajectory::Intent::Reacting);
        assert!((l.bar.expect("a bar").position.x - 9.0).abs() < 1e-9);
        assert_eq!(l.faint.len(), 3);
        let (pill, words) = v.capsule.expect("a capsule");
        assert_eq!(words, "car 12 m");
        // The car's box turned a quarter: its pill runs along the map's y.
        assert!((pill.a.x - 12.0).abs() < 1e-9 && (pill.a.y - pill.b.y).abs() > 2.0);
        assert!((pill.radius - 0.9).abs() < 1e-9);
    }

    #[test]
    fn something_moving_is_the_thing_by_its_speed() {
        // The planner waits for something moving (a P2P world walker): only a moving thing.
        let mut m = model("reacting", "moving", Some(0.0));
        assert!(line(&m, 10.0).expect("a view").capsule.is_none());
        m.things[0].speed = 1.2;
        let (_, words) = line(&m, 10.0).expect("a view").capsule.expect("a capsule");
        assert_eq!(words, "car 12 m");
    }

    #[test]
    fn just_driving_is_blue_with_no_capsule() {
        let v = line(&model("clear", "", None), 10.0).expect("a view");
        assert_eq!(v.look, Look::Clear);
        let l = v.line.expect("a line");
        assert_eq!((l.intent, l.bar), (trajectory::Intent::Driving, None));
        assert!(v.capsule.is_none());
    }

    #[test]
    fn old_news_is_grey_and_says_so() {
        let v = line(&model("clear", "", None), 12.0).expect("a view");
        assert_eq!(
            (v.look, v.why.as_str()),
            (Look::Quiet, "the road ahead: silent")
        );
        assert!(v.line.is_none());
        let mut never = model("clear", "", None);
        never.ahead = None;
        let v = line(&never, 10.0).expect("a view");
        assert_eq!(v.why, "the road ahead: never heard");
        assert!(line(&ViewModel::default(), 10.0).is_none(), "no car");
        assert_eq!(look_of("purple"), Look::Quiet);
    }
}
