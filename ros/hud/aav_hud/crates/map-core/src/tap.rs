//! Tap to go: a tap on the map drops a pin and shows a card, and only the card's GO sends
//! a goal, the same goal the place search sends.
//!
//! ```text
//!   tap the map --> pin + card --GO--> the goal is sent (/goal_pose)
//!                      |  ^                (only while nothing holds it: [`Hold`])
//!                      |  +-- another tap: the pin moves
//!                      +-- CANCEL or Esc: gone
//! ```
//!
//! - A drag is not a tap ([`Gesture`]): the finger moved, so the map moves.
//! - GO waits a moment after the card comes ([`GO_AFTER`]): a double tap never sends.
//! - [`hold`] says why the car can't take a goal now, in plain words: what the window
//!   hears. It is only a hint for the person. The locks themselves are in the car and
//!   hold it whatever this window thinks.

use std::{
    fmt,
    time::{Duration, Instant},
};

use hud_core::{
    format,
    gate::{Gate, Sensors},
    health::Health,
};

use crate::{
    config::Topic,
    destination::{goal_for, Refusal},
    geom::{Point, Pose},
    state::MapState,
    stops::{NoStop, Target},
    view::ScreenPoint,
};

/// A finger may shake this far and still be a tap, pixels at the window's own scale.
const SHAKE_PX: f64 = 8.0;
/// GO works this long after the card came.
pub const GO_AFTER: Duration = Duration::from_millis(600);

/// The finger (or the mouse) on the map, from down to up: a tap or a drag.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Gesture {
    /// Up.
    #[default]
    Up,
    /// Down here, and not moved yet.
    Down(ScreenPoint),
    /// It moved: the map goes with it. Where it was last.
    Dragging(ScreenPoint),
}

impl Gesture {
    /// The finger came down on the map.
    pub fn press(&mut self, at: ScreenPoint) {
        *self = Self::Down(at);
    }

    /// It is at `at` now. How far the map moves with it, once it is a drag: all of the
    /// way from where it came down, so the map stays under the finger. `scale`: the
    /// window's, 1 at 1600 x 900.
    #[must_use]
    pub fn moved(&mut self, at: ScreenPoint, scale: f64) -> Option<(f64, f64)> {
        let from = match *self {
            Self::Up => return None,
            Self::Down(p) if (at.x - p.x).hypot(at.y - p.y) <= SHAKE_PX * scale => return None,
            Self::Down(p) | Self::Dragging(p) => p,
        };
        *self = Self::Dragging(at);
        Some((at.x - from.x, at.y - from.y))
    }

    /// The finger went up: where it tapped, if it never moved.
    pub fn release(&mut self) -> Option<ScreenPoint> {
        match std::mem::take(self) {
            Self::Down(at) => Some(at),
            Self::Up | Self::Dragging(_) => None,
        }
    }
}

/// Why GO is off.
#[derive(Debug, Clone, PartialEq)]
pub enum Hold {
    /// The e-stop is on.
    EStop,
    /// The car's own status never came, or stopped: no car is there to take a goal.
    CarQuiet,
    /// The list of locks stopped coming: one may be on that nobody told us of.
    LocksQuiet,
    /// The sensor watchdog holds the navigator.
    Sensors(String),
    /// One of the other locks holds it.
    Lock(String),
    /// The gate in front of the car is shut.
    Gate(String),
    /// The car's position is old.
    OldPosition(Duration),
    /// The car's position isn't on this map.
    OtherFrame(String),
    /// Nowhere to stop.
    NoStop(NoStop),
    /// The navigator can't take it as a goal.
    Refused(Refusal),
}

impl fmt::Display for Hold {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EStop => write!(f, "The E-STOP is on: clear it first"),
            Self::CarQuiet => write!(f, "Nothing heard from the car"),
            Self::LocksQuiet => write!(f, "The lock list went silent"),
            Self::Sensors(what) => write!(f, "The sensor watchdog says stop: {what}"),
            Self::Lock(which) => write!(f, "A lock holds the car: {which}"),
            Self::Gate(why) => write!(f, "The gate to the car is shut: {why}"),
            Self::OldPosition(age) => {
                let age = format::health(Health::Stale(*age));
                write!(f, "The car doesn't know where it is: position {age}")
            }
            Self::OtherFrame(frame) => write!(f, "The car's position is in {frame}, not this map"),
            Self::NoStop(why) => why.fmt(f),
            Self::Refused(why) => why.fmt(f),
        }
    }
}

/// Locks that let go by themselves while the car drives its route: at a stop sign, behind
/// something in the way. A goal can be sent meanwhile.
const PASSING_LOCKS: [&str; 2] = ["stop_sign", "stop_zone"];

/// What keeps the car from taking any goal now, as far as this window hears; the first
/// thing a person must see to.
///
/// Every backend sends the car's status, so never hearing it holds. Any other topic never
/// heard holds nothing: not every run has it. Once heard, going silent holds, and the
/// last locks and e-stop told still count.
#[must_use]
pub fn hold(s: &MapState, now: Instant) -> Option<Hold> {
    let heard = |t| s.health(t, now);
    let locks = s.debug.mux.as_ref().map_or(&[][..], |m| &m.locks);
    let named = |lock: &str| lock.split(' ').next().unwrap_or_default().to_owned();
    let estop = s.debug.vehicle.is_some_and(|v| v.estop_active);
    if estop || locks.iter().any(|l| named(l) == "estop") {
        return Some(Hold::EStop);
    }
    if !heard(Topic::Vehicle).is_ok() {
        return Some(Hold::CarQuiet);
    }
    match heard(Topic::Watchdog) {
        Health::Stale(_) => return Some(Hold::Sensors("it went silent".to_owned())),
        Health::Ok(_) => {
            if let Some(Sensors::Held { input, state }) = s.watchdog.as_deref().map(Sensors::parse)
            {
                return Some(Hold::Sensors(format!("{input} {state}")));
            }
        }
        Health::Never => {}
    }
    if let Some(lock) = locks
        .iter()
        .find(|l| !PASSING_LOCKS.contains(&named(l).as_str()))
    {
        return Some(Hold::Lock(crate::debug::lock_words(lock)));
    }
    if matches!(heard(Topic::MuxState), Health::Stale(_)) {
        return Some(Hold::LocksQuiet);
    }
    match (heard(Topic::Gate), s.debug.gate.as_deref().map(Gate::parse)) {
        (Health::Stale(_), _) => return Some(Hold::Gate("it went silent".to_owned())),
        (Health::Ok(_), Some(Gate::Wait(why) | Gate::Stop(why))) => {
            return Some(Hold::Gate(why));
        }
        _ => {}
    }
    if let Health::Stale(age) = heard(Topic::Odom) {
        return Some(Hold::OldPosition(age));
    }
    s.car
        .as_ref()
        .filter(|c| !c.frame.is_empty() && c.frame != s.frame())
        .map(|c| Hold::OtherFrame(c.frame.clone()))
}

/// The goal at a place in the map frame now, or why not: the one check before any goal this
/// window sends, from a tap or from the search box.
///
/// # Errors
///
/// [`Hold`]: the car can't take a goal, or the place is off the navigation map.
pub fn place_goal(place: Point, s: &MapState, now: Instant) -> Result<Pose, Hold> {
    if let Some(hold) = hold(s, now) {
        return Err(hold);
    }
    let map = s.grid.as_ref().map(|g| &g.info);
    goal_for(place, s.car_position(), map).map_err(Hold::Refused)
}

/// The goal for a target now, or why GO is off.
///
/// # Errors
///
/// [`Hold`]: the car can't take a goal, there is nowhere to stop, or the stop is off the
/// navigation map.
pub fn goal(target: &Target, s: &MapState, now: Instant) -> Result<Pose, Hold> {
    // First the place itself: off the map is a better reason than no road there.
    let goal = place_goal(target.pin(), s, now)?;
    let stop = target.stop.as_ref().map_err(|e| Hold::NoStop(*e))?;
    Ok(Pose {
        yaw: stop.yaw.unwrap_or(goal.yaw),
        ..goal
    })
}

/// The pin someone dropped, and its card.
#[derive(Debug, Clone, PartialEq)]
pub struct Pin {
    /// Where to.
    pub target: Target,
    since: Instant,
}

impl Pin {
    /// A pin dropped now.
    #[must_use]
    pub fn new(target: Target, now: Instant) -> Self {
        Self { target, since: now }
    }

    /// Whether the card has been there long enough for GO to work.
    #[must_use]
    pub fn is_armed(&self, now: Instant) -> bool {
        now.saturating_duration_since(self.since) >= GO_AFTER
    }

    /// GO was pressed: the goal to send. None while it is too soon after the card came,
    /// or something holds the car.
    #[must_use]
    pub fn go(&self, s: &MapState, now: Instant) -> Option<Pose> {
        self.is_armed(now)
            .then(|| goal(&self.target, s, now).ok())
            .flatten()
    }
}

#[cfg(test)]
mod tests {
    use hud_core::{units::MetresPerSecond, vehicle::VehicleStatus};

    use super::*;
    use crate::{
        config::MapConfig,
        debug::MuxReport,
        grid::{Grid, GridInfo},
        state::{Car, Update},
        stops::Stop,
    };

    #[test]
    fn a_still_finger_taps() {
        let mut g = Gesture::default();
        g.press(ScreenPoint::new(100.0, 100.0));
        assert_eq!(g.moved(ScreenPoint::new(103.0, 104.0), 1.0), None);
        assert_eq!(g.release(), Some(ScreenPoint::new(100.0, 100.0)));
        assert_eq!(g.release(), None);
    }

    #[test]
    fn a_drag_is_never_a_tap_even_back_where_it_began() {
        let mut g = Gesture::default();
        g.press(ScreenPoint::new(100.0, 100.0));
        let far = ScreenPoint::new(130.0, 100.0);
        assert_eq!(g.moved(far, 1.0), Some((30.0, 0.0)));
        let back = ScreenPoint::new(100.0, 100.0);
        assert_eq!(g.moved(back, 1.0), Some((-30.0, 0.0)));
        assert_eq!(g.moved(back, 1.0), Some((0.0, 0.0)));
        assert_eq!(g.release(), None);
    }

    #[test]
    fn a_big_screen_lets_a_finger_shake_more() {
        let mut g = Gesture::default();
        g.press(ScreenPoint::new(0.0, 0.0));
        assert_eq!(g.moved(ScreenPoint::new(12.0, 0.0), 2.0), None);
        assert!(g.moved(ScreenPoint::new(20.0, 0.0), 2.0).is_some());
        // Nothing pressed on the map: nothing moves.
        assert_eq!(
            Gesture::default().moved(ScreenPoint::new(9.0, 9.0), 1.0),
            None
        );
    }

    fn at(x: f64, y: f64, yaw: Option<f64>) -> Target {
        Target {
            title: "Campus Avenue".into(),
            code: None,
            tapped: Point::new(x, y),
            stop: Ok(Stop {
                at: Point::new(x, y),
                yaw,
                road: None,
            }),
        }
    }

    /// A 100 m map, a car at (10, 10), everything well.
    fn ready(now: Instant) -> MapState {
        let mut s = MapState::new(MapConfig::default());
        let info = GridInfo {
            resolution: 1.0,
            width: 100,
            height: 100,
            origin: Pose::new(0.0, 0.0, 0.0),
        };
        let grid = Grid::new(info, "map".into(), vec![0; 100 * 100]).expect("a grid");
        s.apply(Update::Map(grid), now);
        s.apply(
            Update::Car(Car {
                pose: Pose::new(10.0, 10.0, 0.0),
                speed: MetresPerSecond(0.0),
                frame: "map".into(),
            }),
            now,
        );
        s.apply(Update::Watchdog("OK".into()), now);
        s.apply(Update::Gate("OPEN - sim: every source SIM".into()), now);
        s.apply(Update::Vehicle(VehicleStatus::default()), now);
        s.apply(Update::MuxState(MuxReport::default()), now);
        s
    }

    fn held(s: &MapState, now: Instant) -> Option<Hold> {
        goal(&at(50.0, 10.0, None), s, now).err()
    }

    #[test]
    fn all_well_gives_the_searchs_own_goal() {
        let now = Instant::now();
        let s = ready(now);
        let g = goal(&at(10.0, 50.0, None), &s, now).expect("a goal");
        assert_eq!(g.position, Point::new(10.0, 50.0));
        assert!((g.yaw - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        // On a road it faces the way its lane is driven.
        let g = goal(&at(10.0, 50.0, Some(1.0)), &s, now).expect("a goal");
        assert_eq!(g.yaw, 1.0);
    }

    #[test]
    fn go_waits_a_moment_so_a_double_tap_never_sends() {
        let now = Instant::now();
        let s = ready(now);
        let pin = Pin::new(at(50.0, 10.0, None), now);
        assert_eq!(pin.go(&s, now + Duration::from_millis(200)), None);
        assert!(pin.go(&s, now + GO_AFTER).is_some());
    }

    #[test]
    fn every_lock_holds_go_and_says_why() {
        let now = Instant::now();
        let lock = |locks: &str| Update::MuxState(MuxReport::from_values("", [("locks", locks)]));
        let cases = [
            (lock("estop 255, sensors 30"), "E-STOP"),
            (lock("geofence 60"), "GEOFENCE"),
            (lock("no_timeout 250"), "OLD FIRMWARE"),
            (lock("something_new 99"), "SOMETHING_NEW"),
            (
                Update::Watchdog("STOP: gps STALE (2 s)".into()),
                "gps STALE",
            ),
            (
                Update::Vehicle(VehicleStatus {
                    estop_active: true,
                    ..VehicleStatus::default()
                }),
                "E-STOP",
            ),
            (
                Update::Gate("STOP - target car needs REAL - gps is SIM - latched: /x".into()),
                "gate",
            ),
            (Update::Gate("WAIT - car: no gps yet".into()), "gate"),
        ];
        for (news, words) in cases {
            let mut s = ready(now);
            s.apply(news.clone(), now);
            let why = held(&s, now).expect("a hold").to_string();
            assert!(why.contains(words), "{news:?}: {why}");
            let pin = Pin::new(at(50.0, 10.0, None), now);
            assert_eq!(pin.go(&s, now + GO_AFTER), None, "{news:?}");
        }
    }

    #[test]
    fn a_stop_sign_or_something_ahead_holds_no_goal() {
        let now = Instant::now();
        let mut s = ready(now);
        let locks = [("locks", "stop_zone 35, stop_sign 20")];
        s.apply(Update::MuxState(MuxReport::from_values("", locks)), now);
        assert_eq!(held(&s, now), None);
        // A warning stops nothing.
        s.apply(Update::Watchdog("WARN: camera STALE (3 s)".into()), now);
        assert_eq!(held(&s, now), None);
    }

    #[test]
    fn silence_holds_but_never_heard_does_not() {
        let now = Instant::now();
        let later = now + Duration::from_secs(10);
        let car = |frame: &str| {
            Update::Car(Car {
                pose: Pose::new(10.0, 10.0, 0.0),
                speed: MetresPerSecond(0.0),
                frame: frame.into(),
            })
        };
        assert_eq!(held(&ready(now), later), Some(Hold::CarQuiet));

        let grid = ready(now).grid.expect("a grid");
        let mut s = MapState::new(MapConfig::default());
        // No car's status yet: no car to take the goal.
        assert_eq!(held(&s, now), Some(Hold::CarQuiet));
        let status = || Update::Vehicle(VehicleStatus::default());
        s.apply(status(), now);
        assert_eq!(held(&s, now), Some(Hold::Refused(Refusal::NoMap)));
        s.apply(Update::Map(grid), now);
        assert_eq!(held(&s, now), Some(Hold::Refused(Refusal::NoCar)));
        s.apply(car("map"), now);
        assert_eq!(held(&s, now), None);
        s.apply(status(), later);
        assert!(matches!(held(&s, later), Some(Hold::OldPosition(_))));
        s.apply(car("odom"), later);
        assert_eq!(held(&s, later), Some(Hold::OtherFrame("odom".into())));
        s.apply(car("map"), later);
        s.apply(Update::Watchdog("OK".into()), now);
        assert!(matches!(held(&s, later), Some(Hold::Sensors(_))));
    }

    #[test]
    fn a_silent_lock_list_holds_and_its_last_locks_still_count() {
        let now = Instant::now();
        let later = now + Duration::from_secs(10);
        for (locks, want) in [
            ("none", Hold::LocksQuiet),
            ("stop_sign 20", Hold::LocksQuiet),
            ("estop 255", Hold::EStop),
            ("geofence 60", Hold::Lock("GEOFENCE".into())),
        ] {
            let mut s = ready(now);
            let mux = MuxReport::from_values("", [("locks", locks)]);
            s.apply(Update::MuxState(mux), now);
            // Everything else goes on talking.
            s.apply(Update::Vehicle(VehicleStatus::default()), later);
            s.apply(Update::Watchdog("OK".into()), later);
            s.apply(Update::Gate("OPEN - sim: every source SIM".into()), later);
            assert_eq!(held(&s, later), Some(want), "{locks}");
        }
    }

    #[test]
    fn a_searched_place_is_held_by_what_holds_a_tap() {
        let now = Instant::now();
        let place = Point::new(50.0, 10.0);
        let mut s = ready(now);
        assert!(place_goal(place, &s, now).is_ok());
        s.apply(
            Update::MuxState(MuxReport::from_values("", [("locks", "geofence 60")])),
            now,
        );
        let locked = place_goal(place, &s, now);
        assert_eq!(locked, Err(Hold::Lock("GEOFENCE".into())));
        let estop = VehicleStatus {
            estop_active: true,
            ..VehicleStatus::default()
        };
        s.apply(Update::Vehicle(estop), now);
        assert_eq!(place_goal(place, &s, now), Err(Hold::EStop));
    }

    #[test]
    fn off_the_map_or_nowhere_to_stop() {
        let now = Instant::now();
        let s = ready(now);
        assert!(matches!(
            goal(&at(150.0, 10.0, None), &s, now),
            Err(Hold::Refused(Refusal::OutsideMap { .. }))
        ));
        let mut nowhere = at(50.0, 10.0, None);
        nowhere.stop = Err(NoStop::NoRoad);
        assert_eq!(goal(&nowhere, &s, now), Err(Hold::NoStop(NoStop::NoRoad)));
    }
}
