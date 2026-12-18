//! The world link's own side (section 2, "Its own body"): the car's own body from its pose,
//! the wall stamp of a virtual car's truth, and whether its sim keeps real time.
//!
//! | Item | Does |
//! |---|---|
//! | [`car_body`] | the car's box from its `base_link` pose and speed: centred on the ground, map-frame twist |
//! | [`base_of`] | back from a car body's centre to its `base_link` (to place `model://car`) |
//! | [`wall_stamp`] | wall now − (sim now − truth stamp), worked out on every truth message |
//! | [`Pace`] | a sim under 0.9 of real time for 5 s is `slow` |
//! | [`OwnKind`] | what the link carries (`car_kind`): the real car, a virtual car, a drone or a robot (RavenBody) |

use std::collections::VecDeque;

use std::fmt;
use std::str::FromStr;

use crate::body::{Body, BodyKind, Seconds, Shape, Size, State};
use crate::table::PeerKind;

/// A sim slower than this share of real time is slow...
pub const SLOW_PACE: f64 = 0.9;
/// ...over this long.
pub const PACE_WINDOW: Seconds = Seconds(5.0);

/// A car as the link sees it: where its `base_link` is and how it moves (body frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarPose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// Forward speed in `base_link`, m/s.
    pub speed: f64,
    /// Turn rate, rad/s.
    pub turn: f64,
}

/// The car's measurements: `vehicle.yaml` `body`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarShape {
    pub size: Size,
    /// The rear bumper behind the rear axle (`base_link`), m.
    pub rear_overhang: f64,
}

impl CarShape {
    /// How far ahead of `base_link` the box's centre is, m.
    #[must_use]
    pub fn centre_ahead(&self) -> f64 {
        self.size.length / 2.0 - self.rear_overhang
    }
}

/// The car's own body: its box centred on the ground under the box's middle, the twist in
/// the map frame (the centre's own velocity, so a turning car's centre sweeps).
#[must_use]
pub fn car_body(id: String, pose: CarPose, shape: CarShape, colour: String) -> Body {
    let (s, c) = pose.yaw.sin_cos();
    let ahead = shape.centre_ahead();
    // v_centre = v_base + w x r, with r = ahead along the heading.
    let vx = pose.speed * c - pose.turn * ahead * s;
    let vy = pose.speed * s + pose.turn * ahead * c;
    Body {
        id,
        kind: BodyKind::Car,
        shape: Shape::Box,
        size: shape.size,
        state: State {
            x: pose.x + ahead * c,
            y: pose.y + ahead * s,
            yaw: pose.yaw,
            vx,
            vy,
            wz: pose.turn,
            ..State::default()
        },
        colour,
    }
}

/// A car body's `base_link` pose (x, y, yaw), for a model whose origin is there.
#[must_use]
pub fn base_of(state: &State, shape: CarShape) -> (f64, f64, f64) {
    let (s, c) = state.yaw.sin_cos();
    let ahead = shape.centre_ahead();
    (state.x - ahead * c, state.y - ahead * s, state.yaw)
}

/// A truth stamped `truth` in sim time, heard when the sim's clock said `sim_now` and the
/// wall said `wall_now`: when it was true, on the wall clock. Worked out every time, so a
/// sim that slows never carries an old offset.
#[must_use]
pub fn wall_stamp(truth: Seconds, sim_now: Seconds, wall_now: Seconds) -> Seconds {
    Seconds(wall_now.0 - (sim_now.0 - truth.0).max(0.0))
}

/// Whether a sim keeps real time: the sim clock against the wall over the last 5 s.
#[derive(Clone, Debug, Default)]
pub struct Pace {
    /// (wall, sim), oldest first.
    heard: VecDeque<(Seconds, Seconds)>,
}

impl Pace {
    /// The sim's clock said `sim` when the wall said `wall`.
    pub fn hear(&mut self, wall: Seconds, sim: Seconds) {
        self.heard.push_back((wall, sim));
        while self
            .heard
            .front()
            .is_some_and(|(w, _)| wall.0 - w.0 > PACE_WINDOW.0 + 1.0)
        {
            self.heard.pop_front();
        }
    }

    /// Sim seconds per wall second over the window, once a whole window was heard.
    #[must_use]
    pub fn pace(&self) -> Option<f64> {
        let (&(w0, s0), &(w1, s1)) = (self.heard.front()?, self.heard.back()?);
        let span = w1.0 - w0.0;
        (span >= PACE_WINDOW.0).then(|| (s1.0 - s0.0) / span)
    }

    /// Under 0.9 of real time for the whole window.
    #[must_use]
    pub fn slow(&self) -> bool {
        self.pace().is_some_and(|p| p < SLOW_PACE)
    }
}

/// What a world link carries: its `car_kind` parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OwnKind {
    /// The car itself, its pose from localization.
    RealCar,
    /// A virtual car in Ravensim.
    VirtualCar,
    /// A drone in Ravensim (RavenBody step 8): in the air, its height carried.
    Drone,
    /// A robot that is not a car in Ravensim (RavenBody step 7).
    Robot,
}

/// A `car_kind` that is none of them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnknownKind(pub String);

impl fmt::Display for UnknownKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "car_kind:={}: real, virtual, drone or robot", self.0)
    }
}

impl std::error::Error for UnknownKind {}

impl FromStr for OwnKind {
    type Err = UnknownKind;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "real" => Ok(Self::RealCar),
            "virtual" => Ok(Self::VirtualCar),
            "drone" => Ok(Self::Drone),
            "robot" => Ok(Self::Robot),
            other => Err(UnknownKind(other.to_owned())),
        }
    }
}

impl OwnKind {
    /// Only the real car is real: everything else is Ravensim's.
    #[must_use]
    pub fn is_real(self) -> bool {
        self == Self::RealCar
    }

    /// The peer's kind in its notes.
    #[must_use]
    pub fn peer(self) -> PeerKind {
        match self {
            Self::RealCar => PeerKind::RealCar,
            Self::VirtualCar => PeerKind::VirtualCar,
            Self::Drone => PeerKind::Drone,
            Self::Robot => PeerKind::Other,
        }
    }

    /// Its body's kind.
    #[must_use]
    pub fn body(self) -> BodyKind {
        match self {
            Self::RealCar | Self::VirtualCar => BodyKind::Car,
            Self::Drone => BodyKind::Drone,
            Self::Robot => BodyKind::Other,
        }
    }

    /// Its body's last name: `<peer>/car`, `<peer>/drone`, `<peer>/robot`.
    #[must_use]
    pub fn body_name(self) -> &'static str {
        match self {
            Self::RealCar | Self::VirtualCar => "car",
            Self::Drone => "drone",
            Self::Robot => "robot",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_kind_names_its_peer_and_body() {
        assert_eq!("real".parse(), Ok(OwnKind::RealCar));
        assert!("real".parse::<OwnKind>().is_ok_and(OwnKind::is_real));
        let drone: OwnKind = "drone".parse().expect("a kind");
        assert_eq!(
            (drone.peer(), drone.body(), drone.body_name()),
            (PeerKind::Drone, BodyKind::Drone, "drone")
        );
        let robot: OwnKind = "robot".parse().expect("a kind");
        assert_eq!(
            (robot.body(), robot.body_name()),
            (BodyKind::Other, "robot")
        );
        assert!(!robot.is_real());
        assert_eq!(
            "virtual".parse::<OwnKind>().map(OwnKind::body),
            Ok(BodyKind::Car)
        );
        assert!("boat".parse::<OwnKind>().is_err());
    }

    const SHAPE: CarShape = CarShape {
        size: Size {
            length: 2.121,
            width: 1.015,
            height: 1.72,
        },
        rear_overhang: 0.40,
    };

    fn pose(x: f64, y: f64, yaw: f64, speed: f64, turn: f64) -> CarPose {
        CarPose {
            x,
            y,
            yaw,
            speed,
            turn,
        }
    }

    #[test]
    fn the_body_sits_ahead_of_the_rear_axle_and_back_again() {
        let b = car_body(
            "a/car".into(),
            pose(1.0, 2.0, std::f64::consts::FRAC_PI_2, 0.0, 0.0),
            SHAPE,
            "#ffffff".into(),
        );
        let ahead = 2.121 / 2.0 - 0.40;
        assert!((b.state.x - 1.0).abs() < 1e-9);
        assert!((b.state.y - (2.0 + ahead)).abs() < 1e-9);
        let (x, y, yaw) = base_of(&b.state, SHAPE);
        assert!((x - 1.0).abs() < 1e-9 && (y - 2.0).abs() < 1e-9);
        assert!((yaw - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn a_turning_car_moved_on_keeps_its_centre_on_the_arc() {
        // 3 m/s, 0.5 rad/s: the centre predicted 0.5 s ahead matches the base moved there.
        let start = pose(0.0, 0.0, 0.0, 3.0, 0.5);
        let b = car_body("a/car".into(), start, SHAPE, String::new());
        let later = b.state.advanced(Seconds(0.5));
        let base = State {
            vx: 3.0,
            wz: 0.5,
            ..State::default()
        }
        .advanced(Seconds(0.5));
        let want = car_body(
            "a/car".into(),
            pose(base.x, base.y, base.yaw, 3.0, 0.5),
            SHAPE,
            String::new(),
        );
        assert!(later.distance_to(want.state.x, want.state.y) < 1e-6);
    }

    #[test]
    fn the_wall_stamp_is_worked_out_on_every_message() {
        // Truth 0.1 s old in sim time, heard at wall 1000: true at wall 999.9.
        let w = wall_stamp(Seconds(41.9), Seconds(42.0), Seconds(1000.0));
        assert!((w.0 - 999.9).abs() < 1e-9);
        // The sim slowed: a new offset, not the first one carried.
        let w = wall_stamp(Seconds(43.0), Seconds(43.0), Seconds(1010.0));
        assert!((w.0 - 1010.0).abs() < 1e-9);
    }

    #[test]
    fn a_sim_at_real_time_is_not_slow_one_at_half_is() {
        let mut fine = Pace::default();
        let mut half = Pace::default();
        assert!(!half.slow());
        for k in 0..=60 {
            let wall = 100.0 + f64::from(k) * 0.1;
            fine.hear(Seconds(wall), Seconds(f64::from(k) * 0.1));
            half.hear(Seconds(wall), Seconds(f64::from(k) * 0.05));
        }
        assert!(!fine.slow());
        assert!(half.slow());
        assert!((half.pace().unwrap_or(0.0) - 0.5).abs() < 1e-6);
    }
}
