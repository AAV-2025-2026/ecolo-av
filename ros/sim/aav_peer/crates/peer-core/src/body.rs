//! A body: one thing in the shared world (a car, a person, a cone, a drone), and the one
//! message a peer sends with all of its bodies (`aav_interfaces/WorldBodies`, section 1).

use std::fmt;

/// Seconds: a time or a span. Wall-clock times are seconds since 1970 (UTC).
#[derive(Clone, Copy, Debug, Default, PartialEq, PartialOrd)]
pub struct Seconds(pub f64);

/// What a body is (`Body.kind`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BodyKind {
    Car,
    Person,
    Cyclist,
    Cone,
    Drone,
    Other,
}

impl BodyKind {
    /// `Body.CAR` .. `Body.OTHER`; an unknown code is `Other`.
    #[must_use]
    pub fn from_code(code: u8) -> Self {
        match code {
            0 => Self::Car,
            1 => Self::Person,
            2 => Self::Cyclist,
            3 => Self::Cone,
            4 => Self::Drone,
            _ => Self::Other,
        }
    }

    /// The message's code.
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Self::Car => 0,
            Self::Person => 1,
            Self::Cyclist => 2,
            Self::Cone => 3,
            Self::Drone => 4,
            Self::Other => 5,
        }
    }

    /// For screens and files: `car`, `person`...
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Car => "car",
            Self::Person => "person",
            Self::Cyclist => "cyclist",
            Self::Cone => "cone",
            Self::Drone => "drone",
            Self::Other => "other",
        }
    }

    /// From a file's word.
    #[must_use]
    pub fn from_word(word: &str) -> Option<Self> {
        [
            Self::Car,
            Self::Person,
            Self::Cyclist,
            Self::Cone,
            Self::Drone,
            Self::Other,
        ]
        .into_iter()
        .find(|k| k.word() == word)
    }
}

impl fmt::Display for BodyKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.word())
    }
}

/// A body's outline (`Body.shape`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    /// length (x), width (y), height (z).
    Box,
    /// diameter (the size's x), height (z).
    Cylinder,
}

impl Shape {
    #[must_use]
    pub fn from_code(code: u8) -> Self {
        if code == 1 {
            Self::Cylinder
        } else {
            Self::Box
        }
    }

    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Self::Box => 0,
            Self::Cylinder => 1,
        }
    }
}

/// Metres: length (x), width (y), height (z). A cylinder: diameter, -, height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Size {
    pub length: f64,
    pub width: f64,
    pub height: f64,
}

impl Size {
    /// A person, as `models/post` (0.5 x 0.5 x 1.8 m).
    pub const PERSON: Self = Self {
        length: 0.5,
        width: 0.5,
        height: 1.8,
    };
    /// A cone (`models/cone`).
    pub const CONE: Self = Self {
        length: 0.3,
        width: 0.3,
        height: 0.5,
    };

    /// The radius of the smallest circle round the body, seen from above.
    #[must_use]
    pub fn radius(&self, shape: Shape) -> f64 {
        match shape {
            Shape::Cylinder => self.length / 2.0,
            Shape::Box => self.length.hypot(self.width) / 2.0,
        }
    }
}

/// Where a body is and how it moves, in `map`: its base (the ground under a car or a
/// person), its heading, and its speed (m/s, rad/s).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub wz: f64,
}

impl State {
    /// Standing at (x, y), facing `yaw`.
    #[must_use]
    pub fn at(x: f64, y: f64, yaw: f64) -> Self {
        Self {
            x,
            y,
            yaw,
            ..Self::default()
        }
    }

    /// Moved `dt` ahead at constant speed and turn rate: the velocity turns with the body,
    /// so a car on an arc stays on its arc (the closed form, exact for a steady turn).
    #[must_use]
    pub fn advanced(&self, dt: Seconds) -> Self {
        let t = dt.0;
        let w = self.wz;
        let (dx, dy) = if w.abs() < 1e-6 {
            (self.vx * t, self.vy * t)
        } else {
            // v(t) = R(w t) v0; its integral is (sin(wt)/w, (1-cos(wt))/w) mixed.
            let (s, c) = (w * t).sin_cos();
            let a = s / w;
            let b = (1.0 - c) / w;
            (a * self.vx - b * self.vy, b * self.vx + a * self.vy)
        };
        let (s, c) = (w * t).sin_cos();
        Self {
            x: self.x + dx,
            y: self.y + dy,
            z: self.z + self.vz * t,
            yaw: wrap(self.yaw + w * t),
            vx: c * self.vx - s * self.vy,
            vy: s * self.vx + c * self.vy,
            ..*self
        }
    }

    /// The speed over the ground, m/s.
    #[must_use]
    pub fn speed(&self) -> f64 {
        self.vx.hypot(self.vy)
    }

    /// The distance to (x, y) over the ground, m.
    #[must_use]
    pub fn distance_to(&self, x: f64, y: f64) -> f64 {
        (self.x - x).hypot(self.y - y)
    }
}

/// An angle in (-pi, pi].
#[must_use]
pub fn wrap(angle: f64) -> f64 {
    let a = angle.rem_euclid(std::f64::consts::TAU);
    if a > std::f64::consts::PI {
        a - std::f64::consts::TAU
    } else {
        a
    }
}

/// One body (`aav_interfaces/Body`).
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    /// Unique in the world: `<peer>/<body>`, e.g. `ben-mbp/twin-1/car`.
    pub id: String,
    pub kind: BodyKind,
    pub shape: Shape,
    pub size: Size,
    pub state: State,
    /// `#rrggbb`, for screens.
    pub colour: String,
}

/// One peer's message: all its bodies (`aav_interfaces/WorldBodies`, DQ9).
#[derive(Clone, Debug, PartialEq)]
pub struct Message {
    /// Wall clock: when these poses were true.
    pub stamp: Seconds,
    /// `<computer>/<name>`, e.g. `ben-mbp/twin-1`.
    pub peer: String,
    /// Random at start: a restart is a new boot.
    pub boot: u32,
    pub seq: u32,
    /// `campus@3f9a1c2e`.
    pub map_id: String,
    pub bodies: Vec<Body>,
}

/// Whether a body's id belongs to the peer that sent it: it must start with `<peer>/`.
#[must_use]
pub fn owns(peer: &str, id: &str) -> bool {
    id.strip_prefix(peer)
        .and_then(|rest| rest.strip_prefix('/'))
        .is_some_and(|name| !name.is_empty())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_body_on_an_arc_stays_on_it() {
        // 3 m/s on a 10 m circle round (0, 10), starting at the origin facing +x.
        let start = State {
            vx: 3.0,
            wz: 0.3,
            ..State::default()
        };
        for t in [0.1, 0.5, 1.0, 2.0] {
            let s = start.advanced(Seconds(t));
            assert!((s.distance_to(0.0, 10.0) - 10.0).abs() < 1e-9, "{t}: {s:?}");
            assert!((s.speed() - 3.0).abs() < 1e-9);
            assert!((s.yaw - 0.3 * t).abs() < 1e-9);
        }
        let straight = State {
            vx: 1.0,
            vy: 2.0,
            ..State::default()
        }
        .advanced(Seconds(0.5));
        assert!((straight.x - 0.5).abs() < 1e-12 && (straight.y - 1.0).abs() < 1e-12);
    }

    #[test]
    fn ids_belong_to_their_peer() {
        assert!(owns("ben-mbp/twin-1", "ben-mbp/twin-1/car"));
        assert!(!owns("ben-mbp/twin-1", "ben-mbp/twin-10/car"));
        assert!(!owns("ben-mbp/twin-1", "ben-mbp/twin-1/"));
        assert!(!owns("ben-mbp/twin-1", "orin/real/car"));
    }

    #[test]
    fn kinds_round_trip() {
        for code in 0..6 {
            let k = BodyKind::from_code(code);
            assert_eq!(k.code(), code);
            assert_eq!(BodyKind::from_word(k.word()), Some(k));
        }
        assert_eq!(BodyKind::from_code(99), BodyKind::Other);
    }
}
