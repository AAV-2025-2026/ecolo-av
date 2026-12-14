//! Keep-out pills by kind (Ben, 13 Dec): the shape the barriers hold round each thing the
//! lidar sees, so a long car is no longer a circle as wide as it is long.
//!
//! A pill is a line with a radius: every point within `radius` of the segment `a`-`b`.
//! The barriers only know circles ([`crate::Circle`]), so a pill is held as a row of
//! circles along its line ([`Pill::circles`]), each grown a little so the pill's sides
//! are held between them too.
//!
//! | Kind | Its pill |
//! |---|---|
//! | a vehicle (`car`, `truck`, `bus`, `motorcycle`) | long, along its heading (its motion, or the box's long side when parked), as wide as the car; when it moves, stretched on by where it will be `look` s on |
//! | a person or a bike (`person`, `pedestrian`, `bicycle`, `cyclist`) | short, along its motion: where it is now to where it will be `look` s on; standing: a circle |
//! | small (`cone`, `post`, `bollard`) | a small circle |
//! | unnamed (`unknown`) | by its size: a vehicle's when its long side is `VEHICLE_SIDE` m or more, else a person's |
//!
//! Each circle is the pill's own radius only: the car's own radius and the margin are
//! added by whoever holds it. No ROS here.

/// m: an unnamed thing this long or longer is taken as a vehicle.
pub const VEHICLE_SIDE: f64 = 1.5;

/// The most circles one pill becomes (each is rows of the QP).
pub const MAX_CIRCLES: usize = 6;

/// m/s: below this a thing counts as standing (the tracker's jitter).
pub const STANDING: f64 = 0.3;

/// What a thing is, as far as its keep-out shape goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A car, truck, bus or motorcycle.
    Vehicle,
    /// A person on foot or on a bike.
    Walker,
    /// A cone, post or bollard.
    Small,
    /// No name yet: shaped by its size.
    Unknown,
}

impl Kind {
    /// The kind of a thing the camera named `name` (any case; `_` as a space).
    #[must_use]
    pub fn of(name: &str) -> Self {
        let name = name.trim().to_ascii_lowercase().replace('_', " ");
        match name.as_str() {
            "car" | "truck" | "bus" | "motorcycle" | "vehicle" => Self::Vehicle,
            "person" | "pedestrian" | "bicycle" | "cyclist" | "bike" => Self::Walker,
            n if n.contains("cone") || n == "post" || n == "bollard" => Self::Small,
            _ => Self::Unknown,
        }
    }
}

/// A thing as the lidar saw it: an upright box in the world's frame, and its speed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    /// m: its middle.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m/s over the ground.
    pub vx: f64,
    /// m/s.
    pub vy: f64,
    /// m along the frame's x.
    pub length: f64,
    /// m along the frame's y.
    pub width: f64,
}

/// Every point within `radius` of the segment `a`-`b`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pill {
    /// m: one end of its line.
    pub a: (f64, f64),
    /// m: the other end (the same as `a` for a circle).
    pub b: (f64, f64),
    /// m.
    pub radius: f64,
}

impl Pill {
    /// The pill round a thing of `kind`, `look` s ahead for one that moves. `None` for a
    /// box that isn't one (a side not above 0, a number not finite).
    #[must_use]
    pub fn of(kind: Kind, seen: &Seen, look: f64) -> Option<Self> {
        let finite = [
            seen.x,
            seen.y,
            seen.vx,
            seen.vy,
            seen.length,
            seen.width,
            look,
        ]
        .iter()
        .all(|v| v.is_finite());
        if !finite || seen.length <= 0.0 || seen.width <= 0.0 || look < 0.0 {
            return None;
        }
        let long = seen.length.max(seen.width);
        let short = seen.length.min(seen.width);
        let kind = match kind {
            Kind::Unknown if long >= VEHICLE_SIDE => Kind::Vehicle,
            Kind::Unknown => Kind::Walker,
            k => k,
        };
        let speed = seen.vx.hypot(seen.vy);
        let moving = speed >= STANDING;
        let centre = (seen.x, seen.y);
        let on = |p: (f64, f64), d: (f64, f64), by: f64| (p.0 + d.0 * by, p.1 + d.1 * by);
        Some(match kind {
            Kind::Vehicle => {
                // Its heading: the way it moves, else the box's long side.
                let along = if moving {
                    (seen.vx / speed, seen.vy / speed)
                } else if seen.length >= seen.width {
                    (1.0, 0.0)
                } else {
                    (0.0, 1.0)
                };
                let half = (long - short) / 2.0;
                let ahead = if moving { speed * look } else { 0.0 };
                Pill {
                    a: on(centre, along, -half),
                    b: on(centre, along, half + ahead),
                    radius: short / 2.0,
                }
            }
            Kind::Walker => Pill {
                a: centre,
                b: if moving {
                    on(centre, (seen.vx, seen.vy), look)
                } else {
                    centre
                },
                radius: long / 2.0,
            },
            Kind::Small | Kind::Unknown => Pill {
                a: centre,
                b: centre,
                radius: long / 2.0,
            },
        })
    }

    /// m from one end of its line to the other.
    #[must_use]
    pub fn length(&self) -> f64 {
        (self.b.0 - self.a.0).hypot(self.b.1 - self.a.1)
    }

    /// m from (x, y) to the pill's edge (below 0: inside).
    #[must_use]
    pub fn distance(&self, x: f64, y: f64) -> f64 {
        let (dx, dy) = (self.b.0 - self.a.0, self.b.1 - self.a.1);
        let length2 = dx * dx + dy * dy;
        let t = if length2 > 0.0 {
            (((x - self.a.0) * dx + (y - self.a.1) * dy) / length2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (x - self.a.0 - t * dx).hypot(y - self.a.1 - t * dy) - self.radius
    }

    /// The circles that hold it, each (x, y, r): its two ends and evenly between, at
    /// most [`MAX_CIRCLES`]. r is the radius plus `extra`, grown so that between two
    /// circles the sides still reach it: hypot(radius + extra, half the step).
    #[must_use]
    pub fn circles(&self, extra: f64) -> Vec<(f64, f64, f64)> {
        let length = self.length();
        let radius = self.radius + extra;
        if length <= f64::EPSILON || radius <= 0.0 {
            return vec![(self.a.0, self.a.1, radius)];
        }
        // A step of 0.4 radius grows each circle 2 %; a long pill takes fewer, bigger ones.
        let wanted = (length / (0.4 * radius)).ceil();
        // f64 -> usize: `wanted` is a whole number above 0 (length and radius finite).
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let gaps = (wanted as usize).clamp(1, MAX_CIRCLES - 1);
        #[allow(clippy::cast_precision_loss)]
        let gaps_f = gaps as f64;
        let r = radius.hypot(length / gaps_f / 2.0);
        (0..=gaps)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let t = i as f64 / gaps_f;
                (
                    self.a.0 + t * (self.b.0 - self.a.0),
                    self.a.1 + t * (self.b.1 - self.a.1),
                    r,
                )
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seen(length: f64, width: f64, vx: f64, vy: f64) -> Seen {
        Seen {
            x: 10.0,
            y: 2.0,
            vx,
            vy,
            length,
            width,
        }
    }

    /// The least of the circles' distances to (x, y), each less its radius.
    fn covered(circles: &[(f64, f64, f64)], x: f64, y: f64) -> f64 {
        circles
            .iter()
            .map(|(cx, cy, r)| (x - cx).hypot(y - cy) - r)
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn kinds_by_name() {
        assert_eq!(Kind::of("Car"), Kind::Vehicle);
        assert_eq!(Kind::of("person"), Kind::Walker);
        assert_eq!(Kind::of("bicycle"), Kind::Walker);
        assert_eq!(Kind::of("traffic_cone"), Kind::Small);
        assert_eq!(Kind::of("unknown"), Kind::Unknown);
        assert_eq!(Kind::of(""), Kind::Unknown);
    }

    #[test]
    fn a_parked_car_is_a_long_pill_as_wide_as_it_is() {
        let p = Pill::of(Kind::Vehicle, &seen(4.5, 1.8, 0.0, 0.0), 1.0).expect("a pill");
        assert!((p.radius - 0.9).abs() < 1e-9);
        assert!((p.length() - 2.7).abs() < 1e-9, "{}", p.length());
        // Its sides 0.9 m from its middle, its ends 2.25 m: the box's own.
        assert!(p.distance(10.0, 2.9).abs() < 1e-9);
        assert!(p.distance(12.25, 2.0).abs() < 1e-9);
        // Parked across the frame's x: the line turns with the box.
        let across = Pill::of(Kind::Vehicle, &seen(1.8, 4.5, 0.0, 0.0), 1.0).expect("a pill");
        assert!((across.a.0 - across.b.0).abs() < 1e-9);
    }

    #[test]
    fn a_moving_car_points_its_way_and_reaches_on() {
        // 4 m/s along y, though the upright box is longer along x.
        let p = Pill::of(Kind::Vehicle, &seen(4.5, 1.8, 0.0, 4.0), 1.0).expect("a pill");
        assert!((p.a.0 - 10.0).abs() < 1e-9 && (p.b.0 - 10.0).abs() < 1e-9);
        assert!(p.b.1 > p.a.1);
        assert!((p.length() - (2.7 + 4.0)).abs() < 1e-9);
    }

    #[test]
    fn a_walker_is_short_along_its_motion_and_a_circle_standing() {
        let walking = Pill::of(Kind::Walker, &seen(0.5, 0.4, 1.2, 0.0), 1.0).expect("a pill");
        assert!((walking.length() - 1.2).abs() < 1e-9);
        assert!((walking.radius - 0.25).abs() < 1e-9);
        let standing = Pill::of(Kind::Walker, &seen(0.5, 0.4, 0.1, 0.0), 1.0).expect("a pill");
        assert!(standing.length() < 1e-9);
    }

    #[test]
    fn a_cone_is_a_small_circle_and_unnamed_things_go_by_size() {
        let cone = Pill::of(Kind::Small, &seen(0.3, 0.3, 0.0, 0.0), 1.0).expect("a pill");
        assert_eq!(cone.circles(0.0).len(), 1);
        assert!((cone.radius - 0.15).abs() < 1e-9);
        let big = Pill::of(Kind::Unknown, &seen(2.1, 1.0, 0.0, 0.0), 1.0).expect("a pill");
        assert!((big.radius - 0.5).abs() < 1e-9 && big.length() > 1.0);
        let small = Pill::of(Kind::Unknown, &seen(0.6, 0.5, 0.0, 0.0), 1.0).expect("a pill");
        assert!(small.length() < 1e-9);
    }

    #[test]
    fn the_circles_cover_the_pill() {
        for (length, radius, extra) in [
            (2.7, 0.9, 1.32),
            (6.7, 0.9, 1.32),
            (1.2, 0.25, 1.32),
            (12.7, 0.9, 1.32),
        ] {
            let pill = Pill {
                a: (0.0, 0.0),
                b: (length, 0.0),
                radius,
            };
            let circles = pill.circles(extra);
            assert!(circles.len() <= MAX_CIRCLES);
            let r = radius + extra;
            // Along both sides and round the ends: every point of its edge held.
            for i in 0..=100 {
                let x = length * f64::from(i) / 100.0;
                for y in [r, -r] {
                    assert!(covered(&circles, x, y) <= 1e-9, "{length} {x} {y}");
                }
            }
            assert!(covered(&circles, -r, 0.0) <= 1e-9);
            assert!(covered(&circles, length + r, 0.0) <= 1e-9);
            // And not far beyond it.
            assert!(circles.iter().all(|c| c.2 <= 1.2 * r), "{circles:?}");
        }
    }

    #[test]
    fn bad_boxes_are_refused() {
        assert!(Pill::of(Kind::Vehicle, &seen(0.0, 1.0, 0.0, 0.0), 1.0).is_none());
        assert!(Pill::of(Kind::Vehicle, &seen(f64::NAN, 1.0, 0.0, 0.0), 1.0).is_none());
        assert!(Pill::of(Kind::Walker, &seen(0.5, 0.5, 1.0, 0.0), -1.0).is_none());
    }
}
