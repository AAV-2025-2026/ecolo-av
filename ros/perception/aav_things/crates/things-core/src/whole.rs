//! A vehicle's whole box from the part the lidar sees.
//!
//! The lidar sees a parked car's nearest face, or its end and part of a side: the tracked
//! box covers only that (the parked-car runs, 14 Dec). Once the camera names the thing a
//! vehicle, the box it is published with grows to a car's length, on the far side from the
//! car looking at it, so the keep-out pill and the screens cover the whole car. The
//! tracker keeps what it saw: only what goes out changes. A box never shrinks.
//!
//! The boxes are upright and along the frame's axes (as the tracker's), so the car's
//! length goes along one axis:
//!
//! | What is seen (its long side) | The car's length goes along |
//! |---|---|
//! | moving, 0.5 m/s or more | the axis it moves along most |
//! | [`END_FACE`] m or less, near square ([`SQUARE`]) | the line of sight, from the viewer |
//! | [`END_FACE`] m or less: an end, a car's width | the seen box's short side (the depth) |
//! | longer, under [`CAR_LENGTH`]: part of a side | the seen box's long side |
//! | [`CAR_LENGTH`] or more | nothing changes |
//!
//! [`Wholes`] holds that choice for each thing while it stays still (17 Dec, `pixi run
//! perception`): chosen again each message, the box jumped 2 m as the car drove past
//! the parked car's middle (the far side changed), and turned across the road when the
//! seen side's middle slid 0.7 m/s for half a second (taken as moving). Only a thing
//! moving [`MOVING_FOR`] s on end goes by its speed.

/// m: a typical car's length (a sedan 4.5-4.9 m; the campus's parked cars).
pub const CAR_LENGTH: f64 = 4.5;
/// m: a seen side this long or shorter is a car's end (a car is 1.7-2.0 m wide).
pub const END_FACE: f64 = 2.2;
/// m/s: faster, the way it moves is its length's.
pub const MOVING: f64 = 0.5;
/// s: [`Wholes`] takes a thing as moving once it has been [`MOVING`] this long on end.
pub const MOVING_FOR: f64 = 1.0;
/// A seen end whose short side is more than this share of its long one is near square:
/// which side is the depth can't be told, so the line of sight decides (17 Dec: the
/// parked car's grown box flipped across the road as an angled end grew).
pub const SQUARE: f64 = 0.6;

/// An upright box along the frame's axes: its middle, its size, its speed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Outline {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m along x.
    pub length: f64,
    /// m along y.
    pub width: f64,
    /// m/s.
    pub vx: f64,
    /// m/s.
    pub vy: f64,
}

/// Whether the camera's name is a vehicle's (`car`, `truck`, `bus`; any case).
#[must_use]
pub fn is_vehicle(kind: &str) -> bool {
    matches!(
        kind.trim().to_ascii_lowercase().as_str(),
        "car" | "truck" | "bus" | "vehicle"
    )
}

/// Which way a vehicle's box grows: along x or y, and to which side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grow {
    /// Along x (true) or y.
    pub along_x: bool,
    /// Towards the axis's positive side (true) or its negative one.
    pub positive: bool,
}

/// The box to publish for a thing named `kind`, seen as `seen` from `viewer` (the car,
/// in the same frame). Not a vehicle, or long enough already: `seen` as it is.
#[must_use]
pub fn whole(kind: &str, seen: Outline, viewer: [f64; 2]) -> Outline {
    if growable(kind, seen) {
        grown(seen, way(seen, viewer, seen.vx.hypot(seen.vy) >= MOVING))
    } else {
        seen
    }
}

/// Whether `seen`, named `kind`, is a vehicle shorter than a car.
fn growable(kind: &str, seen: Outline) -> bool {
    is_vehicle(kind)
        && seen.length.is_finite()
        && seen.width.is_finite()
        && seen.length.max(seen.width) < CAR_LENGTH
}

/// Where the car's length goes for `seen` (the table above); by its speed if `moving`.
fn way(seen: Outline, viewer: [f64; 2], moving: bool) -> Grow {
    let long = seen.length.max(seen.width);
    let along_x = if moving {
        seen.vx.abs() >= seen.vy.abs()
    } else if long <= END_FACE && seen.length.min(seen.width) > SQUARE * long {
        // Near square (an end and a little of a side, seen from an angle): its length
        // goes along the line of sight, away from the viewer.
        (seen.x - viewer[0]).abs() >= (seen.y - viewer[1]).abs()
    } else if long <= END_FACE {
        seen.length <= seen.width
    } else {
        seen.length >= seen.width
    };
    // Away from the viewer: the side it cannot see.
    let positive = if along_x {
        seen.x >= viewer[0]
    } else {
        seen.y >= viewer[1]
    };
    Grow { along_x, positive }
}

/// `seen` grown to a car's length the way `grow` says; never shrunk.
fn grown(seen: Outline, grow: Grow) -> Outline {
    let mut out = seen;
    let (size, middle) = if grow.along_x {
        (&mut out.length, &mut out.x)
    } else {
        (&mut out.width, &mut out.y)
    };
    let more = CAR_LENGTH - *size;
    if more > 0.0 {
        *middle += if grow.positive { more } else { -more } / 2.0;
        *size = CAR_LENGTH;
    }
    out
}

/// What [`Wholes`] remembers of one thing.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Held {
    grow: Grow,
    /// s: when it last began moving, while it still is.
    moving_since: Option<f64>,
}

/// [`whole`] for each thing by its id, the way its box grows held while it stays still.
#[derive(Debug, Clone, Default)]
pub struct Wholes {
    held: std::collections::HashMap<u32, Held>,
}

impl Wholes {
    /// The box to publish for thing `id` at `now` (s): [`whole`], but the way it grows is
    /// chosen once, the first time it is a vehicle to grow, then kept until it has moved
    /// [`MOVING_FOR`] s on end; while moving, its speed decides.
    pub fn outline(
        &mut self,
        id: u32,
        kind: &str,
        seen: Outline,
        viewer: [f64; 2],
        now: f64,
    ) -> Outline {
        if !growable(kind, seen) {
            if !is_vehicle(kind) {
                self.held.remove(&id);
            }
            return seen;
        }
        let fast = seen.vx.hypot(seen.vy) >= MOVING;
        let held = self.held.get(&id).copied();
        let moving_since = match (fast, held.and_then(|h| h.moving_since)) {
            (false, _) => None,
            (true, Some(since)) => Some(since),
            (true, None) => Some(now),
        };
        let moving = moving_since.is_some_and(|since| now - since >= MOVING_FOR);
        let grow = match held {
            Some(h) if !moving => h.grow,
            _ => way(seen, viewer, moving),
        };
        self.held.insert(id, Held { grow, moving_since });
        grown(seen, grow)
    }

    /// Forget every thing not in `ids` (the things listed now).
    pub fn keep_only(&mut self, ids: &[u32]) {
        self.held.retain(|id, _| ids.contains(id));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seen(x: f64, y: f64, length: f64, width: f64) -> Outline {
        Outline {
            x,
            y,
            length,
            width,
            vx: 0.0,
            vy: 0.0,
        }
    }

    #[test]
    fn a_rear_face_ahead_grows_away_along_the_depth() {
        // The car 6 m ahead shows its back: 0.4 m deep, 1.8 m wide.
        let out = whole("car", seen(6.0, 0.0, 0.4, 1.8), [0.0, 0.0]);
        assert!((out.length - CAR_LENGTH).abs() < 1e-12);
        assert!((out.width - 1.8).abs() < 1e-12);
        // Its near face stays where it was seen: 6.0 - 0.2.
        assert!((out.x - out.length / 2.0 - 5.8).abs() < 1e-12);
    }

    #[test]
    fn behind_the_viewer_it_grows_the_other_way() {
        let out = whole("car", seen(-6.0, 0.0, 0.4, 1.8), [0.0, 0.0]);
        assert!((out.x + out.length / 2.0 + 5.8).abs() < 1e-12);
    }

    #[test]
    fn part_of_a_side_grows_along_the_side() {
        // Parked beside the road, 3 m of its side seen, 0.5 m deep.
        let out = whole("truck", seen(5.0, 3.0, 3.0, 0.5), [0.0, 0.0]);
        assert!((out.length - CAR_LENGTH).abs() < 1e-12 && (out.width - 0.5).abs() < 1e-12);
        assert!((out.x - 5.75).abs() < 1e-12);
    }

    #[test]
    fn moving_its_length_goes_its_way() {
        let mut s = seen(0.0, 8.0, 1.8, 0.6);
        s.vy = 3.0;
        let out = whole("car", s, [0.0, 0.0]);
        assert!((out.width - CAR_LENGTH).abs() < 1e-12 && (out.length - 1.8).abs() < 1e-12);
        assert!(out.y > 8.0);
    }

    #[test]
    fn others_and_long_ones_stay() {
        let person = seen(3.0, 0.0, 0.5, 0.5);
        assert_eq!(whole("person", person, [0.0, 0.0]), person);
        assert_eq!(
            whole("unknown", seen(6.0, 0.0, 0.4, 1.8), [0.0, 0.0]).length,
            0.4
        );
        let bus = seen(10.0, 0.0, 9.0, 2.5);
        assert_eq!(whole("bus", bus, [0.0, 0.0]), bus);
        assert!(is_vehicle(" Car ") && !is_vehicle("cup"));
    }

    #[test]
    fn a_near_square_end_grows_along_the_line_of_sight() {
        // The parked car 8 m ahead, a little left, seen at an angle: 1.6 x 1.4.
        let out = whole("truck", seen(8.0, 1.0, 1.6, 1.4), [0.0, 0.0]);
        assert!((out.length - CAR_LENGTH).abs() < 1e-12 && (out.width - 1.4).abs() < 1e-12);
        assert!(out.x > 8.0);
        // Beside the viewer: across.
        let out = whole("truck", seen(1.0, -6.0, 1.4, 1.6), [0.0, 0.0]);
        assert!((out.width - CAR_LENGTH).abs() < 1e-12 && out.y < -6.0);
    }

    #[test]
    fn it_never_shrinks() {
        for (l, w) in [(0.3, 0.3), (2.0, 2.0), (4.4, 0.2), (0.2, 4.4), (2.5, 1.0)] {
            let out = whole("car", seen(4.0, 1.0, l, w), [0.0, 0.0]);
            assert!(out.length >= l && out.width >= w);
            assert!(out.length.max(out.width) >= CAR_LENGTH - 1e-12);
        }
    }

    #[test]
    fn a_parked_cars_box_stays_put_as_the_car_drives_past() {
        // 17 Dec, pixi run perception: the side seen, 2.35 m long, on the right; the car
        // drives past along x. Chosen each message, the box jumped 2.15 m back once the
        // car passed its middle.
        let side = seen(37.3, -3.0, 2.35, 0.6);
        let mut wholes = Wholes::default();
        let first = wholes.outline(7, "truck", side, [20.0, 0.0], 0.0);
        assert!((first.length - CAR_LENGTH).abs() < 1e-12 && first.x > side.x);
        for (k, x) in [30.0, 37.0, 38.0, 45.0].into_iter().enumerate() {
            let out = wholes.outline(7, "truck", side, [x, 0.0], 0.1 * (k as f64 + 1.0));
            assert_eq!(out, first, "the viewer at x {x}");
        }
        // Without the memory, it flips.
        assert!(whole("truck", side, [45.0, 0.0]).x < side.x);
    }

    #[test]
    fn a_short_slide_never_turns_it_but_driving_off_does() {
        // The seen side's middle slid 0.7 m/s across for half a second: whole took it
        // as moving and turned the box across the road (2.36 x 4.5).
        let mut wholes = Wholes::default();
        let mut side = seen(37.3, -3.0, 2.35, 0.6);
        let first = wholes.outline(7, "truck", side, [37.0, 0.0], 0.0);
        side.vy = -0.7;
        for k in 1..=5 {
            let out = wholes.outline(7, "truck", side, [37.0, 0.0], 0.1 * f64::from(k));
            assert!((out.length - CAR_LENGTH).abs() < 1e-12 && (out.width - 0.6).abs() < 1e-12);
            assert!((out.x - first.x).abs() < 1e-12);
        }
        // Driving off across for over a second: its speed decides.
        side.vy = -2.0;
        let mut out = first;
        for k in 6..=20 {
            out = wholes.outline(7, "truck", side, [37.0, 0.0], 0.1 * f64::from(k));
        }
        assert!((out.width - CAR_LENGTH).abs() < 1e-12 && out.y < side.y);
    }

    #[test]
    fn wholes_forget_gone_things_and_leave_others_be() {
        let mut wholes = Wholes::default();
        let end = seen(6.0, 0.0, 0.4, 1.8);
        let out = wholes.outline(3, "car", end, [0.0, 0.0], 0.0);
        assert_eq!(out, whole("car", end, [0.0, 0.0]));
        let person = seen(3.0, 0.0, 0.5, 0.5);
        assert_eq!(wholes.outline(4, "person", person, [0.0, 0.0], 0.0), person);
        wholes.keep_only(&[4]);
        // Forgotten: chosen again, from where the viewer is now.
        let out = wholes.outline(3, "car", end, [10.0, 0.0], 0.1);
        assert!(out.x < end.x);
    }
}
