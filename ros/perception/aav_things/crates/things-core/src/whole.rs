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
//!
//! A first look may be wrong (19 Dec, `pixi run perception`: 1 run in 3 grew a parked
//! car's box across the road for its whole pass, 548 messages). The thing started as the
//! roof's 2.1 x 1.1 m, which the table takes as an end; a second later 2.5 m of its side
//! was seen, but the way was held. So the way along x or y is chosen again on stronger
//! evidence: a long side seen [`REVISE_LONGER`] m longer than the one it was chosen on,
//! and a side at that ([`END_FACE`] or more), for [`REVISE_FOR`] s on end. The evidence
//! only grows, so it never flips back and forth; the side it grows to (away from the
//! viewer) is chosen again only with the axis.
//!
//! It grows only into what the lidar could have missed (19 Dec, TODO 0.8 row 5a: Ravensim's
//! parked car is our own 2.1 m car; seen whole, end and side, its box still grew to 4.5 m,
//! its middle 1 m off the car). A side seen from `viewer` at a glancing angle `g` is hit
//! by beams `r · beam_step / sin g` apart, so it can reach past its farthest hit by about
//! that much ([`unseen_at_most`]: two beams, one may be lost, and a cube). Seen end on (the
//! viewer within its width), or at a glance under [`GLANCE`], the side is not seen at all:
//! the box grows to a car's length as before.
//!
//! ```text
//!   viewer ●                              seen  ■■■■■■■■|       |  grown: 4.5 m before,
//!            ╲  ╲  ╲  (beams 0.2° apart)        ■       |       |  now to the last hit
//!                                                         + one beam's spacing at most
//! ```
//!
//! [`Wholes`] keeps the smallest such bound each axis has had while the thing stays still:
//! the box shrinks to it as the car comes closer and the glance opens, and never grows
//! back.

/// m: a typical car's length (a sedan 4.5-4.9 m; the campus's parked cars).
pub const CAR_LENGTH: f64 = 4.5;
/// m: a seen side this long or shorter is a car's end (a car is 1.7-2.0 m wide).
pub const END_FACE: f64 = 2.2;
/// m/s: faster, the way it moves is its length's.
pub const MOVING: f64 = 0.5;
/// s: [`Wholes`] takes a thing as moving once it has been [`MOVING`] this long on end.
pub const MOVING_FOR: f64 = 1.0;
/// m: the way is chosen again on a long side seen this much longer than the one it was
/// chosen on.
pub const REVISE_LONGER: f64 = 0.3;
/// s: ... and taken the other way for this long on end.
pub const REVISE_FOR: f64 = 0.5;
/// A seen end whose short side is more than this share of its long one is near square:
/// which side is the depth can't be told, so the line of sight decides (17 Dec: the
/// parked car's grown box flipped across the road as an angled end grew).
pub const SQUARE: f64 = 0.6;

/// rad: the lidar's step round, between two beams side by side (the VLP-16 and Ravensim's
/// roof lidar at 10 Hz: 0.2°; `things-core` `GroupShape::beam_step`).
pub const BEAM_STEP: f64 = 0.2 * std::f64::consts::PI / 180.0;
/// rad: a side seen at a glance under this is not taken as seen: its beams lie too far
/// apart to be grouped (`GroupShape::graze`), and a glancing return is often lost.
pub const GLANCE: f64 = 3.5 * std::f64::consts::PI / 180.0;
/// m: a side seen this long or longer: shorter, it may be only an end face's depth.
pub const SIDE_SEEN: f64 = 1.0;
/// Beam spacings a side may reach past its farthest hit: one beam lost, then the next.
pub const LOST_BEAMS: f64 = 2.0;
/// m: one cube (`aav_voxels`), the hits' grid.
pub const CUBE: f64 = 0.25;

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
    whole_by(kind, seen, viewer, BEAM_STEP)
}

/// [`whole`] by a lidar whose beams are `beam_step` rad apart round.
fn whole_by(kind: &str, seen: Outline, viewer: [f64; 2], beam_step: f64) -> Outline {
    if growable(kind, seen) {
        let grow = way(seen, viewer, seen.vx.hypot(seen.vy) >= MOVING);
        let most =
            seen_size(seen, grow.along_x) + unseen_at_most(seen, grow.along_x, viewer, beam_step);
        grown(seen, grow, most)
    } else {
        seen
    }
}

/// m: how much further than `seen` the thing can reach along x (`along_x`) or y, seen
/// from `viewer` by a lidar whose beams are `beam_step` rad apart round; infinity where
/// the side along that axis can't be told (end on, at a glance under [`GLANCE`], or
/// seen shorter than [`SIDE_SEEN`]).
///
/// The side facing the viewer is hit every `r · tan(beam_step) / sin g` m, `g` the glance
/// at its far end and `r` the range there: past the farthest hit, at most
/// [`LOST_BEAMS`] such spacings and a [`CUBE`].
#[must_use]
pub fn unseen_at_most(seen: Outline, along_x: bool, viewer: [f64; 2], beam_step: f64) -> f64 {
    let (middle, size, side_middle, side_size, v_along, v_across) = if along_x {
        (
            seen.x,
            seen.length,
            seen.y,
            seen.width,
            viewer[0],
            viewer[1],
        )
    } else {
        (
            seen.y,
            seen.width,
            seen.x,
            seen.length,
            viewer[1],
            viewer[0],
        )
    };
    // NaN too: no side told.
    if size.is_nan() || size < SIDE_SEEN {
        return f64::INFINITY;
    }
    // The side facing the viewer: none when the viewer is within the thing's width.
    let (low, high) = (side_middle - side_size / 2.0, side_middle + side_size / 2.0);
    let across = if v_across > high {
        v_across - high
    } else if v_across < low {
        low - v_across
    } else {
        return f64::INFINITY;
    };
    let (start, end) = (middle - size / 2.0, middle + size / 2.0);
    let along = (end - v_along).abs().max((start - v_along).abs());
    let glance = across.atan2(along);
    if glance < GLANCE {
        return f64::INFINITY;
    }
    LOST_BEAMS * across.hypot(along) * beam_step.tan() / glance.sin() + CUBE
}

/// m: `seen`'s size along x (`along_x`) or y.
fn seen_size(seen: Outline, along_x: bool) -> f64 {
    if along_x {
        seen.length
    } else {
        seen.width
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

/// `seen` grown the way `grow` says to a car's length, or to `most` m if that is less;
/// never shrunk.
fn grown(seen: Outline, grow: Grow, most: f64) -> Outline {
    let mut out = seen;
    let (size, middle) = if grow.along_x {
        (&mut out.length, &mut out.x)
    } else {
        (&mut out.width, &mut out.y)
    };
    let more = CAR_LENGTH.min(most) - *size;
    if more > 0.0 {
        *middle += if grow.positive { more } else { -more } / 2.0;
        *size += more;
    }
    out
}

/// What [`Wholes`] remembers of one thing.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Held {
    grow: Grow,
    /// m: the seen box's long side when `grow` was chosen: the evidence it stands on.
    long: f64,
    /// s: when it last began moving, while it still is.
    moving_since: Option<f64>,
    /// s: since when a longer side has said the other axis, while it still does.
    other_since: Option<f64>,
    /// m: the most it can be along x and y, the smallest bound seen while still
    /// ([`unseen_at_most`]).
    most: [f64; 2],
}

/// [`whole`] for each thing by its id, the way its box grows held while it stays still.
#[derive(Debug, Clone)]
pub struct Wholes {
    held: std::collections::HashMap<u32, Held>,
    beam_step: f64,
}

impl Default for Wholes {
    /// The roof lidar's [`BEAM_STEP`].
    fn default() -> Self {
        Self::new(BEAM_STEP)
    }
}

impl Wholes {
    /// No things yet; the lidar's beams `beam_step` rad apart round.
    #[must_use]
    pub fn new(beam_step: f64) -> Self {
        Self {
            held: std::collections::HashMap::new(),
            beam_step,
        }
    }

    /// The box to publish for thing `id` at `now` (s): [`whole`], but the way it grows is
    /// chosen the first time it is a vehicle to grow, then kept until it has moved
    /// [`MOVING_FOR`] s on end (while moving, its speed decides), or until a side
    /// [`REVISE_LONGER`] m longer has said the other axis for [`REVISE_FOR`] s on end.
    /// It grows no further than the lidar could have missed: the smallest bound each axis
    /// has had while it stays still ([`unseen_at_most`]).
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
        let long = seen.length.max(seen.width);
        let fast = seen.vx.hypot(seen.vy) >= MOVING;
        let held = self.held.get(&id).copied();
        let moving_since = match (fast, held.and_then(|h| h.moving_since)) {
            (false, _) => None,
            (true, Some(since)) => Some(since),
            (true, None) => Some(now),
        };
        let moving = moving_since.is_some_and(|since| now - since >= MOVING_FOR);
        let fresh = way(seen, viewer, moving);
        // This look's bound each axis; held at its smallest while the thing is still.
        let bound = |along_x: bool| {
            seen_size(seen, along_x) + unseen_at_most(seen, along_x, viewer, self.beam_step)
        };
        let now_most = [bound(true), bound(false)];
        let most = match held {
            Some(h) if !fast => [h.most[0].min(now_most[0]), h.most[1].min(now_most[1])],
            _ => now_most,
        };
        let next = match held {
            Some(h) if !moving => {
                // A longer side, seen as a side, saying the other axis: stronger evidence.
                let stronger = !fast
                    && fresh.along_x != h.grow.along_x
                    && long > END_FACE
                    && long >= h.long + REVISE_LONGER;
                let other_since = stronger.then(|| h.other_since.unwrap_or(now));
                if other_since.is_some_and(|since| now - since >= REVISE_FOR) {
                    Held {
                        grow: fresh,
                        long,
                        moving_since,
                        other_since: None,
                        most,
                    }
                } else {
                    Held {
                        moving_since,
                        other_since,
                        most,
                        ..h
                    }
                }
            }
            _ => Held {
                grow: fresh,
                long,
                moving_since,
                other_since: None,
                most,
            },
        };
        self.held.insert(id, next);
        let along = if next.grow.along_x { 0 } else { 1 };
        grown(seen, next.grow, next.most[along])
    }

    /// Forget every thing not in `ids` (the things listed now).
    pub fn keep_only(&mut self, ids: &[u32]) {
        self.held.retain(|id, _| ids.contains(id));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A lidar so sparse no side is ever taken as seen: the way rules alone, the box
    /// always grown to a car's length.
    const SIDES_UNSEEN: f64 = std::f64::consts::FRAC_PI_2;

    fn whole_unbounded(kind: &str, seen: Outline, viewer: [f64; 2]) -> Outline {
        whole_by(kind, seen, viewer, SIDES_UNSEEN)
    }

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
        let out = whole_unbounded("truck", seen(5.0, 3.0, 3.0, 0.5), [0.0, 0.0]);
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
            let out = whole_unbounded("car", seen(4.0, 1.0, l, w), [0.0, 0.0]);
            assert!(out.length.max(out.width) >= CAR_LENGTH - 1e-12);
        }
    }

    #[test]
    fn a_parked_cars_box_stays_put_as_the_car_drives_past() {
        // 17 Dec, pixi run perception: the side seen, 2.35 m long, on the right; the car
        // drives past along x. Chosen each message, the box jumped 2.15 m back once the
        // car passed its middle.
        let side = seen(37.3, -3.0, 2.35, 0.6);
        let mut wholes = Wholes::new(SIDES_UNSEEN);
        let first = wholes.outline(7, "truck", side, [20.0, 0.0], 0.0);
        assert!((first.length - CAR_LENGTH).abs() < 1e-12 && first.x > side.x);
        for (k, x) in [30.0, 37.0, 38.0, 45.0].into_iter().enumerate() {
            let out = wholes.outline(7, "truck", side, [x, 0.0], 0.1 * (k as f64 + 1.0));
            assert_eq!(out, first, "the viewer at x {x}");
        }
        // Without the memory, it flips.
        assert!(whole_unbounded("truck", side, [45.0, 0.0]).x < side.x);
    }

    #[test]
    fn a_short_slide_never_turns_it_but_driving_off_does() {
        // The seen side's middle slid 0.7 m/s across for half a second: whole took it
        // as moving and turned the box across the road (2.36 x 4.5).
        let mut wholes = Wholes::new(SIDES_UNSEEN);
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

    #[test]
    fn a_wrong_first_look_is_put_right_by_a_longer_side() {
        // 19 Dec, pixi run perception run 2: the parked car (2.1 m long, along x) first
        // seen as its roof, 2.14 x 1.09: an end by the table, so it grew across the road
        // (2.1 x 4.5, its middle 1.7 m off), and stayed so for its whole pass.
        let mut wholes = Wholes::new(SIDES_UNSEEN);
        let viewer = [20.0, 0.0];
        let roof = seen(37.3, -3.0, 2.14, 1.09);
        let first = wholes.outline(9, "truck", roof, viewer, 0.0);
        assert!(
            (first.width - CAR_LENGTH).abs() < 1e-12,
            "the first look: across"
        );
        // Then 2.5 m of its side: one look, or a few under REVISE_FOR, keep the way ...
        let side = seen(37.4, -3.0, 2.5, 1.1);
        for k in 1..=4 {
            let out = wholes.outline(9, "truck", side, viewer, 0.1 * f64::from(k));
            assert!((out.width - CAR_LENGTH).abs() < 1e-12, "look {k}");
        }
        // ... half a second on end turns it along the side, grown away from the viewer.
        let out = wholes.outline(9, "truck", side, viewer, 0.6);
        assert!((out.length - CAR_LENGTH).abs() < 1e-12 && (out.width - 1.1).abs() < 1e-12);
        assert!(out.x > side.x);
        // Then held again: the viewer passing its middle moves nothing (581f4aa8a).
        for (k, x) in [37.0, 40.0, 45.0].into_iter().enumerate() {
            let later = wholes.outline(9, "truck", side, [x, 0.0], 0.7 + 0.1 * k as f64);
            assert_eq!(later, out, "the viewer at x {x}");
        }
    }

    #[test]
    fn a_side_no_longer_than_the_first_never_turns_it() {
        // The end first (1.8 wide, 0.4 deep): along x. A side under END_FACE, or one not
        // REVISE_LONGER longer than the first look's, leaves it be however long.
        let mut wholes = Wholes::new(SIDES_UNSEEN);
        let end = seen(8.0, 1.0, 0.4, 1.8);
        let first = wholes.outline(2, "car", end, [0.0, 0.0], 0.0);
        assert!((first.length - CAR_LENGTH).abs() < 1e-12);
        for (l, w) in [(0.5, 2.0), (2.3, 0.9)] {
            let mut wholes = wholes.clone();
            for k in 1..=20 {
                let out = wholes.outline(
                    2,
                    "car",
                    seen(8.0, 1.0, l, w),
                    [0.0, 0.0],
                    0.1 * f64::from(k),
                );
                assert!(
                    (out.length - CAR_LENGTH).abs() < 1e-12,
                    "{l} x {w}, look {k}"
                );
            }
        }
        // A long side across, seen 2.6 m: turned.
        let mut out = first;
        for k in 1..=7 {
            out = wholes.outline(
                2,
                "car",
                seen(8.0, 1.0, 0.5, 2.6),
                [0.0, 0.0],
                0.1 * f64::from(k),
            );
        }
        assert!((out.width - CAR_LENGTH).abs() < 1e-12);
    }

    #[test]
    fn it_never_flips_back_on_the_weaker_look() {
        // Turned once on a 2.5 m side, a 2.2 m look the other way (the end again) never
        // turns it back: the evidence only grows.
        let mut wholes = Wholes::new(SIDES_UNSEEN);
        let viewer = [20.0, 0.0];
        wholes.outline(9, "truck", seen(37.3, -3.0, 2.14, 1.09), viewer, 0.0);
        let side = seen(37.4, -3.0, 2.5, 1.1);
        let mut out = side;
        for k in 1..=6 {
            out = wholes.outline(9, "truck", side, viewer, 0.1 * f64::from(k));
        }
        assert!((out.length - CAR_LENGTH).abs() < 1e-12);
        for k in 7..=30 {
            let back = wholes.outline(
                9,
                "truck",
                seen(37.3, -3.0, 2.14, 1.09),
                viewer,
                0.1 * f64::from(k),
            );
            assert!((back.length - CAR_LENGTH).abs() < 1e-12, "look {k}");
        }
    }

    #[test]
    fn a_short_car_seen_end_and_side_is_not_grown_to_a_sedan() {
        // 19 Dec, pixi run perception: Ravensim's parked car (our own, 2.1 x 1.0 m) 10 m
        // ahead and 3 m left, its end and side seen (2.35 x 1.25 with the cubes). It grew
        // to 4.5 m, its middle 1.1 m past the car.
        let car = seen(9.7, 3.5, 2.35, 1.25);
        let out = whole("truck", car, [0.0, 0.0]);
        assert!(out.length < 3.0, "{out:?}");
        assert!((out.x - car.x).abs() < 0.3, "{out:?}");
        // The same car end on, straight ahead: its side unseen, grown as before.
        let ahead = whole("truck", seen(9.7, 0.0, 0.4, 1.25), [0.0, 0.0]);
        assert!((ahead.length - CAR_LENGTH).abs() < 1e-12);
    }

    #[test]
    fn a_side_at_a_glance_still_grows_to_a_car() {
        // A sedan 30 m ahead, its side 1.75 m off the line: at a 3.2° glance, too sparse
        // to tell where it ends. Grown to a car's length.
        let out = whole("car", seen(30.0, 2.0, 2.4, 0.5), [0.0, 0.0]);
        assert!((out.length - CAR_LENGTH).abs() < 1e-12, "{out:?}");
        // Seen 25 m ahead, 3 m off (6.4°): a beam every 0.78 m, two may be gone.
        let most = unseen_at_most(seen(25.0, 3.5, 2.4, 1.0), true, [0.0, 0.0], BEAM_STEP);
        assert!(most > 1.5 && most < 2.0, "{most}");
    }

    #[test]
    fn the_bound_only_tightens_while_it_stays_still() {
        // A 2.1 m car on the left; the viewer drives past along x from 28 m behind.
        let mut wholes = Wholes::default();
        let car = seen(32.3, 3.5, 2.35, 1.25);
        let far = wholes.outline(5, "truck", car, [4.0, 0.0], 0.0);
        let near = wholes.outline(5, "truck", car, [24.0, 0.0], 0.1);
        assert!(near.length < far.length, "{far:?} then {near:?}");
        // Driving off again, far behind it: the box never grows back.
        let behind = wholes.outline(5, "truck", car, [70.0, 0.0], 0.2);
        assert!((behind.length - near.length).abs() < 1e-12);
        // Its near end (the one first seen) never moves.
        for out in [far, near, behind] {
            assert!((out.x - out.length / 2.0 - (car.x - car.length / 2.0)).abs() < 1e-12);
        }
    }
}
