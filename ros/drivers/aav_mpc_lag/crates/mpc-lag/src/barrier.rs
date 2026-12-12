//! Control barrier functions for the plan: a keep-out circle the car may come near, and
//! never enter (22 Nov; the package's README, "Barriers").
//!
//! Off by default:
//! nothing in the stack turns it on.
//!
//! The idea is A. M. Ali, C. Shen and H. A. Hashim's ("A linear MPC with control barrier
//! functions for differential drive robots", IET Control Theory & Applications, 2024):
//! instead of "stay R away", which does nothing until the obstacle is inside the horizon,
//! ask that the barrier **H shrinks by at most a fraction a tick**:
//!
//! ```text
//!   H(next) >= (1 - gamma) H(now)        H > 0: safe, H = 0: the edge, H < 0: inside
//! ```
//!
//! So H can get close to 0 and never crosses it: by induction, H(0) >= 0 gives H(k) >= 0
//! for every k ([`decays_no_faster`], tested below).
//!
//! Ours differs from the paper's in the model: theirs is a unicycle made linear by
//! dynamic feedback linearization; ours is the lag-aware bicycle in the path's frame,
//! linearised each tick about the last plan. So here H is linearised too ([`Circle::gradient`]),
//! and the rule holds for the plan's model, not yet for the car: the paper's proofs don't
//! carry over as they are. No ROS here.
//!
//! | In the path's frame | |
//! |---|---|
//! | the circle | its centre at (`s`, `e_y`), `radius` m: the object, the car's own half-width and a margin |
//! | the car | one point, `ahead` m in front of base_link along its heading (its body's middle) |
//! | H | (distance from that point to the centre)² - radius² |

use ego_core::stop_law::StopCurve;

use crate::path::Path;

/// m between the points checked along the car's bend ([`Circle::met_within`]).
pub const ARC_STEP: f64 = 0.05;

/// m the stop rule looks on at least from inside a circle ([`Circle::blocks`]): a car
/// standing still has no room to stop in, yet its first creep must be checked.
pub const INSIDE_LOOK: f64 = 0.3;

/// A keep-out circle in the path's frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Circle {
    /// m along the path to its centre.
    pub s: f64,
    /// m left of the path to its centre.
    pub e_y: f64,
    /// m: the object's radius, the car's own (its body's point to its corner) and a margin.
    pub radius: f64,
}

/// How the barriers are held.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rules {
    /// The share of H a tick may use up, 0..1: small = it turns away early and gently;
    /// 1 = only "never inside", as late as a distance limit.
    pub gamma: f64,
    /// m from base_link to the body's point the circle is measured from.
    pub ahead: f64,
    /// m: half the body's length and half its width, about the body's point (the box a
    /// circle the car is already inside is checked against, [`Circle::blocks`]). Its
    /// corner, `hypot(half_length, half_width)`, is the car's own radius in each circle.
    pub half_length: f64,
    /// m: see `half_length`.
    pub half_width: f64,
    /// The cost on a tick's slack (the rule broken in the plan, m²): high, so a slack is
    /// used only when no steering or braking can hold the rule.
    pub weight: f64,
    /// How the car stops, S(v): the one stopping law ego, the behaviour planner and the
    /// safety filter use (`ego_core::stop_law`). The stop rule asks a stop while S(v)
    /// still fits before the circle ([`room_to_stop`]).
    pub stop: StopCurve,
}

impl Rules {
    /// The rules with this car's stopping law: gamma 0.05, the body's point 0.8 m ahead,
    /// the body 2 m by 1 m about it (vehicle.yaml's).
    #[must_use]
    pub fn new(stop: StopCurve) -> Self {
        Rules {
            gamma: 0.05,
            ahead: 0.8,
            half_length: 1.0,
            half_width: 0.5,
            weight: 1.0e4,
            stop,
        }
    }

    /// Whether the numbers can be used: gamma in (0, 1], ahead finite, a weight above 0,
    /// the body's box above 0 each way.
    #[must_use]
    pub fn valid(&self) -> bool {
        self.gamma > 0.0
            && self.gamma <= 1.0
            && self.ahead.is_finite()
            && self.weight > 0.0
            && self.half_length > 0.0
            && self.half_length.is_finite()
            && self.half_width > 0.0
            && self.half_width.is_finite()
    }

    /// m from the body's point to its corner: the car's own part of each circle's radius.
    #[must_use]
    pub fn body_radius(&self) -> f64 {
        self.half_length.hypot(self.half_width)
    }
}

impl Circle {
    /// A circle at a point of the world, put in the path's frame: `(x, y)` its centre.
    ///
    /// The path's frame bends with the path, so this is right where the path is straight
    /// beside the circle, and close where `radius` is small against the bend's radius.
    #[must_use]
    pub fn from_world(path: &Path, x: f64, y: f64, radius: f64) -> Self {
        let foot = path.project((x, y), 0, f64::INFINITY);
        Circle {
            s: foot.s,
            e_y: foot.cross,
            radius,
        }
    }

    /// The body's point, from the circle's centre: (along the path, to its left), m.
    fn offset(&self, e_y: f64, e_th: f64, s: f64, ahead: f64) -> (f64, f64) {
        (
            s + ahead * e_th.cos() - self.s,
            e_y + ahead * e_th.sin() - self.e_y,
        )
    }

    /// H, m²: above 0 outside the circle, 0 on its edge, below 0 inside.
    #[must_use]
    pub fn h(&self, e_y: f64, e_th: f64, s: f64, ahead: f64) -> f64 {
        let (along, left) = self.offset(e_y, e_th, s, ahead);
        along * along + left * left - self.radius * self.radius
    }

    /// How H changes with (e_y, e_theta, s): the plan's linear H is `h + gradient . change`.
    #[must_use]
    pub fn gradient(&self, e_y: f64, e_th: f64, s: f64, ahead: f64) -> [f64; 3] {
        let (along, left) = self.offset(e_y, e_th, s, ahead);
        [
            2.0 * left,
            2.0 * ahead * (left * e_th.cos() - along * e_th.sin()),
            2.0 * along,
        ]
    }

    /// m straight on, along the car's heading, from the body's point to the circle's edge:
    /// `None` if that line misses the circle or leads away from it; 0 inside it.
    #[must_use]
    pub fn reach(&self, e_y: f64, e_th: f64, s: f64, ahead: f64) -> Option<f64> {
        let (along, left) = self.offset(e_y, e_th, s, ahead);
        let h = along * along + left * left - self.radius * self.radius;
        if h <= 0.0 {
            return Some(0.0);
        }
        // |offset + t u|² = radius², u the heading: t² + 2 b t + h = 0.
        let b = along * e_th.cos() + left * e_th.sin();
        let disc = b * b - h;
        (b < 0.0 && disc >= 0.0).then(|| -b - disc.sqrt())
    }

    /// Whether the car meets the circle within `room` m if it holds its steering: along
    /// the bend it is on (`bend`, 1/m, + left: tan(wheels) / wheelbase, less the path's
    /// own), the body's point checked every [`ARC_STEP`]. The stop rule's look ahead:
    /// "if I brake now, as I am steering now, do I touch?"
    #[must_use]
    pub fn met_within(
        &self,
        e_y: f64,
        e_th: f64,
        s: f64,
        ahead: f64,
        bend: f64,
        room: f64,
    ) -> bool {
        let steps = (room.max(0.0) / ARC_STEP).ceil() as usize;
        let (mut along, mut left, mut heading) = (s, e_y, e_th);
        (0..=steps).any(|_| {
            let inside = self.h(left, heading, along, ahead) <= 0.0;
            // base_link a step on, the heading at mid-step.
            let mid = heading + 0.5 * bend * ARC_STEP;
            along += ARC_STEP * mid.cos();
            left += ARC_STEP * mid.sin();
            heading += bend * ARC_STEP;
            inside
        })
    }

    /// m from the car's body (the box of `rules` about the body's point) to the circle's
    /// centre: 0 with the centre inside the box.
    #[must_use]
    pub fn box_distance(&self, e_y: f64, e_th: f64, s: f64, rules: &Rules) -> f64 {
        let (along, left) = self.offset(e_y, e_th, s, rules.ahead);
        // The centre from the body's point, turned into the car's own frame.
        let (sin, cos) = e_th.sin_cos();
        let (cx, cy) = (-along, -left);
        let (fx, fy) = (cx * cos + cy * sin, -cx * sin + cy * cos);
        let nx = fx.clamp(-rules.half_length, rules.half_length);
        let ny = fy.clamp(-rules.half_width, rules.half_width);
        (fx - nx).hypot(fy - ny)
    }

    /// The stop rule's question for this circle: holding its bend for `room` m, does the
    /// car go where it may not?
    ///
    /// - Outside the circle: whether it meets it ([`Circle::met_within`]), as always.
    /// - Already inside (the thing came to the car: a car passing close, 5 Dec): the
    ///   circle, sized for the body's corner all round, can't be held, and standing still
    ///   would hold the car there for good. So the body's own box is checked instead,
    ///   over at least [`INSIDE_LOOK`] m: it may not come nearer the centre than the
    ///   object and the margin (the circle less the body's radius), nor nearer than it
    ///   is now when already closer. Driving on past, or away, is allowed.
    #[must_use]
    pub fn blocks(&self, e_y: f64, e_th: f64, s: f64, rules: &Rules, bend: f64, room: f64) -> bool {
        if self.h(e_y, e_th, s, rules.ahead) > 0.0 {
            return self.met_within(e_y, e_th, s, rules.ahead, bend, room);
        }
        let need = self.radius - rules.body_radius();
        let floor = need.min(self.box_distance(e_y, e_th, s, rules)) - 1e-9;
        let steps = (room.max(INSIDE_LOOK) / ARC_STEP).ceil() as usize;
        let (mut along, mut left, mut heading) = (s, e_y, e_th);
        (0..=steps).any(|_| {
            let mid = heading + 0.5 * bend * ARC_STEP;
            along += ARC_STEP * mid.cos();
            left += ARC_STEP * mid.sin();
            heading += bend * ARC_STEP;
            self.box_distance(left, heading, along, rules) < floor
        })
    }

    /// m from the body's point to the circle's edge: below 0 inside.
    #[must_use]
    pub fn clearance(&self, e_y: f64, e_th: f64, s: f64, ahead: f64) -> f64 {
        let (along, left) = self.offset(e_y, e_th, s, ahead);
        along.hypot(left) - self.radius
    }
}

/// m the tracker keeps clear straight ahead before it asks a stop: the stopping law's
/// S(v), and the way the car goes on at `v` for `wait` s more (the tracker's own dead
/// time, and the tick the answer takes).
#[must_use]
pub fn room_to_stop(stop: &StopCurve, v: f64, wait: f64) -> f64 {
    let v = v.max(0.0);
    stop.distance(v) + v * wait
}

/// The barrier's rule for one tick: `next >= (1 - gamma) now`, within `tolerance`.
#[must_use]
pub fn decays_no_faster(now: f64, next: f64, gamma: f64, tolerance: f64) -> bool {
    next >= (1.0 - gamma) * now - tolerance
}

#[cfg(test)]
mod tests {
    use super::*;

    const C: Circle = Circle {
        s: 10.0,
        e_y: 0.5,
        radius: 2.0,
    };

    #[test]
    fn h_is_zero_on_the_edge_and_its_sign_says_which_side() {
        // The body's point 2 m short of the centre, on its line.
        assert!(C.h(0.5, 0.0, 7.2, 0.8).abs() < 1e-12);
        assert!(C.h(0.5, 0.0, 6.0, 0.8) > 0.0);
        assert!(C.h(0.5, 0.0, 8.0, 0.8) < 0.0);
        assert!((C.clearance(0.5, 0.0, 6.2, 0.8) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_gradient_is_hs_slope() {
        let (e_y, e_th, s, ahead) = (-0.3, 0.2, 8.1, 0.8);
        let g = C.gradient(e_y, e_th, s, ahead);
        let eps = 1e-6;
        let h0 = C.h(e_y, e_th, s, ahead);
        let slopes = [
            (C.h(e_y + eps, e_th, s, ahead) - h0) / eps,
            (C.h(e_y, e_th + eps, s, ahead) - h0) / eps,
            (C.h(e_y, e_th, s + eps, ahead) - h0) / eps,
        ];
        for (a, b) in g.iter().zip(slopes) {
            assert!((a - b).abs() < 1e-4, "{a} against {b}");
        }
    }

    #[test]
    fn the_rule_kept_every_tick_never_reaches_the_inside() {
        // The proof's induction, run: the worst the rule allows, 1000 ticks on.
        for gamma in [0.01, 0.05, 0.5, 1.0] {
            let mut h = 3.0_f64;
            for _ in 0..1000 {
                let next = (1.0 - gamma) * h;
                assert!(decays_no_faster(h, next, gamma, 0.0));
                assert!(next >= 0.0);
                h = next;
            }
        }
        // And one tick that breaks it is seen.
        assert!(!decays_no_faster(1.0, 0.9, 0.05, 1e-9));
    }

    #[test]
    fn from_inside_the_rule_asks_the_way_out() {
        // H < 0: (1 - gamma) H is nearer 0 than H, so the next H must be higher.
        let (now, gamma) = (-1.0, 0.1);
        assert!(!decays_no_faster(now, now, gamma, 1e-12));
        assert!(decays_no_faster(now, -0.9, gamma, 1e-12));
    }

    #[test]
    fn the_reach_is_the_way_straight_on_to_the_edge() {
        // Heading at the centre from 5 m short of it: 3 m to the edge.
        let reach = C.reach(0.5, 0.0, 4.2, 0.8).expect("it is ahead");
        assert!((reach - 3.0).abs() < 1e-12);
        // Past it, beside it by more than its radius, or turned away: nothing ahead.
        assert!(C.reach(0.5, 0.0, 13.0, 0.8).is_none());
        assert!(C.reach(3.0, 0.0, 4.2, 0.8).is_none());
        assert!(C.reach(0.5, 1.5, 4.2, 0.8).is_none());
        assert_eq!(C.reach(0.5, 0.0, 9.0, 0.8), Some(0.0));
    }

    #[test]
    fn holding_a_bend_the_car_meets_the_circle_or_passes_it() {
        // Straight at the centre from 5 m short: the edge is 3 m on.
        assert!(!C.met_within(0.5, 0.0, 4.2, 0.8, 0.0, 2.9));
        assert!(C.met_within(0.5, 0.0, 4.2, 0.8, 0.0, 3.1));
        // On a bend of 3 m radius to the right it turns away before the edge.
        assert!(!C.met_within(0.5, 0.0, 4.2, 0.8, -1.0 / 3.0, 6.0));
        // Already past it, or inside it.
        assert!(!C.met_within(0.5, 0.0, 13.0, 0.8, 0.0, 5.0));
        assert!(C.met_within(0.5, 0.0, 9.0, 0.8, 0.0, 0.0));
    }

    #[test]
    fn the_room_to_stop_is_the_stopping_law_and_the_wait() {
        let stop = StopCurve::new(1.0, 2.0, 0.5).expect("a curve");
        assert_eq!(room_to_stop(&stop, 0.0, 0.15), 0.0);
        // tau = 0.5 + 1 / 4; S(2) = 2 x 0.75 + 4 / 2 = 3.5; and 2 x 0.15 of waiting.
        assert!((room_to_stop(&stop, 2.0, 0.15) - 3.8).abs() < 1e-12);
        assert!(room_to_stop(&stop, 2.0, 0.15) > 2.0 * room_to_stop(&stop, 1.0, 0.15));
    }

    fn box_rules() -> Rules {
        Rules::new(StopCurve::new(1.0, 2.0, 0.5).expect("a curve"))
    }

    #[test]
    fn the_box_distance_is_to_the_bodys_side_or_end() {
        let r = box_rules();
        // A centre 2 m left of the body's point: 1.5 m from the body's side.
        let beside = Circle {
            s: 0.8,
            e_y: 2.0,
            radius: 1.0,
        };
        assert!((beside.box_distance(0.0, 0.0, 0.0, &r) - 1.5).abs() < 1e-12);
        // 3 m dead ahead of it: 2 m from the front.
        let ahead = Circle {
            s: 3.8,
            e_y: 0.0,
            radius: 1.0,
        };
        assert!((ahead.box_distance(0.0, 0.0, 0.0, &r) - 2.0).abs() < 1e-12);
        // Turned 90 degrees left (the body's point now 0.8 m left of base_link), a centre
        // 2.5 m left of base_link is 1.7 m ahead of the body's point: 0.7 m off its front.
        let left = Circle {
            s: 0.0,
            e_y: 2.5,
            radius: 1.0,
        };
        let turned = left.box_distance(0.0, std::f64::consts::FRAC_PI_2, 0.0, &r);
        assert!((turned - 0.7).abs() < 1e-9, "{turned}");
        // Inside the box: 0.
        assert_eq!(ahead.box_distance(0.0, 0.0, 3.5, &r), 0.0);
    }

    #[test]
    fn inside_a_circle_it_may_drive_on_past_but_never_nearer() {
        // Another car (1 m round) 2 m left, beside the car, came inside its circle (the
        // body's radius and a 0.2 m margin round it): 1 m of real gap to its side.
        let r = box_rules();
        let radius = 1.0 + r.body_radius() + 0.2;
        let other = |s| Circle {
            s,
            e_y: 2.0,
            radius,
        };
        for s in [0.0, 0.8, 1.6] {
            let c = other(s);
            assert!(c.h(0.0, 0.0, 0.0, r.ahead) < 0.0, "inside at {s}");
            // Before the fix: inside was "met" at once, so the stop held for good.
            assert!(c.met_within(0.0, 0.0, 0.0, r.ahead, 0.0, 0.0));
            assert!(
                !c.blocks(0.0, 0.0, 0.0, &r, 0.0, 0.0),
                "standing beside at {s}"
            );
            assert!(!c.blocks(0.0, 0.0, 0.0, &r, 0.0, 3.0), "driving on at {s}");
        }
        // Turning in toward it: blocked once the turn would close the gap within the room
        // (a creep from standing, 0.3 m, barely moves it sideways).
        let c = other(1.5);
        assert!(!c.blocks(0.0, 0.0, 0.0, &r, 1.0 / 2.0, 0.0));
        assert!(c.blocks(0.0, 0.0, 0.0, &r, 1.0 / 2.0, 2.0));
        // Closer than the object and the margin (1.1 m from the side, 1.2 asked): abreast,
        // it may go on past, keeping the gap it has, but not in; still ahead of it, it
        // may not close the gap; nor drive at a thing dead ahead.
        let near = |s| Circle {
            s,
            e_y: 1.6,
            radius,
        };
        assert!(!near(0.8).blocks(0.0, 0.0, 0.0, &r, 0.0, 2.0));
        assert!(near(0.8).blocks(0.0, 0.0, 0.0, &r, 0.3, 2.0));
        assert!(near(2.0).blocks(0.0, 0.0, 0.0, &r, 0.0, 2.0));
        let dead_ahead = Circle {
            s: 3.0,
            e_y: 0.0,
            radius,
        };
        assert!(dead_ahead.blocks(0.0, 0.0, 0.0, &r, 0.0, 0.0));
    }

    #[test]
    fn outside_a_circle_the_rule_is_the_one_it_was() {
        let r = box_rules();
        for (e_y, s, bend, room) in [
            (0.5, 4.2, 0.0, 2.9),
            (0.5, 4.2, 0.0, 3.1),
            (0.5, 4.2, -1.0 / 3.0, 6.0),
        ] {
            assert_eq!(
                C.blocks(e_y, 0.0, s, &r, bend, room),
                C.met_within(e_y, 0.0, s, r.ahead, bend, room)
            );
        }
    }

    #[test]
    fn a_body_with_no_size_is_refused() {
        let r = box_rules();
        assert!(r.valid());
        assert!(!Rules {
            half_width: 0.0,
            ..r
        }
        .valid());
        assert!(!Rules {
            half_length: f64::NAN,
            ..r
        }
        .valid());
        assert!((r.body_radius() - 1.25_f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn a_circle_of_the_world_lands_in_the_paths_frame() {
        let line: Vec<_> = (0..200).map(|i| (f64::from(i) * 0.1, 0.0, 0.0)).collect();
        let path = Path::new(&line).expect("a path");
        let c = Circle::from_world(&path, 12.0, -0.7, 1.5);
        assert!((c.s - 12.0).abs() < 1e-6 && (c.e_y + 0.7).abs() < 1e-6);
    }
}
