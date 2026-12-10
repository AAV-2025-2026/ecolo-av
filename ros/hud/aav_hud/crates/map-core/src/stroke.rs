//! A line as triangles, with round corners and round ends: how the streets get smooth
//! bends and clean crossings.
//!
//! - each segment: a rectangle (two triangles);
//! - each bend: a small fan on its outer side;
//! - each end: half a circle.
//!
//! The fans are only as fine as the screen can show, and left out on hairlines and on
//! bends too small to see, so a map of thousands of streets stays cheap to draw.

use std::f32::consts::{FRAC_PI_2, PI, TAU};

/// A bend whose gap is smaller than this is left open: nobody sees it (pixels).
const GAP_PX: f32 = 0.15;
/// How far a fan's flat edge may sit inside the true circle, in pixels.
const FLATNESS_PX: f32 = 0.2;
/// Half as wide as this on the screen, a line is drawn with no rounding.
const HAIRLINE_PX: f32 = 0.9;

/// How wide a line is: in the map, and on the screen (which sets how round it must be).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pen {
    /// Half the width, map metres.
    pub half_m: f32,
    /// Half the width, pixels.
    pub half_px: f32,
}

impl Pen {
    /// A pen `px` pixels wide, at `px_per_m` pixels a metre.
    #[must_use]
    pub fn new(px: f32, px_per_m: f32) -> Self {
        Self {
            half_m: px / px_per_m / 2.0,
            half_px: px / 2.0,
        }
    }

    /// The largest angle one flat edge may stand for; None: no rounding at all.
    fn step(self) -> Option<f32> {
        (self.half_px > HAIRLINE_PX).then(|| 2.0 * (1.0 - FLATNESS_PX / self.half_px).acos())
    }
}

/// Cuts a line into triangles: `emit` gets their corners, three by three, every one
/// counter-clockwise (a graphics card may leave out the others).
pub fn stroke(points: &[[f32; 2]], pen: Pen, mut emit: impl FnMut([f32; 2])) {
    let h = pen.half_m;
    let step = pen.step();
    // Where the last segment ended, and its heading.
    let mut last: Option<([f32; 2], f32)> = None;
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy);
        if length <= f32::EPSILON {
            continue;
        }
        // Across the line, to its left, half the width.
        let (nx, ny) = (-dy / length * h, dx / length * h);
        let [al, ar] = [[a[0] + nx, a[1] + ny], [a[0] - nx, a[1] - ny]];
        let [bl, br] = [[b[0] + nx, b[1] + ny], [b[0] - nx, b[1] - ny]];
        for p in [al, ar, br, al, br, bl] {
            emit(p);
        }
        if let Some(step) = step {
            let heading = dy.atan2(dx);
            match last {
                None => fan(a, h, heading + FRAC_PI_2, PI, step, &mut emit),
                Some((_, old)) => bend(a, pen, old, heading, step, &mut emit),
            }
            last = Some((b, heading));
        }
    }
    if let (Some(step), Some((end, heading))) = (step, last) {
        fan(end, h, heading - FRAC_PI_2, PI, step, &mut emit);
    }
}

/// Fills the gap on a bend's outer side, between two headings.
fn bend(c: [f32; 2], pen: Pen, old: f32, new: f32, step: f32, emit: &mut impl FnMut([f32; 2])) {
    let turn = (new - old + PI).rem_euclid(TAU) - PI;
    if turn.abs() * pen.half_px < GAP_PX {
        return;
    }
    // Turning left, the gap is on the right; turning right, on the left.
    let side = if turn > 0.0 { -FRAC_PI_2 } else { FRAC_PI_2 };
    fan(c, pen.half_m, old + side, turn, step, emit);
}

/// A pie slice: from the angle `from`, through `sweep` radians.
fn fan(c: [f32; 2], r: f32, from: f32, sweep: f32, step: f32, emit: &mut impl FnMut([f32; 2])) {
    let n = (sweep.abs() / step).ceil().clamp(1.0, 24.0);
    let at = |i: f32| {
        let (sin, cos) = (from + sweep * i / n).sin_cos();
        [c[0] + r * cos, c[1] + r * sin]
    };
    let mut edge = at(0.0);
    for i in 1..=n as u32 {
        let next = at(i as f32);
        let (first, second) = if sweep < 0.0 {
            (next, edge)
        } else {
            (edge, next)
        };
        emit(c);
        emit(first);
        emit(second);
        edge = next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cut(points: &[[f32; 2]], pen: Pen) -> Vec<[f32; 2]> {
        let mut out = Vec::new();
        stroke(points, pen, |p| out.push(p));
        out
    }

    fn covers(triangles: &[[f32; 2]], p: [f32; 2]) -> bool {
        let side = |a: [f32; 2], b: [f32; 2]| {
            (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        };
        triangles.chunks(3).any(|t| {
            let s = [side(t[0], t[1]), side(t[1], t[2]), side(t[2], t[0])];
            s.iter().all(|&v| v >= -1e-5) || s.iter().all(|&v| v <= 1e-5)
        })
    }

    /// 10 m wide, 10 pixels a metre.
    const WIDE: Pen = Pen {
        half_m: 5.0,
        half_px: 50.0,
    };

    #[test]
    fn a_pen_is_as_wide_as_asked() {
        let p = Pen::new(20.0, 4.0);
        assert_eq!((p.half_m, p.half_px), (2.5, 10.0));
    }

    #[test]
    fn a_hairline_is_only_its_rectangles() {
        let thin = Pen::new(1.0, 1.0);
        let t = cut(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]], thin);
        assert_eq!(t.len(), 12);
        assert!(cut(&[[0.0, 0.0]], thin).is_empty());
        assert!(cut(&[[1.0, 1.0], [1.0, 1.0]], WIDE).is_empty());
    }

    #[test]
    fn both_ends_are_round() {
        let t = cut(&[[0.0, 0.0], [100.0, 0.0]], WIDE);
        assert_eq!(t.len() % 3, 0);
        for p in [[-4.9, 0.0], [104.9, 0.0], [-3.4, 3.4], [103.4, -3.4]] {
            assert!(covers(&t, p), "{p:?} is missing");
        }
        // Round, not square.
        assert!(!covers(&t, [-4.5, 4.5]));
        assert!(!covers(&t, [104.5, 4.5]));
    }

    #[test]
    fn a_bend_has_no_notch_either_way() {
        for s in [1.0, -1.0] {
            // East, then a sharp turn to the left (or the right).
            let t = cut(&[[0.0, 0.0], [100.0, 0.0], [100.0, 100.0 * s]], WIDE);
            assert!(covers(&t, [103.4, -3.4 * s]), "the outer corner, {s}");
            assert!(!covers(&t, [104.5, -4.5 * s]), "round, not a point, {s}");
        }
        // Across the west (headings +-180 degrees): still the short way round.
        let t = cut(&[[0.0, 0.0], [-100.0, 1.0], [-200.0, 0.0]], WIDE);
        assert!(t.iter().all(|p| p[1].abs() < 6.1));
    }

    #[test]
    fn every_triangle_goes_the_same_way_round() {
        // Left and right bends, and every way a line can head.
        let zigzag = [
            [0.0, 0.0],
            [40.0, 0.0],
            [60.0, 30.0],
            [100.0, 0.0],
            [60.0, -60.0],
            [-40.0, -70.0],
        ];
        for t in cut(&zigzag, WIDE).chunks(3) {
            let (a, b, c) = (t[0], t[1], t[2]);
            let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            assert!(area > 0.0, "{t:?}");
        }
    }

    #[test]
    fn small_bends_cost_nothing() {
        let straight = cut(&[[0.0, 0.0], [100.0, 0.0]], WIDE).len();
        let nearly = cut(&[[0.0, 0.0], [50.0, 0.0], [100.0, 0.1]], WIDE).len();
        assert_eq!(nearly, straight + 6);
    }
}
