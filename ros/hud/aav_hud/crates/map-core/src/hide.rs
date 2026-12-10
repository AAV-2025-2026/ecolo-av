//! What a building hides: on the raised map (2.5D) its walls and roof cover the ground
//! behind them. A street's name never goes on a building, so the names ask here first.
//!
//! A point on the ground is hidden when, stepping from it straight towards the eye, the
//! building is met before its roof is passed.

use crate::{
    geom::Point,
    streets::{Extent, Solid},
    view::{ScreenPoint, Tilt},
};

/// Buildings on the ground, seen at one tilt.
#[derive(Debug, Clone, Copy)]
pub struct Eye {
    /// One metre up hides this much ground behind it: from that ground to the wall.
    step: [f32; 2],
}

impl Eye {
    /// The eye at this tilt. Flat, a building hides only its own ground.
    #[must_use]
    pub fn new(tilt: Tilt) -> Self {
        let d: Point = tilt.unproject(ScreenPoint::new(0.0, tilt.rise));
        Self {
            step: [d.x as f32, d.y as f32],
        }
    }

    /// Whether a building this tall covers a point on the ground.
    #[must_use]
    pub fn hides(&self, solid: &Solid, height_m: f32, point: [f32; 2]) -> bool {
        let end = [
            point[0] + self.step[0] * height_m,
            point[1] + self.step[1] * height_m,
        ];
        if !solid.bounds.touches(&Extent::around(&[point, end])) {
            return false;
        }
        let on_it = solid
            .roof
            .as_chunks::<3>()
            .0
            .iter()
            .any(|t| inside(t, point));
        on_it
            || solid
                .walls
                .iter()
                .flat_map(|w| w.windows(2))
                .any(|w| cross(point, end, w[0], w[1]))
    }
}

/// Twice the signed area of a triangle: above 0, counter-clockwise.
fn area(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Whether a point is in a triangle (its edges too).
pub(crate) fn inside(t: &[[f32; 2]], p: [f32; 2]) -> bool {
    let s = [
        area(t[0], t[1], p),
        area(t[1], t[2], p),
        area(t[2], t[0], p),
    ];
    s.iter().all(|&v| v >= 0.0) || s.iter().all(|&v| v <= 0.0)
}

/// Whether two stretches cross.
fn cross(a: [f32; 2], b: [f32; 2], c: [f32; 2], d: [f32; 2]) -> bool {
    let differ = |x: f32, y: f32| (x > 0.0) != (y > 0.0);
    differ(area(a, b, c), area(a, b, d)) && differ(area(c, d, a), area(c, d, b))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 10 m square, its south-west corner at (0, 0).
    fn block() -> Solid {
        let ring = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        Solid::new(
            None,
            None,
            vec![ring.iter().chain(ring.first()).copied().collect()],
            [0, 1, 2, 0, 2, 3].map(|i: usize| ring[i]).to_vec(),
        )
    }

    #[test]
    fn a_tall_building_hides_what_is_behind_it() {
        // North up, seen from the south: what is north of it is behind.
        let tilt = Tilt {
            turn: 0.0,
            squash: 0.5,
            rise: 1.0,
        };
        let eye = Eye::new(tilt);
        // 5 m tall hides 10 m of ground behind.
        assert!(eye.hides(&block(), 5.0, [5.0, 18.0]));
        assert!(!eye.hides(&block(), 5.0, [5.0, 22.0]));
        assert!(eye.hides(&block(), 8.0, [5.0, 22.0]));
        // In front, beside, and on it.
        assert!(!eye.hides(&block(), 50.0, [5.0, -1.0]));
        assert!(!eye.hides(&block(), 50.0, [11.0, 12.0]));
        assert!(eye.hides(&block(), 5.0, [5.0, 5.0]));
    }

    #[test]
    fn hidden_agrees_with_the_screen() {
        // A roof corner drawn exactly over a point hides it; the same point with the
        // roof a little lower shows.
        let eye = Eye::new(Tilt::RAISED);
        let up = 20.0;
        let behind = Tilt::RAISED.unproject(ScreenPoint::new(0.0, -up * Tilt::RAISED.rise));
        let p = [5.0 + behind.x as f32, 5.0 + behind.y as f32];
        assert!(eye.hides(&block(), up as f32, p));
        assert!(!eye.hides(&block(), 2.0, p));
    }

    #[test]
    fn from_above_only_its_own_ground() {
        let eye = Eye::new(Tilt::FLAT);
        assert!(eye.hides(&block(), 50.0, [5.0, 5.0]));
        assert!(!eye.hides(&block(), 50.0, [5.0, 10.5]));
    }
}
