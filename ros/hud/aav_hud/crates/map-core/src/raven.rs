//! Carleton's Ravens: our own raven (the web page's `raven.svg`), painted on the two
//! fields the teams play on, as it would be on the turf. Only shapes: no picture, and not
//! the university's logo.

use crate::view::Tilt;

/// The fields, by their OpenStreetMap way: MNP Park's football field, and the soccer
/// pitch south of the Ice House.
pub const FIELDS: [&str; 2] = ["130299328", "130330560"];

/// How much of a field's short side the raven takes.
const SHARE: f32 = 0.72;
/// The drawing's middle and width, in `raven.svg`'s own units (y down).
const MIDDLE: [f32; 2] = [16.5, 17.0];
const WIDTH: f32 = 29.0;

/// `raven.svg`'s body, its curves as short lines.
const BODY: [[f32; 2]; 21] = [
    [2.0, 10.5],
    [8.0, 7.5],
    [9.4, 6.1],
    [11.25, 5.25],
    [13.1, 4.9],
    [15.0, 5.0],
    [17.4, 5.8],
    [19.5, 9.0],
    [24.0, 13.5],
    [31.0, 22.0],
    [25.5, 21.5],
    [22.0, 22.0],
    [18.8, 21.8],
    [16.6, 21.3],
    [14.5, 20.1],
    [12.5, 18.5],
    [11.1, 16.9],
    [10.2, 15.2],
    [9.7, 13.6],
    [9.5, 12.0],
    [2.0, 11.0],
];
/// The wing's edge, and how wide it is drawn.
const WING: [[f32; 2]; 6] = [
    [12.5, 12.0],
    [15.2, 12.5],
    [18.2, 13.6],
    [21.1, 15.2],
    [24.1, 17.5],
    [27.0, 20.5],
];
const WING_HALF: f32 = 0.6;
/// Its legs and toes.
const LEGS: [[[f32; 2]; 2]; 6] = [
    [[16.0, 21.5], [15.0, 28.0]],
    [[15.0, 28.0], [13.0, 29.0]],
    [[15.0, 28.0], [17.0, 29.0]],
    [[19.5, 21.5], [19.5, 28.0]],
    [[19.5, 28.0], [18.0, 29.2]],
    [[19.5, 28.0], [21.0, 29.2]],
];
const LEG_HALF: f32 = 0.65;
const EYE: [f32; 2] = [12.5, 8.0];
const EYE_RADIUS: f32 = 1.1;

/// A field the Ravens play on, map metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Field {
    /// Its middle.
    middle: [f32; 2],
    /// Along its long side, of length 1.
    along: [f32; 2],
    /// Its short side, metres.
    short: f32,
}

/// The raven's triangles on a field, map metres.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Painted {
    /// In the lines' white.
    pub paint: Vec<[f32; 2]>,
    /// Where the turf shows through: the wing and the eye.
    pub turf: Vec<[f32; 2]>,
}

impl Field {
    /// The field with this outline; `None` if it has no size.
    #[must_use]
    pub fn new(ring: &[[f32; 2]]) -> Option<Self> {
        let sides = ring.iter().zip(ring.iter().cycle().skip(1));
        let long = sides
            .map(|(a, b)| [b[0] - a[0], b[1] - a[1]])
            .max_by(|a, b| a[0].hypot(a[1]).total_cmp(&b[0].hypot(b[1])))?;
        let length = long[0].hypot(long[1]);
        if length <= 0.0 {
            return None;
        }
        let along = long.map(|v| v / length);
        // The outline's reach along the field, and across it.
        let reach = |axis: [f32; 2]| {
            let on = |p: &[f32; 2]| p[0] * axis[0] + p[1] * axis[1];
            let least = ring.iter().map(on).fold(f32::INFINITY, f32::min);
            let most = ring.iter().map(on).fold(f32::NEG_INFINITY, f32::max);
            (least, most)
        };
        let across = [-along[1], along[0]];
        let ((x0, x1), (y0, y1)) = (reach(along), reach(across));
        let (x, y) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        Some(Self {
            middle: [0, 1].map(|i| along[i] * x + across[i] * y),
            along,
            short: (x1 - x0).min(y1 - y0),
        })
    }

    /// Which of the field's four ways is nearest the top of the 2.5D map: the raven's up.
    fn up(&self) -> [f32; 2] {
        let [x, y] = self.along;
        let (s, c) = Tilt::RAISED.turn.sin_cos();
        let top = [s as f32, c as f32];
        let [first, rest @ ..] = [[x, y], [-y, x], [-x, -y], [y, -x]];
        let dot = |v: &[f32; 2]| v[0] * top[0] + v[1] * top[1];
        rest.into_iter()
            .fold(first, |best, v| if dot(&v) > dot(&best) { v } else { best })
    }

    /// The raven on it.
    #[must_use]
    pub fn raven(&self) -> Painted {
        let up = self.up();
        let right = [up[1], -up[0]];
        let scale = SHARE * self.short / WIDTH;
        let place = |p: [f32; 2]| {
            let (x, y) = ((p[0] - MIDDLE[0]) * scale, (MIDDLE[1] - p[1]) * scale);
            [0, 1].map(|i| self.middle[i] + right[i] * x + up[i] * y)
        };
        let mut corners: Vec<u32> = Vec::new();
        earcut::Earcut::new().earcut(BODY.iter().copied(), &[], &mut corners);
        let mut paint: Vec<[f32; 2]> = corners.iter().map(|&i| BODY[i as usize]).collect();
        paint.extend(LEGS.iter().flat_map(|[a, b]| bar(*a, *b, LEG_HALF)));
        let mut turf: Vec<[f32; 2]> = WING
            .windows(2)
            .flat_map(|w| bar(w[0], w[1], WING_HALF))
            .collect();
        turf.extend(disc(EYE, EYE_RADIUS));
        Painted {
            paint: paint.into_iter().map(place).collect(),
            turf: turf.into_iter().map(place).collect(),
        }
    }
}

/// A straight bar's two triangles.
fn bar(a: [f32; 2], b: [f32; 2], half: f32) -> [[f32; 2]; 6] {
    let d = [b[0] - a[0], b[1] - a[1]];
    let length = d[0].hypot(d[1]).max(f32::EPSILON);
    let side = [-d[1] / length * half, d[0] / length * half];
    let corner = |p: [f32; 2], way: f32| [p[0] + way * side[0], p[1] + way * side[1]];
    let [a0, a1, b0, b1] = [
        corner(a, 1.0),
        corner(a, -1.0),
        corner(b, 1.0),
        corner(b, -1.0),
    ];
    [a0, a1, b1, a0, b1, b0]
}

fn disc(middle: [f32; 2], radius: f32) -> impl Iterator<Item = [f32; 2]> {
    const SIDES: u8 = 16;
    let on = move |i: u8| {
        let (s, c) = (f32::from(i) / f32::from(SIDES) * std::f32::consts::TAU).sin_cos();
        [middle[0] + radius * c, middle[1] + radius * s]
    };
    (0..SIDES).flat_map(move |i| [middle, on(i), on(i + 1)])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 140 m by 60 m, its long side 113 degrees from east, as MNP Park's.
    fn football() -> Vec<[f32; 2]> {
        let (s, c) = 113_f32.to_radians().sin_cos();
        [[-70.0, -30.0], [70.0, -30.0], [70.0, 30.0], [-70.0, 30.0]]
            .map(|[x, y]: [f32; 2]| [200.0 + x * c - y * s, 400.0 + x * s + y * c])
            .to_vec()
    }

    #[test]
    fn the_raven_stays_on_its_field() {
        let field = Field::new(&football()).expect("a field");
        assert!((field.short - 60.0).abs() < 0.01);
        assert!((field.middle[0] - 200.0).abs() < 0.01 && (field.middle[1] - 400.0).abs() < 0.01);
        let raven = field.raven();
        assert!(raven.paint.len().is_multiple_of(3) && raven.turf.len().is_multiple_of(3));
        for p in raven.paint.iter().chain(&raven.turf) {
            let d = [p[0] - 200.0, p[1] - 400.0];
            let on = |a: [f32; 2]| (d[0] * a[0] + d[1] * a[1]).abs();
            assert!(on(field.along) < 70.0, "{p:?}");
            assert!(on([-field.along[1], field.along[0]]) < 30.0, "{p:?}");
        }
    }

    #[test]
    fn the_raven_stands_up_on_the_tilted_map() {
        let up = Field::new(&football()).expect("a field").up();
        let top = Tilt::RAISED.project(crate::geom::Point::new(up[0].into(), up[1].into()));
        // Up the screen is a smaller y.
        assert!(top.y < 0.0 && top.y.abs() > top.x.abs() * 0.5, "{top:?}");
    }

    #[test]
    fn no_outline_no_field() {
        assert_eq!(Field::new(&[]), None);
        assert_eq!(Field::new(&[[1.0, 1.0]; 3]), None);
    }
}
