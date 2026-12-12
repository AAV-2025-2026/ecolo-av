//! The signs over the campus: a round pin with each building's code (ME) on its roof, a
//! small tag with each named parking lot's number (P5) on its ground.
//!
//! Far out there is no room for them all: the biggest buildings keep theirs, and no two
//! ever touch; farther still they fade away ([`shown`]). A building with no code, or that
//! no tile showed, gets no pin: nothing is guessed.

use crate::{
    campus::{Campus, Way, STOREY_M},
    geom::Point,
    labels::Clear,
    view::{ScreenPoint, View, Viewport},
};

/// From this scale (pixels a metre, at 1600 x 900) the signs begin to show.
const FADE_FROM: f64 = 0.4;
/// From this one they are solid.
const FADE_TO: f64 = 0.6;

/// How big the signs are, pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sizes {
    /// A pin's radius, its edge too.
    pub pin: f32,
    /// How high a pin's middle stands over the roof.
    pub stalk: f32,
    /// Half a tag's height.
    pub tag: f32,
    /// Between a tag's letters and its ends.
    pub margin: f32,
    /// Kept clear between two signs.
    pub gap: f32,
}

/// What a sign marks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Marks {
    /// A building.
    Building(Way),
    /// A parking lot.
    Lot,
}

/// One sign on the screen.
#[derive(Debug, Clone, PartialEq)]
pub struct Sign<'a> {
    /// What it marks.
    pub marks: Marks,
    /// ME, P5.
    pub text: &'a str,
    /// Its middle, pixels.
    pub at: [f32; 2],
    /// Half its width and height, pixels.
    pub half: [f32; 2],
}

impl Sign<'_> {
    /// Whether two signs come closer than `gap`: two round pins by their middles, a tag
    /// by its box.
    fn touches(&self, other: &Self, gap: f32) -> bool {
        let away = [0, 1].map(|i| (self.at[i] - other.at[i]).abs());
        let reach = [0, 1].map(|i| self.half[i] + other.half[i] + gap);
        if self.marks != Marks::Lot && other.marks != Marks::Lot {
            return away[0].hypot(away[1]) < reach[0];
        }
        away[0] < reach[0] && away[1] < reach[1]
    }
}

/// How solid the signs are at this scale: 0 gone, 1 solid. `window`: the window's own
/// scale, 1 at 1600 x 900.
#[must_use]
pub fn shown(view: &View, window: f32) -> f32 {
    let k = view.scale.0 / f64::from(window);
    ((k - FADE_FROM) / (FADE_TO - FADE_FROM)).clamp(0.0, 1.0) as f32
}

/// The signs to draw, none touching another. `measure`: a tag's letters' width, pixels;
/// `busy`: where the car and the goal are: a lot's tag gives way to them.
pub fn place<'a>(
    campus: &'a Campus,
    view: &View,
    vp: &Viewport,
    sizes: &Sizes,
    measure: impl Fn(&str) -> f32,
    busy: &[Clear],
) -> Vec<Sign<'a>> {
    let on_screen = |p: Point| {
        let s = view.to_screen(p, vp);
        [s.x as f32, s.y as f32]
    };
    // A metre up is this many pixels.
    let up = (view.tilt.rise * view.scale.0) as f32;
    let mut pins: Vec<(f64, Way, Sign)> = campus
        .sites()
        .filter_map(|(way, site, building)| {
            let [x, y] = on_screen(site.centre());
            let sign = Sign {
                marks: Marks::Building(way),
                text: building.code.as_deref()?,
                at: [x, y - building.storeys * STOREY_M * up - sizes.stalk],
                half: [sizes.pin; 2],
            };
            Some((site.area(), way, sign))
        })
        .collect();
    // The biggest first; by its way when two are as big, so they never swap places.
    pins.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    let tags = campus.lots.iter().filter_map(|lot| {
        let text = lot.name.as_deref()?;
        Some(Sign {
            marks: Marks::Lot,
            text,
            at: on_screen(middle(&lot.ring)?),
            half: [measure(text) / 2.0 + sizes.margin, sizes.tag],
        })
    });
    let tags = tags.filter(|tag| {
        !busy.iter().any(|b| {
            let near = |i: usize| (tag.at[i] - b.at[i]).abs() < tag.half[i] + b.half;
            near(0) && near(1)
        })
    });
    let mut out: Vec<Sign> = Vec::new();
    for sign in pins.into_iter().map(|(.., sign)| sign).chain(tags) {
        let [x, y] = sign.at.map(f64::from);
        let free = !out.iter().any(|o| o.touches(&sign, sizes.gap));
        if vp.contains(ScreenPoint::new(x, y)) && free {
            out.push(sign);
        }
    }
    out
}

/// The building whose pin is under a tap; `slack`: a finger's width round it, pixels.
#[must_use]
pub fn tapped(signs: &[Sign], at: ScreenPoint, slack: f32) -> Option<Way> {
    let away = |s: &Sign| (s.at[0] - at.x as f32).hypot(s.at[1] - at.y as f32);
    signs
        .iter()
        .filter_map(|s| match s.marks {
            Marks::Building(way) => Some((away(s), s.half[0], way)),
            Marks::Lot => None,
        })
        .filter(|(away, half, _)| *away <= half + slack)
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(.., way)| way)
}

/// The middle of a ring, by its area.
fn middle(ring: &[[f32; 2]]) -> Option<Point> {
    let first = ring.first()?.map(f64::from);
    let next = ring.iter().cycle().skip(1);
    let (mut x, mut y, mut area) = (0.0, 0.0, 0.0);
    for (a, b) in ring.iter().zip(next) {
        // From the first corner, so big map numbers lose nothing.
        let [ax, ay] = [0, 1].map(|i| f64::from(a[i]) - first[i]);
        let [bx, by] = [0, 1].map(|i| f64::from(b[i]) - first[i]);
        let cross = ax * by - bx * ay;
        x += (ax + bx) * cross;
        y += (ay + by) * cross;
        area += 3.0 * cross;
    }
    (area.abs() > 1e-6).then(|| Point::new(first[0] + x / area, first[1] + y / area))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        campus::Lot,
        streets::{Solid, TileShapes},
        view::{PixelsPerMetre, Tilt},
    };

    const SIZES: Sizes = Sizes {
        pin: 15.0,
        stalk: 8.0,
        tag: 10.0,
        margin: 6.0,
        gap: 2.0,
    };
    const VP: Viewport = Viewport {
        x: 0.0,
        y: 0.0,
        width: 1000.0,
        height: 800.0,
    };

    fn square(x: f32, y: f32, half: f32) -> [[f32; 2]; 4] {
        [
            [x - half, y - half],
            [x + half, y - half],
            [x + half, y + half],
            [x - half, y + half],
        ]
    }

    /// Two buildings 100 m apart, the west one bigger; a lot 60 m south.
    fn campus() -> Campus {
        let mut c = Campus::named(Way(1), "ME", "Mackenzie Building");
        c.add_named(Way(2), "CB", "Canal Building");
        c.add_named(Way(3), "XX", "Never on a tile");
        let solid = |way, x, half| {
            let s = square(x, 0.0, half);
            let roof = [0, 1, 2, 0, 2, 3].map(|i: usize| s[i]).to_vec();
            Solid::new(Some(Way(way)), None, vec![s.to_vec()], roof)
        };
        c.add_sites(&TileShapes {
            solids: vec![solid(2, 100.0, 10.0), solid(1, 0.0, 20.0)],
            ..TileShapes::default()
        });
        for name in [Some("P5"), None] {
            c.lots.push(Lot {
                name: name.map(str::to_owned),
                ring: square(0.0, -60.0, 15.0).to_vec(),
            });
        }
        c
    }

    fn view(scale: f64, tilt: Tilt) -> View {
        let mut v = View::default();
        v.tilt = tilt;
        v.set_scale(PixelsPerMetre(scale));
        v
    }

    fn texts(scale: f64) -> Vec<String> {
        let c = campus();
        let v = view(scale, Tilt::FLAT);
        let signs = place(&c, &v, &VP, &SIZES, |_| 20.0, &[]);
        for (i, a) in signs.iter().enumerate() {
            assert!(!signs[i + 1..].iter().any(|b| a.touches(b, 0.0)));
        }
        signs.iter().map(|s| s.text.to_owned()).collect()
    }

    #[test]
    fn each_known_building_and_named_lot_gets_one() {
        assert_eq!(texts(2.0), ["ME", "CB", "P5"]);
    }

    #[test]
    fn no_room_the_biggest_stays() {
        assert_eq!(texts(0.1), ["ME"]);
    }

    #[test]
    fn a_pin_stands_on_its_roof_and_a_tag_on_the_ground() {
        let c = campus();
        let (flat, raised) = (view(2.0, Tilt::FLAT), view(2.0, Tilt::RAISED));
        let ground = raised.to_screen(Point::default(), &VP);
        let signs = place(&c, &raised, &VP, &SIZES, |_| 20.0, &[]);
        let roof = ground.y as f32 - 3.0 * STOREY_M * (Tilt::RAISED.rise * 2.0) as f32;
        assert!((signs[0].at[1] - (roof - SIZES.stalk)).abs() < 0.01);
        let signs = place(&c, &flat, &VP, &SIZES, |_| 20.0, &[]);
        let lot = flat.to_screen(Point::new(0.0, -60.0), &VP);
        assert!((signs[2].at[1] - lot.y as f32).abs() < 0.01);
    }

    #[test]
    fn a_tap_finds_the_pin_under_it() {
        let c = campus();
        let v = view(2.0, Tilt::RAISED);
        let signs = place(&c, &v, &VP, &SIZES, |_| 20.0, &[]);
        let [x, y] = signs[1].at.map(f64::from);
        let hit = |dx: f64| tapped(&signs, ScreenPoint::new(x + dx, y), 4.0);
        assert_eq!(hit(0.0), Some(Way(2)));
        assert_eq!(hit(18.0), Some(Way(2)));
        assert_eq!(hit(25.0), None);
        // A lot's tag is the ground: a tap there goes to the lot itself.
        let [x, y] = signs[2].at.map(f64::from);
        assert_eq!(tapped(&signs, ScreenPoint::new(x, y), 4.0), None);
    }

    #[test]
    fn a_tag_gives_way_to_the_car_a_pin_does_not() {
        let c = campus();
        let v = view(2.0, Tilt::FLAT);
        let all = place(&c, &v, &VP, &SIZES, |_| 20.0, &[]);
        let busy = [0, 2].map(|i: usize| Clear {
            at: all[i].at,
            half: 20.0,
        });
        let left = place(&c, &v, &VP, &SIZES, |_| 20.0, &busy);
        assert_eq!(left, all[..2]);
    }

    #[test]
    fn far_out_they_fade() {
        assert_eq!(shown(&view(0.2, Tilt::FLAT), 1.0), 0.0);
        assert_eq!(shown(&view(1.0, Tilt::FLAT), 1.0), 1.0);
        let between = shown(&view(0.5, Tilt::FLAT), 1.0);
        assert!((0.01..0.99).contains(&between));
    }
}
