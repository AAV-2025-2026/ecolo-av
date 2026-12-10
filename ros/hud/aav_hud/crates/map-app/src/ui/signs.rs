//! The campus's signs (map-core's `signs`): the buildings' round pins, the parking lots'
//! tags; and the arrows on one-way roads.

use hud_app::paint::{self, ToColor};
use hud_core::theme::Illustrated;
use map_core::{
    campus::{Campus, Ways},
    geom::Point,
    mesh::along,
    signs::{Marks, Sign, Sizes},
    view::{View, Viewport},
};
use raylib::prelude::*;

use super::{fill_triangle, screen, Painter};

/// A pin's radius without its edge, and the edge, at the reference size.
const PIN: f32 = 14.0;
const EDGE: f32 = 2.5;
/// The letters on a pin and on a tag.
const PIN_WORDS: f32 = 13.5;
pub(super) const TAG_WORDS: f32 = 14.0;
/// From this scale the arrows on one-way roads show (pixels a metre, at 1600 x 900).
const ARROWS_FROM: f64 = 0.55;
/// Their length, least and most, and how far apart they are, at the reference size.
const ARROW_PX: (f32, f32) = (13.0, 30.0);
const ARROWS_APART: f32 = 95.0;

/// The signs' sizes in a window of scale `u`.
pub(super) fn sizes(u: f32) -> Sizes {
    Sizes {
        pin: (PIN + EDGE) * u,
        stalk: (PIN + 7.0) * u,
        tag: 11.5 * u,
        margin: 7.0 * u,
        gap: 2.0 * u,
    }
}

/// Draws the signs, `shown` from 0 (gone) to 1 (solid); the nearest ones last.
pub(super) fn draw(
    p: &mut Painter<impl RaylibDraw>,
    look: &Illustrated,
    signs: &[Sign],
    shown: f32,
) {
    let alpha = (255.0 * shown) as u8;
    if alpha == 0 {
        return;
    }
    let (edge, ink) = (look.sign_ink.alpha(alpha), look.sign_ink.alpha(alpha));
    let (pin, tag) = (look.pin.alpha(alpha), look.sign.alpha(alpha));
    let u = p.u;
    let mut order: Vec<&Sign> = signs.iter().collect();
    order.sort_by(|a, b| a.at[1].total_cmp(&b.at[1]));
    for sign in order {
        let at = Vector2::new(sign.at[0], sign.at[1]);
        match sign.marks {
            Marks::Building(_) => {
                // A short point down to the roof, under the round part.
                let point = [(-5.0, PIN), (0.0, PIN + 9.0), (5.0, PIN)];
                let point = point.map(|(x, y)| at + Vector2::new(x, y) * u);
                fill_triangle(p.d, point, edge);
                p.d.draw_circle_v(at, (PIN + EDGE) * u, edge.rl());
                p.d.draw_circle_v(at, PIN * u, pin.rl());
                let y = at.y - 0.52 * PIN_WORDS * u;
                p.centred(at.x, y, PIN_WORDS, sign.text, ink);
            }
            Marks::Lot => {
                let [w, h] = sign.half;
                let outer = Rectangle::new(at.x - w, at.y - h, 2.0 * w, 2.0 * h);
                let e = 1.5 * u;
                let inner = Rectangle::new(
                    outer.x + e,
                    outer.y + e,
                    outer.width - 2.0 * e,
                    outer.height - 2.0 * e,
                );
                paint::rounded(p.d, outer, 4.0 * u, edge);
                paint::rounded(p.d, inner, 3.0 * u, tag);
                let y = at.y - 0.52 * TAG_WORDS * u;
                p.centred(at.x, y, TAG_WORDS, sign.text, ink);
            }
        }
    }
}

/// White arrows on the one-way roads, pointing the way they are driven.
pub(super) fn one_way_arrows(
    p: &mut Painter<impl RaylibDraw>,
    look: &Illustrated,
    campus: &Campus,
    view: &View,
    vp: &Viewport,
) {
    let Some(lanes) = &campus.lanes else { return };
    let k = view.scale.0;
    if k < ARROWS_FROM * f64::from(p.u) {
        return;
    }
    let apart = (ARROWS_APART * p.u) as f64 / k;
    let mut drawn: Vec<Point> = Vec::new();
    for road in lanes.roads.iter().filter(|r| r.ways == Ways::One) {
        // Inside the road, as long as still reads.
        let on_screen = road.width_m * k as f32 * 0.7;
        let long = on_screen.clamp(ARROW_PX.0 * p.u, ARROW_PX.1 * p.u);
        // A road comes in pieces: none too near the last piece's.
        for (at, way) in along(&road.points, 4.0) {
            let at = Point::new(at[0].into(), at[1].into());
            let way = Point::new(way[0].into(), way[1].into());
            if drawn.iter().any(|d| d.distance(at).0 < apart) {
                continue;
            }
            drawn.push(at);
            // Its own shape whatever the tilt: squashed, it would seem to point aside.
            let way = view.tilt.project(way);
            let way = Vector2::new(way.x as f32, way.y as f32).normalize();
            let side = Vector2::new(-way.y, way.x) * (long * 0.3);
            let middle = screen(view, at, vp);
            let back = middle - way * (long * 0.5);
            let corners = [middle + way * (long * 0.5), back - side, back + side];
            fill_triangle(p.d, corners, look.arrow);
        }
    }
}
