//! The campus's signs (map-core's `signs`): the buildings' round pins, the parking lots'
//! tags; and the arrows on one-way roads.

use hud_app::paint::{self, ToColor};
use hud_core::theme::Illustrated;
use map_core::{
    campus::Campus,
    signs::{self, Marks, Sign, Sizes},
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

/// Arrows on the one-way roads, pointing the way they are driven.
pub(super) fn one_way_arrows(
    p: &mut Painter<impl RaylibDraw>,
    look: &Illustrated,
    campus: &Campus,
    view: &View,
    vp: &Viewport,
) {
    for arrow in signs::way_arrows(campus, view, p.u) {
        let corners = arrow.map(|at| screen(view, at, vp));
        fill_triangle(p.d, corners, look.way_arrow);
    }
}
