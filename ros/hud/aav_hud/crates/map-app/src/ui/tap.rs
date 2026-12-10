//! Tap to go's card, bottom right of the map: what was tapped, where the car stops, how
//! far it is, GO and CANCEL; and when GO is off, why (map-core's `tap` and `stops`).

use std::time::Instant;

use hud_app::paint::{self, ToColor};
use hud_core::theme::Rgba;
use map_core::{
    geom::Pose,
    state::MapState,
    tap::{self, Hold, Pin},
    view::ScreenPoint,
};
use raylib::prelude::*;

use super::{distance, Layout, Painter};

/// The card at the reference size (1600 x 900).
const CARD_W: f32 = 430.0;
const CARD_H: f32 = 236.0;
/// The street map's credit stays clear under it.
const ABOVE_CREDIT: f32 = 48.0;

/// What a tap on the card hit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Press {
    Go,
    Cancel,
}

/// Where the card's parts are this frame: for drawing, and for taps.
pub struct TapCard {
    card: Rectangle,
    go: Rectangle,
    cancel: Rectangle,
}

impl TapCard {
    pub fn new(layout: &Layout) -> Self {
        let (u, vp) = (layout.u, layout.map);
        let w = (CARD_W * u).min(vp.width as f32 - 28.0 * u);
        let h = CARD_H * u;
        let x = (vp.x + vp.width) as f32 - w - 14.0 * u;
        let y = (vp.y + vp.height) as f32 - h - ABOVE_CREDIT * u;
        let (m, bh) = (18.0 * u, 60.0 * u);
        let by = y + h - bh - 16.0 * u;
        let go_w = (w - 2.0 * m) * 0.6;
        let cancel_x = x + m + go_w + 12.0 * u;
        Self {
            card: Rectangle::new(x, y, w, h),
            go: Rectangle::new(x + m, by, go_w, bh),
            cancel: Rectangle::new(cancel_x, by, x + w - m - cancel_x, bh),
        }
    }

    /// Whether a point is on the card, not on the map.
    pub fn contains(&self, at: ScreenPoint) -> bool {
        self.card.check_collision_point_rec(vector(at))
    }

    /// What a tap at `at` hits.
    pub fn press(&self, at: ScreenPoint) -> Option<Press> {
        let at = vector(at);
        if self.go.check_collision_point_rec(at) {
            Some(Press::Go)
        } else if self.cancel.check_collision_point_rec(at) {
            Some(Press::Cancel)
        } else {
            None
        }
    }
}

fn vector(at: ScreenPoint) -> Vector2 {
    Vector2::new(at.x as f32, at.y as f32)
}

/// Draws the card.
pub(super) fn draw(
    p: &mut Painter<impl RaylibDraw>,
    at: &TapCard,
    pin: &Pin,
    state: &MapState,
    now: Instant,
) {
    let (u, t, r) = (p.u, p.t, at.card);
    let target = &pin.target;
    p.frosted(r, 16.0 * u, t.overlay_strong);
    let m = 18.0 * u;
    let mut x = r.x + m;
    if let Some(code) = &target.code {
        let half = 27.0 * u;
        let middle = Vector2::new(x + half, r.y + m + half);
        let (fill, ink) = t
            .illustrated
            .as_ref()
            .map_or((t.accent, t.accent_ink), |l| (l.pin, l.sign_ink));
        p.d.draw_circle_v(middle, half, fill.rl());
        p.centred(middle.x, middle.y - 11.0 * u, 22.0, code, ink);
        x += 2.0 * half + 14.0 * u;
    }
    let room = r.x + r.width - m - x;
    p.fitted(x, r.y + 18.0 * u, 25.0, room, &target.title, t.text);
    if let Some(stops) = target.stops() {
        p.fitted(x, r.y + 52.0 * u, 17.0, room, &stops, t.caption);
    }
    let (left, wide) = (r.x + m, r.width - 2.0 * m);
    let goal = tap::goal(target, state, now);
    if let Some(car) = state.car_position() {
        let far = distance(car.distance(target.pin()));
        let far = format!("{far} away, in a straight line");
        p.fitted(left, r.y + 86.0 * u, 18.0, wide, &far, t.text);
    }
    let (words, colour) = match &goal {
        Ok(_) => ("Nothing is sent until you press GO".to_owned(), t.dim),
        Err(why) => (why.to_string(), t.warn),
    };
    for (i, line) in lines(p, &words, 16.0, wide).into_iter().enumerate() {
        let y = r.y + (110.0 + 20.0 * i as f32) * u;
        p.fitted(left, y, 16.0, wide, &line, colour);
    }
    buttons(p, at, &goal);
}

fn buttons(p: &mut Painter<impl RaylibDraw>, at: &TapCard, goal: &Result<Pose, Hold>) {
    let (u, t) = (p.u, p.t);
    let corner = t.style.corner(12.0 * u);
    let middle = |r: Rectangle| r.x + r.width / 2.0;
    let ink = if goal.is_ok() {
        paint::rounded(p.d, at.go, corner, t.go_fill);
        t.go_ink
    } else {
        // Off: a faint grey, no edge, unlike a button that works.
        paint::rounded(p.d, at.go, corner, Rgba { a: 36, ..t.dim });
        Rgba { a: 150, ..t.dim }
    };
    p.centred(middle(at.go), at.go.y + 15.0 * u, 30.0, "GO", ink);
    paint::rounded_edge(p.d, at.cancel, corner, 2.0 * u, t.caption);
    let y = at.cancel.y + 20.0 * u;
    p.centred(middle(at.cancel), y, 20.0, "CANCEL", t.text);
}

/// Words over two lines at most, broken at a space.
fn lines(p: &Painter<impl RaylibDraw>, words: &str, size: f32, width: f32) -> Vec<String> {
    let mut lines: Vec<String> = vec![String::new()];
    for word in words.split(' ') {
        let full = lines.len() == 2;
        if let Some(line) = lines.last_mut() {
            let longer = format!("{line}{}{word}", if line.is_empty() { "" } else { " " });
            if full || line.is_empty() || p.width(&longer, size) <= width {
                *line = longer;
                continue;
            }
        }
        lines.push(word.to_owned());
    }
    lines
}
