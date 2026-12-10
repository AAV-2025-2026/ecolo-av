//! The ground as a bright campus map, close up or far out: what the map window and the
//! HUD's campus face both draw (Ben, 10 Dec: one renderer, not two).
//!
//! | Part | What it does |
//! |---|---|
//! | [`streets`] | reads the street map on its own thread, hands out the tiles in view; the flat map |
//! | [`card`] | the illustrated tiles on the graphics card: roads, buildings as solids, trees |
//! | here | the grass, the car's red arrow, lines, and map metres to the window |

pub mod card;
pub mod streets;

use std::path::{Path, PathBuf};

use hud_core::theme::{Illustrated, Rgba};
use map_core::{
    car::CarShape,
    geom::{Point, Pose},
    stroke::{stroke, Pen},
    view::{ScreenPoint, View, Viewport},
};
use raylib::prelude::*;

use crate::paint::ToColor;

/// What the street map's data needs said wherever it's shown (ODbL), and where the tiles
/// were made.
pub const STREET_CREDIT: &str = "© OpenStreetMap contributors · Protomaps";

/// A data file (the street map, the places): the option, or the settings' own. A
/// relative path is looked for in the folder the window started in, then in the pixi
/// project's.
pub fn data_file(option: Option<&Path>, configured: &str) -> PathBuf {
    let file = option.map_or_else(|| PathBuf::from(configured), Path::to_path_buf);
    if file.is_absolute() || file.exists() {
        return file;
    }
    std::env::var_os("PIXI_PROJECT_ROOT")
        .map(|root| PathBuf::from(root).join(&file))
        .filter(|p| p.exists())
        .unwrap_or(file)
}

/// From here on, drawing is in map metres, x east and y north: for shapes whose triangles
/// may wind either way.
pub fn on_the_ground(d: &mut impl RaylibDraw, view: &View, vp: &Viewport) {
    let _ = &d;
    multiply(view.axes(vp), 1.0);
}

/// The same with y south, as a page: for raylib's own shapes and pictures, which must
/// not be mirrored.
pub fn on_the_page(d: &mut impl RaylibDraw, view: &View, vp: &Viewport) {
    let _ = &d;
    multiply(view.axes(vp), -1.0);
}

/// Puts a view's axes on raylib's matrix stack. Between a push and its pop.
fn multiply([east, north, _, zero]: [ScreenPoint; 4], up: f64) {
    let (e, n, z) = (
        [east.x as f32, east.y as f32],
        [(north.x * up) as f32, (north.y * up) as f32],
        [zero.x as f32, zero.y as f32],
    );
    let by_columns: [f32; 16] = [
        e[0], e[1], 0.0, 0.0, // x
        n[0], n[1], 0.0, 0.0, // y
        0.0, 0.0, 1.0, 0.0, // z
        z[0], z[1], 0.0, 1.0, // the move
    ];
    // SAFETY: rlgl reads 16 floats from the pointer, which an array of 16 has; on the
    // main thread, inside a frame (the callers hold the drawing handle).
    unsafe { raylib::ffi::rlMultMatrixf(by_columns.as_ptr()) };
}

/// The illustrated map's ground: grass, a little deeper towards the corners.
pub fn grass(d: &mut impl RaylibDraw, look: &Illustrated, vp: &Viewport) {
    let all = Rectangle::new(vp.x as f32, vp.y as f32, vp.width as f32, vp.height as f32);
    d.draw_rectangle_rec(all, look.grass_far.rl());
    let c = vp.centre();
    let reach = vp.width.max(vp.height) as f32 * 0.9;
    let far = look.grass_far.alpha(0).rl();
    d.draw_circle_gradient(c.x as i32, c.y as i32, reach, look.grass.rl(), far);
}

/// The car: the red arrow with a dark outline, over everything, pointing the way it is
/// heading on the ground. Grey when its position is old. `u`: the window's scale.
pub fn car_arrow(
    d: &mut impl RaylibDraw,
    look: &Illustrated,
    (view, vp): (&View, &Viewport),
    shape: &CarShape,
    pose: Pose,
    fresh: bool,
    u: f32,
) {
    let body = if fresh { look.car } else { look.driven };
    let centre = screen(view, shape.centre(pose), vp);
    let way = view
        .tilt
        .project(Point::new(pose.yaw.cos(), pose.yaw.sin()));
    let way = Vector2::new(way.x as f32, way.y as f32).normalize();
    let side = Vector2::new(-way.y, way.x);
    // Bigger close in, and never smaller than the car itself.
    let k = view.scale.0 as f32;
    let z = (0.85 + 0.2 * k).clamp(1.15, 1.75) * u;
    let z = z.max(shape.length as f32 * k / 30.0);
    let at = |x: f32, y: f32| centre + way * (x * z) + side * (y * z);
    let (tip, right, notch, left) = (
        at(18.0, 0.0),
        at(-12.0, 12.0),
        at(-6.0, 0.0),
        at(-12.0, -12.0),
    );
    fill_triangle(d, [tip, left, notch], body);
    fill_triangle(d, [tip, notch, right], body);
    // Round and round once more, so the join at the tip is as clean as the others.
    path_line(
        d,
        &[tip, right, notch, left, tip, right],
        2.2 * z,
        look.car_edge,
    );
}

/// A path on the screen, `px` wide, with round bends and ends (map-core's `stroke`).
pub fn path_line(d: &mut impl RaylibDraw, points: &[Vector2], px: f32, colour: Rgba) {
    // `stroke` thinks y goes up; the screen's goes down.
    let points: Vec<[f32; 2]> = points.iter().map(|p| [p.x, -p.y]).collect();
    d.rl_draw(DrawMode::Triangles, |v| {
        v.color4ub(colour.rl());
        stroke(&points, Pen::new(px, 1.0), |p| v.vertex2f(p[0], -p[1]));
    });
}

/// A place on the map as a point of the window.
pub fn screen(view: &View, p: Point, vp: &Viewport) -> Vector2 {
    let s = view.to_screen(p, vp);
    Vector2::new(s.x as f32, s.y as f32)
}

/// raylib fills a triangle only when its corners go one way round; draw both ways.
pub fn fill_triangle(d: &mut impl RaylibDraw, [a, b, c]: [Vector2; 3], colour: Rgba) {
    let colour = colour.rl();
    d.draw_triangle(a, b, c, colour);
    d.draw_triangle(a, c, b, colour);
}
