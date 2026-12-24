//! The marks every map view draws over itself, in egui (the browser's MAP view and the
//! developer window's map alike): the north arrow, the scale bar, the 2D / 2.5D and
//! north-up / car-up buttons, and Ben's painter's blocks for a view with no depth buffer.
//! What they show is [`crate::map_look`]'s (tested there).

use egui::{epaint, Align2, Color32, FontId, Painter, Pos2, Shape, Stroke, Ui};

use crate::map_look::{self, Building, MapLook, Mode, Tilt, Up};

/// The north arrow's radius, points.
const COMPASS_R: f32 = 18.0;

/// What the marks are drawn in: dark over a dark map, a light map's own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MarkColours {
    /// Behind a mark.
    pub back: Color32,
    /// Round the compass.
    pub edge: Color32,
    /// The words and the bar.
    pub ink: Color32,
    /// The needle's north half, and its south half.
    pub north: Color32,
    pub south: Color32,
}

impl MarkColours {
    /// Over a dark map.
    pub const DARK: Self = Self {
        back: Color32::from_black_alpha(140),
        edge: Color32::from_rgba_premultiplied(200, 200, 200, 200),
        ink: Color32::WHITE,
        north: Color32::from_rgb(230, 50, 45),
        south: Color32::from_gray(225),
    };
}

/// The north arrow: a disc, a needle pointing to the map's north (red half north) and an
/// "N" past its tip. `north`: the unit direction of north on the screen (y down).
pub fn compass(painter: &Painter, centre: Pos2, north: [f64; 2], colours: &MarkColours) {
    let n = egui::vec2(north[0] as f32, north[1] as f32);
    let side = egui::vec2(-n.y, n.x);
    painter.circle(
        centre,
        COMPASS_R,
        colours.back,
        Stroke::new(1.5, colours.edge),
    );
    let tip = centre + n * (COMPASS_R - 3.0);
    let tail = centre - n * (COMPASS_R - 3.0);
    let w = 5.0;
    painter.add(Shape::convex_polygon(
        vec![tip, centre + side * w, centre - side * w],
        colours.north,
        Stroke::NONE,
    ));
    painter.add(Shape::convex_polygon(
        vec![tail, centre - side * w, centre + side * w],
        colours.south,
        Stroke::NONE,
    ));
    painter.text(
        centre + n * (COMPASS_R + 9.0),
        Align2::CENTER_CENTER,
        "N",
        FontId::proportional(15.0),
        colours.ink,
    );
}

/// A scale bar along the bottom right of `rect`, at most `most` points long, for
/// `px_per_m` points a metre across the screen.
pub fn scale(painter: &Painter, rect: egui::Rect, px_per_m: f64, most: f64, colours: &MarkColours) {
    let Some((metres, px)) = map_look::scale_bar(px_per_m, most) else {
        return;
    };
    let right = rect.right_bottom() + egui::vec2(-12.0, -12.0);
    let left = right - egui::vec2(px as f32, 0.0);
    let back = egui::Rect::from_min_max(left - egui::vec2(6.0, 24.0), right + egui::vec2(6.0, 6.0));
    painter.rect_filled(back, 3.0, colours.back);
    let stroke = Stroke::new(2.0, colours.ink);
    painter.line_segment([left, right], stroke);
    for end in [left, right] {
        painter.line_segment([end - egui::vec2(0.0, 5.0), end], stroke);
    }
    painter.text(
        egui::pos2((left.x + right.x) / 2.0, right.y - 6.0),
        Align2::CENTER_BOTTOM,
        map_look::length_words(metres),
        FontId::proportional(13.0),
        colours.ink,
    );
}

/// The look's buttons: 2D or 2.5D, north up or car up. True if a person changed it.
pub fn look_buttons(ui: &mut Ui, look: &mut MapLook) -> bool {
    let before = *look;
    ui.selectable_value(&mut look.mode, Mode::TopDown, "2D");
    ui.selectable_value(&mut look.mode, Mode::Tilted, "2.5D");
    ui.separator();
    ui.selectable_value(&mut look.up, Up::North, "North up");
    ui.selectable_value(&mut look.up, Up::Car, "Car up");
    *look != before
}

/// An sRGB colour (0-1) as egui's, `alpha` 0-255.
fn colour(rgb: [f64; 3], alpha: u8) -> Color32 {
    let [r, g, b] = rgb.map(|c| (c.clamp(0.0, 1.0) * 255.0) as u8);
    Color32::from_rgba_unmultiplied(r, g, b, alpha)
}

/// The blocks by Ben's painter's order (no depth buffer here): each building by its
/// nearest base point, far first; in each, its near walls then its roof. A block in
/// front of the car that covers its circle ([`map_look::hides_car`]) is drawn faint, so
/// the car and its lane show through.
pub fn paint_blocks(
    painter: &Painter,
    buildings: &[&Building],
    tilt: &Tilt,
    car: Option<[f64; 2]>,
) {
    let pos = |p: [f64; 2]| Pos2::new(p[0] as f32, p[1] as f32);
    for i in map_look::back_to_front(buildings, tilt) {
        let b = buildings[i];
        let ghost = car.is_some_and(|c| map_look::hides_car(b, tilt, c, map_look::SEE_THROUGH_PX));
        let (fill, edge) = if ghost { (60, 120) } else { (255, 255) };
        for face in map_look::faces(b, tilt) {
            let points: Vec<Pos2> = face.points.iter().map(|p| pos(*p)).collect();
            let rgb = map_look::shade(face.light);
            match &face.roof {
                Some(tris) => {
                    let mut mesh = epaint::Mesh::default();
                    let c = colour(rgb, fill);
                    for p in &points {
                        mesh.colored_vertex(*p, c);
                    }
                    for t in tris {
                        mesh.add_triangle(t[0] as u32, t[1] as u32, t[2] as u32);
                    }
                    painter.add(Shape::mesh(mesh));
                    let mut ring = points.clone();
                    ring.push(points[0]);
                    painter.add(Shape::line(
                        ring,
                        Stroke::new(1.0, colour(shade_edge(rgb), edge)),
                    ));
                }
                None => {
                    painter.add(Shape::convex_polygon(
                        points,
                        colour(rgb, fill),
                        Stroke::new(0.5, colour(shade_edge(rgb), edge)),
                    ));
                }
            }
        }
    }
}

/// A face's outline: a little darker than it.
fn shade_edge(rgb: [f64; 3]) -> [f64; 3] {
    rgb.map(|c| c * 0.7)
}
