//! The trajectory line in the WORLD view (TODO 16), the HUD's light look: what to draw is
//! `world_view::line`'s (map-core's rule, tested there); this draws it.
//!
//! | Drawn | How |
//! |---|---|
//! | bold: where the car will drive | thick, **blue** just driving, **orange** controlling for something, grey held or unknown |
//! | faint: the car model's next 2 s | thinner, the same colour, see-through |
//! | the red bar | across the bold line's end, while it controls for something |
//! | the thing in the way | an **orange capsule** on the ground (the MPC's keep-out pill), its name and distance over it |
//! | the panel | top middle: **DRIVING**, road is clear in green; **SLOWING**, person ahead in orange; red when held; grey with no news |
//!
//! The colours are hud-core's `FaceColours::DAY`, the HUD's campus face's: light is the
//! default, night only a later option.

use bevy::{camera::visibility::RenderLayers, prelude::*};
use bevy_egui::{egui, EguiContexts};
use hud_core::theme::{FaceColours, Pill, Rgba};
use map_core::{
    geom::Point,
    trajectory::{Intent, Look},
};
use world_view::line::{self, LineView};

use crate::{overlay, Model, SHARED, TURN};

/// The bold line, the bar and the capsule.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct BoldGizmos;

/// The faint line.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct FaintGizmos;

/// The colours: the HUD's campus face by day.
const FACE: FaceColours = FaceColours::DAY;
/// Half the red bar's length, metres: past both sides of the car (the HUD's).
const BAR_HALF_M: f64 = 2.2;
/// Above the road, metres: over the paint.
const LIFT: f32 = 0.12;

/// The line's gizmo groups: on the world's and the cubes' layer, thick and thin.
pub fn setup(mut store: ResMut<GizmoConfigStore>) {
    let (bold, _) = store.config_mut::<BoldGizmos>();
    bold.render_layers = RenderLayers::layer(SHARED);
    bold.line.width = 9.0;
    let (faint, _) = store.config_mut::<FaintGizmos>();
    faint.render_layers = RenderLayers::layer(SHARED);
    faint.line.width = 5.0;
}

fn colour(c: Rgba) -> Color {
    Color::srgba_u8(c.r, c.g, c.b, c.a)
}

fn ink(c: Rgba) -> egui::Color32 {
    egui::Color32::from_rgba_unmultiplied(c.r, c.g, c.b, c.a)
}

fn at(p: Point, lift: f32) -> Vec3 {
    TURN * Vec3::new(p.x as f32, p.y as f32, lift)
}

/// The line's colour by intent.
fn intent_colour(intent: Intent) -> Rgba {
    match intent {
        Intent::Driving => FACE.line,
        Intent::Reacting => FACE.reacting.fill,
        Intent::Quiet => FACE.quiet.fill,
    }
}

/// The panel's colours by look.
fn panel_colours(look: Look) -> Pill {
    match look {
        Look::Clear => FACE.clear,
        Look::Reacting => FACE.reacting,
        Look::Held => FACE.held,
        Look::Plain => Pill {
            fill: FACE.card,
            ink: FACE.ink,
        },
        Look::Quiet => FACE.quiet,
    }
}

/// Now's line, from the model.
fn now(model: &Model, time: &Time<Real>) -> Option<LineView> {
    line::line(&model.0, time.elapsed_secs_f64())
}

/// The line, the bar and the capsule, each frame; with no news, the plan thin and grey.
pub fn draw(
    model: Res<Model>,
    time: Res<Time<Real>>,
    mut bold: Gizmos<BoldGizmos>,
    mut faint: Gizmos<FaintGizmos>,
) {
    let view = now(&model, &time);
    let Some(line) = view.as_ref().and_then(|v| v.line.as_ref()) else {
        let plan = model.0.plan.iter().map(|p| at(Point::new(p[0], p[1]), 0.1));
        faint.linestrip(plan, colour(FACE.quiet.fill));
        return;
    };
    let c = intent_colour(line.intent);
    faint.linestrip(
        line.faint.iter().map(|p| at(*p, LIFT - 0.02)),
        colour(c.alpha(110)),
    );
    bold.linestrip(line.bold.iter().map(|p| at(*p, LIFT)), colour(c));
    if let Some(bar) = line.bar {
        let end = |side: f64| at(bar.transform(Point::new(0.0, side)), LIFT + 0.02);
        bold.line(end(BAR_HALF_M), end(-BAR_HALF_M), colour(FACE.held.fill));
    }
    if let Some((pill, _)) = view.as_ref().and_then(|v| v.capsule.as_ref()) {
        let orange = colour(FACE.reacting.fill);
        let r = pill.radius as f32;
        for end in [pill.a, pill.b] {
            bold.circle(Isometry3d::new(at(end, LIFT), TURN), r, orange);
        }
        let way = pill.b - pill.a;
        if way.length() > 1e-3 {
            let side = Point::new(-way.y, way.x) * (pill.radius / way.length());
            for s in [side, side * -1.0] {
                bold.line(at(pill.a + s, LIFT), at(pill.b + s, LIFT), orange);
            }
        }
    }
}

/// The panel (top middle) and the capsule's words, over the world view.
pub fn panel(
    mut contexts: EguiContexts,
    model: Res<Model>,
    time: Res<Time<Real>>,
    cameras: Query<(&Camera, &GlobalTransform), With<overlay::WorldCamera>>,
) -> Result {
    let Some(view) = now(&model, &time) else {
        return Ok(());
    };
    let Ok((camera, eye)) = cameras.single() else {
        return Ok(());
    };
    let Some(room) = camera.logical_viewport_rect() else {
        return Ok(());
    };
    let ctx = contexts.ctx_mut()?;
    let pill = panel_colours(view.look);
    // Top middle of the world view (its viewport: logical pixels, egui's points).
    egui::Area::new(egui::Id::new("trajectory panel"))
        .fixed_pos(egui::pos2(room.center().x, room.min.y + 10.0))
        .pivot(egui::Align2::CENTER_TOP)
        .interactable(false)
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(ink(pill.fill))
                .corner_radius(10.0)
                .inner_margin(egui::Margin::symmetric(18, 8))
                .show(ui, |ui| {
                    // Never wrapped: the area's width is last frame's, so a longer
                    // headline would break mid-word ("SLOWIN G").
                    ui.vertical_centered(|ui| {
                        let headline = egui::RichText::new(&view.headline)
                            .size(22.0)
                            .strong()
                            .color(ink(pill.ink));
                        ui.add(egui::Label::new(headline).extend());
                        let why = egui::RichText::new(&view.why)
                            .size(15.0)
                            .color(ink(pill.ink));
                        ui.add(egui::Label::new(why).extend());
                    });
                });
        });
    let Some((capsule, words)) = view.capsule.as_ref() else {
        return Ok(());
    };
    let middle = (capsule.a + capsule.b) * 0.5;
    let over = at(middle, 2.2);
    let Ok(spot) = camera.world_to_viewport(eye, over) else {
        return Ok(());
    };
    egui::Area::new(egui::Id::new("trajectory thing"))
        .fixed_pos(egui::pos2(spot.x, spot.y))
        .pivot(egui::Align2::CENTER_BOTTOM)
        .interactable(false)
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(ink(FACE.card))
                .stroke(egui::Stroke::new(3.0, ink(FACE.reacting.fill)))
                .corner_radius(8.0)
                .inner_margin(egui::Margin::symmetric(10, 4))
                .show(ui, |ui| {
                    let words = egui::RichText::new(words).size(16.0).color(ink(FACE.ink));
                    ui.add(egui::Label::new(words).extend());
                });
        });
    Ok(())
}
