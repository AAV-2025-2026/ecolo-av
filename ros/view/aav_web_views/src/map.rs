//! The MAP view's camera and buttons, and the **plain map**: what is drawn when `aav_web`
//! has no street map (the campus map is `campus.rs`'s, TODO 330). The look (Ben, 5 Dec: "we should identify what way is north on the map";
//! "a 2.5D map ... sort the buildings back to front ... a circle around [the car] that
//! makes the building transparent around the car"). What it looks like is
//! `world_view::map_look`'s (tested there); this draws it.
//!
//! | Part | How |
//! |---|---|
//! | 2D or 2.5D, north or car up | `#map=2d`, `#map-up=car`; the buttons over the view (egui, `world_view::map_marks`). 2.5D north up by default (14 Dec, as the map window) |
//! | the camera | orthographic, straight down (2D) or tilted 50 degrees (2.5D): the same projection as `map_look::Tilt`, the developer window's |
//! | the blocks | the chunks' buildings (`chunks/objects/`), half their height, as one mesh on the map's layer only. The GPU's depth buffer orders them: depth-correct per pixel, so no sorting and none of a painter's order's mistakes (a long building beside a short one, an L round a courtyard) |
//! | Ben's circle | `see_through.wesl`: a block's pixels in front of the car within 40 px of it are dithered away (one in four kept), so the car and its lane always show |
//! | the north arrow, the scale bar | egui over the view's corners; the arrow turns with the car in car up |
//! | the car | a big arrow and a ring, on the map's layer only: findable at 300 m across |
//! | the other virtual cars | a smaller arrow each, in its own colour (the world sim's) |
//!
//! `#car=X,Y,DEG`: a pretend car there while no car is heard (for pictures and checks:
//! the chunks and the buildings load round it, as round a real one).

use bevy::{
    asset::{embedded_asset, RenderAssetUsages},
    camera::{visibility::RenderLayers, ScalingMode},
    light::NotShadowCaster,
    mesh::{Indices, PrimitiveTopology},
    pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin},
    prelude::*,
    render::render_resource::AsBindGroup,
    shader::ShaderRef,
    window::PrimaryWindow,
};
use bevy_egui::{egui, EguiContexts, EguiPrimaryContextPass};
use world_view::{
    map_look::{self, MapLook, Mode},
    map_marks::{self, MarkColours},
};

use crate::{overlay, turned, Model, View, MAP, TURN};

/// The map's height on the screen, metres: flat, and tilted (closer, so the blocks read).
const SPAN_FLAT: f32 = 300.0;
const SPAN_TILTED: f32 = 200.0;
/// The camera's distance from what it looks at, m.
const CAMERA_OFF: f32 = 400.0;
/// Behind the plain map.
pub const PLAIN_BACK: Color = Color::srgb(0.04, 0.04, 0.05);

/// The map's height on the screen for a look, metres.
#[must_use]
pub fn span(look: MapLook) -> f32 {
    match look.mode {
        Mode::TopDown => SPAN_FLAT,
        Mode::Tilted => SPAN_TILTED,
    }
}

/// The blocks' material: Bevy's standard one (unlit, the mesh's colours), then
/// `see_through.wesl`.
pub type BlockMaterial = ExtendedMaterial<StandardMaterial, SeeThrough>;

const SHADER: &str = "embedded://aav_web_views/see_through.wesl";

/// The circle round the car, as `see_through.wesl` reads it: all `vec4` (WebGL2).
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone, Default)]
pub struct SeeThrough {
    /// The car (world, Bevy's axes); w: the radius, physical pixels.
    #[uniform(100)]
    pub car: Vec4,
    /// x: 1 with a car.
    #[uniform(100)]
    pub on: Vec4,
}

impl MaterialExtension for SeeThrough {
    fn fragment_shader() -> ShaderRef {
        SHADER.into()
    }
}

/// The look now, and what is drawn of it.
#[derive(Resource)]
pub struct MapNow {
    pub look: MapLook,
    /// A pretend car from `#car=X,Y,DEG`, while none is heard.
    pretend: Option<[f64; 3]>,
    material: Option<Handle<BlockMaterial>>,
    blocks: Option<Entity>,
    drawn: u64,
    /// Where the camera looked, and the car's way: for the marks.
    pub centre: [f64; 2],
    pub car_yaw: f64,
}

/// The map's own lines: only its camera draws them.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct MapGizmos;

pub struct MapPlugin;

impl Plugin for MapPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "see_through.wesl");
        let pretend = overlay::page_value("car").and_then(|v| {
            let n: Vec<f64> = v.split(',').filter_map(|p| p.parse().ok()).collect();
            (n.len() == 3).then(|| [n[0], n[1], n[2].to_radians()])
        });
        app.add_plugins(MaterialPlugin::<BlockMaterial>::default())
            .init_gizmo_group::<MapGizmos>()
            .insert_resource(MapNow {
                // 2.5D unless the page asks for 2D (`#map=2d`), as the map window opens
                // (Ben's Fresh look, 9-10 Dec: "2.5D with a 2D button").
                look: MapLook::from_page(
                    Some(overlay::page_value("map").as_deref().unwrap_or("2.5d")),
                    overlay::page_value("map-up").as_deref(),
                ),
                pretend,
                material: None,
                blocks: None,
                drawn: 0,
                centre: [0.0, 0.0],
                car_yaw: 0.0,
            })
            .add_systems(Startup, setup)
            .add_systems(PreUpdate, pretend_car)
            .add_systems(Update, (sync_blocks, see_through, car_marker))
            .add_systems(
                EguiPrimaryContextPass,
                marks.run_if(|m: Res<Model>| m.0.campus_map.is_plain()),
            );
    }
}

fn setup(
    mut gizmos: ResMut<GizmoConfigStore>,
    mut materials: ResMut<Assets<BlockMaterial>>,
    mut now: ResMut<MapNow>,
) {
    let (config, _) = gizmos.config_mut::<MapGizmos>();
    config.render_layers = RenderLayers::layer(MAP);
    config.line.width = 3.0;
    // Over the blocks: the car is never lost behind one.
    config.depth_bias = -1.0;
    now.material = Some(materials.add(BlockMaterial {
        base: StandardMaterial {
            base_color: Color::WHITE,
            unlit: true,
            cull_mode: None,
            ..default()
        },
        extension: SeeThrough::default(),
    }));
}

/// `#car=`: the pretend car, as if the feed had said it, while no frame has come.
fn pretend_car(mut model: ResMut<Model>, now: Res<MapNow>, time: Res<Time<Real>>) {
    let Some([x, y, yaw]) = now.pretend else {
        return;
    };
    if model.0.frames == 0 {
        model.0.car = Some((
            views_wire::Pose {
                x,
                y,
                yaw,
                v: 0.0,
                stamp: 0.0,
            },
            time.elapsed_secs_f64(),
        ));
    }
}

/// The map camera for the look: on `at`, the map's `up` up the screen, tilted or not.
pub fn camera(look: MapLook, at: Vec3, car_yaw: f32) -> (Transform, f32) {
    let up = look.up_angle(f64::from(car_yaw)) as f32;
    let tilt = look.tilt() as f32;
    let fwd = Vec3::new(up.cos(), up.sin(), 0.0);
    let way = fwd * tilt.sin() - Vec3::Z * tilt.cos();
    let screen_up = fwd * tilt.cos() + Vec3::Z * tilt.sin();
    (
        turned(Transform::from_translation(at - way * CAMERA_OFF).looking_to(way, screen_up)),
        span(look),
    )
}

/// The map camera's place and span, each frame (`main.rs`'s `follow` gives `at`).
pub fn place(
    now: &mut MapNow,
    at: Vec3,
    car_yaw: f32,
    transform: &mut Transform,
    projection: &mut Projection,
) {
    let (t, span) = camera(now.look, at, car_yaw);
    *transform = t;
    now.centre = [f64::from(at.x), f64::from(at.y)];
    now.car_yaw = f64::from(car_yaw);
    if let Projection::Orthographic(o) = projection {
        let same = matches!(o.scaling_mode,
            ScalingMode::FixedVertical { viewport_height } if viewport_height == span);
        if !same {
            o.scaling_mode = ScalingMode::FixedVertical {
                viewport_height: span,
            };
        }
    }
}

/// The blocks again when new buildings came: one mesh, the map's layer only.
fn sync_blocks(
    mut commands: Commands,
    model: Res<Model>,
    mut now: ResMut<MapNow>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    let model = &model.0;
    if now.drawn == model.changes.buildings {
        return;
    }
    now.drawn = model.changes.buildings;
    let m = map_look::block_mesh(model.buildings.values());
    let mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, m.positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, m.colours)
    .with_inserted_indices(Indices::U32(m.indices));
    let mesh = meshes.add(mesh);
    match now.blocks {
        Some(e) => {
            commands.entity(e).insert(Mesh3d(mesh));
        }
        None => {
            let Some(material) = now.material.clone() else {
                return;
            };
            now.blocks = Some(
                commands
                    .spawn((
                        Mesh3d(mesh),
                        MeshMaterial3d(material),
                        turned(Transform::default()),
                        RenderLayers::layer(MAP),
                        NotShadowCaster,
                    ))
                    .id(),
            );
        }
    }
}

/// Ben's circle: where the car is, and how big, for `see_through.wesl`.
fn see_through(
    model: Res<Model>,
    now: Res<MapNow>,
    time: Res<Time<Real>>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut materials: ResMut<Assets<BlockMaterial>>,
) {
    let Some(handle) = &now.material else {
        return;
    };
    let car = model.0.car_now(time.elapsed_secs_f64());
    let wanted = match car {
        Some(c) => SeeThrough {
            car: (TURN * Vec3::new(c.x as f32, c.y as f32, 0.5))
                .extend(map_look::SEE_THROUGH_PX as f32 * window.scale_factor()),
            on: Vec4::X,
        },
        None => SeeThrough::default(),
    };
    let same = materials
        .get(handle)
        .is_some_and(|m| m.extension.car == wanted.car && m.extension.on == wanted.on);
    if !same {
        if let Some(mut m) = materials.get_mut(handle) {
            m.extension = wanted;
        }
    }
}

/// The car on the map: a big arrow and a ring (the map's layer only), over the blocks; the
/// other virtual cars a smaller arrow each, in their colours.
fn car_marker(
    model: Res<Model>,
    now: Res<MapNow>,
    time: Res<Time<Real>>,
    mut gizmos: Gizmos<MapGizmos>,
) {
    let span = span(now.look);
    // About 14 px long whatever the span.
    let reach = span / 40.0;
    let mut arrow = |x: f32, y: f32, yaw: f32, reach: f32, colour: Color| {
        let (s, c) = yaw.sin_cos();
        let p = |a: f32, b: f32| TURN * Vec3::new(x + a * c - b * s, y + a * s + b * c, 0.3);
        gizmos.linestrip(
            [
                p(reach, 0.0),
                p(-reach * 0.6, reach * 0.6),
                p(-reach * 0.3, 0.0),
                p(-reach * 0.6, -reach * 0.6),
                p(reach, 0.0),
            ],
            colour,
        );
    };
    // The other virtual cars (the digital twin): a smaller arrow each, in its own colour.
    for other in &model.0.others {
        let [r, g, b] = other.colour();
        arrow(
            other.x as f32,
            other.y as f32,
            other.yaw as f32,
            reach * 0.8,
            Color::srgb_u8(r, g, b),
        );
    }
    let Some(car) = model.0.car_now(time.elapsed_secs_f64()) else {
        return;
    };
    let (x, y, yaw) = (car.x as f32, car.y as f32, car.yaw as f32);
    arrow(x, y, yaw, reach, Color::srgb(0.55, 0.75, 1.0));
    gizmos.circle(
        Isometry3d::new(TURN * Vec3::new(x, y, 0.3), TURN),
        reach * 1.4,
        Color::WHITE,
    );
}

/// The north arrow (top right), the scale bar (bottom right) and the buttons (top left,
/// under the view's name) over the MAP view.
fn marks(
    mut contexts: EguiContexts,
    mut now: ResMut<MapNow>,
    cameras: Query<(&Camera, &View)>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let Some((camera, _)) = cameras.iter().find(|(_, v)| matches!(v, View::Map)) else {
        return Ok(());
    };
    let Some(vp) = &camera.viewport else {
        return Ok(());
    };
    let ppp = ctx.pixels_per_point();
    let min = egui::pos2(
        vp.physical_position.x as f32 / ppp,
        vp.physical_position.y as f32 / ppp,
    );
    let size = egui::vec2(
        vp.physical_size.x as f32 / ppp,
        vp.physical_size.y as f32 / ppp,
    );
    let rect = egui::Rect::from_min_size(min, size);
    let px_per_m = f64::from(size.y / span(now.look));
    let tilt = now.look.camera(
        now.centre,
        now.car_yaw,
        px_per_m,
        [f64::from(rect.center().x), f64::from(rect.center().y)],
    );
    let painter = ctx.layer_painter(egui::LayerId::new(
        egui::Order::Background,
        egui::Id::new("map marks"),
    ));
    let painter = painter.with_clip_rect(rect);
    map_marks::compass(
        &painter,
        rect.right_top() + egui::vec2(-34.0, 40.0),
        tilt.north(),
        &MarkColours::DARK,
    );
    let dark = &MarkColours::DARK;
    map_marks::scale(&painter, rect, px_per_m, f64::from(size.x) * 0.3, dark);
    buttons(ctx, min, &mut now, None);
    Ok(())
}

/// The 2D / 2.5D, north up / car up buttons, under the view's name; in the campus map's
/// `colours`, or the plain map's dark ones.
pub fn buttons(
    ctx: &egui::Context,
    corner: egui::Pos2,
    now: &mut MapNow,
    colours: Option<&MarkColours>,
) {
    let mut look = now.look;
    egui::Area::new(egui::Id::new("map look"))
        .fixed_pos(corner + egui::vec2(6.0, 38.0))
        .show(ctx, |ui| {
            // On a backing: the buttons not picked were grey on the map's grey buildings,
            // hard to read (6 Dec).
            let back = colours.map_or(egui::Color32::from_black_alpha(190), |c| c.back);
            if let Some(c) = colours {
                let v = ui.visuals_mut();
                v.selection.bg_fill = c.north;
                v.selection.stroke.color = egui::Color32::WHITE;
                for w in [&mut v.widgets.inactive, &mut v.widgets.noninteractive] {
                    w.fg_stroke.color = c.ink;
                }
                v.widgets.hovered.fg_stroke.color = c.ink;
                v.widgets.hovered.weak_bg_fill = c.edge;
            }
            egui::Frame::new()
                .fill(back)
                .corner_radius(4.0)
                .inner_margin(4.0)
                .show(ui, |ui| {
                    ui.horizontal(|ui| map_marks::look_buttons(ui, &mut look));
                });
        });
    if look != now.look {
        now.look = look;
    }
}
