//! The MAP view as the dash's bright campus map (TODO 330): `world_view::campus_map` says
//! what to fetch and makes the triangles with the dash's own code and colours (tested
//! there); this puts them on the graphics card and writes the words over them.
//!
//! | Part | How |
//! |---|---|
//! | the ground, the roads, the buildings, the trees | one mesh a [`Kind`] a tile, all on the map camera's own layer ([`CAMPUS`]); `campus.wesl` pushes the corners, as the dash's `card.rs` does |
//! | Ben's circle | `campus.wesl`: a building's pixels in front of the car within 40 px of it dithered away |
//! | the route | the HUD's campus face's line: blue, a white edge, white arrows; faint through the buildings over it |
//! | the cars | the dash's arrow: red (grey once its position is a second old); the other virtual cars in their colours |
//! | the pins (ME), the lots' tags (P5), the street names, the compass, the scale, the buttons, the credit | egui, where map-core puts them |
//!
//! Without a street map on that computer the plain map (`map.rs`) is drawn, and the status
//! line says why.

use std::collections::BTreeMap;

use bevy::{
    asset::{embedded_asset, RenderAssetUsages},
    camera::visibility::{NoFrustumCulling, RenderLayers},
    light::NotShadowCaster,
    mesh::{
        MeshVertexAttribute, MeshVertexBufferLayoutRef, PrimitiveTopology, VertexAttributeValues,
        VertexFormat,
    },
    pbr::{MaterialPipeline, MaterialPipelineKey},
    prelude::*,
    render::render_resource::{
        AsBindGroup, CompareFunction, RenderPipelineDescriptor, SpecializedMeshPipelineError,
    },
    shader::ShaderRef,
    window::PrimaryWindow,
};
use bevy_egui::{
    egui::{self, epaint},
    EguiContexts, EguiPrimaryContextPass,
};
use hud_core::theme::{Illustrated, Rgba};
use map_core::{
    geom::Point,
    labels::{self, Clear, Rules},
    mesh::{Batch, TREE_CORNERS, TREE_SHADOW_CORNERS},
    signs::{self, Marks, Sign, Sizes},
    view::{ScreenPoint, View as Ground, Viewport as Room},
};
use world_view::{
    campus_map::{self, Piece},
    map_look,
    map_marks::{self, MarkColours},
};

use crate::{
    map::{self, MapNow},
    turned, Model, View, CAMPUS, MAP, SHARED, TURN,
};

const SHADER: &str = "embedded://aav_web_views/campus.wesl";
/// What the street map's data needs said wherever it's shown (ODbL), and who made the
/// tiles: the dash's words.
const CREDIT: &str = "© OpenStreetMap contributors · Protomaps";

const PUSH: MeshVertexAttribute =
    MeshVertexAttribute::new("CampusPush", 0x4161_7600_0001, VertexFormat::Float32x3);
const EXTRA: MeshVertexAttribute =
    MeshVertexAttribute::new("CampusExtra", 0x4161_7600_0002, VertexFormat::Float32x2);
const COLOUR: MeshVertexAttribute =
    MeshVertexAttribute::new("CampusColour", 0x4161_7600_0003, VertexFormat::Unorm8x4);

/// How the shader reads a batch (`campus.wesl`'s numbers).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shape {
    Flat = 0,
    Ribbon = 1,
    Solid = 2,
    Ink = 3,
    Tree = 4,
    Arrow = 5,
}

/// What is drawn, the farthest first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum Kind {
    Grass,
    Areas,
    /// The campus's lots and fields, over every tile's ground.
    CampusAreas,
    Thin,
    CampusThin,
    RoadEdges,
    Roads,
    WayArrows,
    Shadows,
    TreeShadows,
    RouteEdge,
    Route,
    Solids,
    Ink,
    Trees,
    RouteFaint,
    RouteArrows,
    Others,
    Car,
}

impl Kind {
    const ALL: [Self; 19] = [
        Self::Grass,
        Self::Areas,
        Self::CampusAreas,
        Self::Thin,
        Self::CampusThin,
        Self::RoadEdges,
        Self::Roads,
        Self::WayArrows,
        Self::Shadows,
        Self::TreeShadows,
        Self::RouteEdge,
        Self::Route,
        Self::Solids,
        Self::Ink,
        Self::Trees,
        Self::RouteFaint,
        Self::RouteArrows,
        Self::Others,
        Self::Car,
    ];

    fn shape(self) -> Shape {
        match self {
            Self::Thin | Self::CampusThin | Self::RoadEdges | Self::Roads => Shape::Ribbon,
            Self::Solids => Shape::Solid,
            Self::Ink => Shape::Ink,
            Self::Trees => Shape::Tree,
            Self::Others | Self::Car => Shape::Arrow,
            _ => Shape::Flat,
        }
    }

    /// Whether the buildings' real depth orders it: the rest lie flat, each kind at a
    /// depth of its own.
    fn stands(self) -> bool {
        matches!(self, Self::Solids | Self::Ink | Self::Trees)
    }

    /// Its depth, 0 far to 1 near: under the buildings (0.2 and up in `campus.wesl`) or
    /// over them.
    fn depth(self) -> f32 {
        let step = 0.01 * (self as u8 + 1) as f32;
        if self > Self::Trees {
            0.8 + step
        } else {
            step
        }
    }

    /// Two shadows never darken the same ground twice.
    fn is_shadow(self) -> bool {
        matches!(self, Self::Shadows | Self::TreeShadows)
    }
}

/// The map's material: every uniform a `vec4` (WebGL2).
#[derive(Asset, AsBindGroup, TypePath, Debug, Clone, PartialEq)]
#[bind_group_data(PaintKey)]
pub struct CampusPaint {
    #[uniform(0)]
    scale: Vec4,
    #[uniform(0)]
    tint: Vec4,
    #[uniform(0)]
    glass: Vec4,
    #[uniform(0)]
    what: Vec4,
    #[uniform(0)]
    car: Vec4,
    kind: Kind,
}

/// What of it changes the pipeline.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PaintKey {
    shadow: bool,
}

impl From<&CampusPaint> for PaintKey {
    fn from(paint: &CampusPaint) -> Self {
        Self {
            shadow: paint.kind.is_shadow(),
        }
    }
}

impl CampusPaint {
    fn new(kind: Kind) -> Self {
        Self {
            scale: Vec4::ONE,
            tint: Vec4::ZERO,
            glass: Vec4::ZERO,
            what: Vec4::ZERO,
            car: Vec4::ZERO,
            kind,
        }
    }
}

impl Material for CampusPaint {
    fn vertex_shader() -> ShaderRef {
        SHADER.into()
    }

    fn fragment_shader() -> ShaderRef {
        SHADER.into()
    }

    fn alpha_mode(&self) -> AlphaMode {
        if self.kind.stands() {
            AlphaMode::Opaque
        } else {
            AlphaMode::Blend
        }
    }

    /// The flat layers one after the other, whatever tile they are of: the map is far
    /// smaller than this step.
    fn depth_bias(&self) -> f32 {
        100_000.0 * (self.kind as u8) as f32
    }

    fn enable_prepass() -> bool {
        false
    }

    fn enable_shadows() -> bool {
        false
    }

    fn specialize(
        _pipeline: &MaterialPipeline,
        descriptor: &mut RenderPipelineDescriptor,
        layout: &MeshVertexBufferLayoutRef,
        key: MaterialPipelineKey<Self>,
    ) -> Result<(), SpecializedMeshPipelineError> {
        descriptor.vertex.buffers = vec![layout.0.get_layout(&[
            Mesh::ATTRIBUTE_POSITION.at_shader_location(0),
            PUSH.at_shader_location(1),
            EXTRA.at_shader_location(2),
            COLOUR.at_shader_location(3),
        ])?];
        descriptor.primitive.cull_mode = None;
        if let Some(depth) = &mut descriptor.depth_stencil {
            depth.depth_write_enabled = Some(true);
            depth.depth_compare = Some(if key.bind_group_data.shadow {
                CompareFunction::Greater
            } else {
                CompareFunction::GreaterEqual
            });
        }
        Ok(())
    }
}

/// A batch as a mesh; `None` when it has nothing.
fn mesh(batch: Batch) -> Option<Mesh> {
    (!batch.is_empty()).then(|| {
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, batch.at)
        .with_inserted_attribute(PUSH, batch.push)
        .with_inserted_attribute(EXTRA, batch.extra)
        .with_inserted_attribute(COLOUR, VertexAttributeValues::Unorm8x4(batch.colour))
    })
}

/// Each tree's number, 0 to 1, on its `corners` (`extra`), and on its shadow's: the first
/// few of the shuffled trees are an even thinning, so the shader leaves out those past the
/// share that shows.
fn number(trees: &mut Batch, corners: usize) {
    let count = (trees.at.len() / corners).max(1) as f32;
    for (i, extra) in trees.extra.iter_mut().enumerate() {
        extra[0] = ((i / corners) as f32 + 0.5) / count;
    }
}

/// Under every corner's number, a building's shadow's too.
const NONE: f32 = -2.0;

/// How much of a kind shows at `k` pixels a metre (the shader's `what.z`): the trees and
/// their shadows thin out, and far out no shadow shows at all.
fn share(kind: Kind, k: f32) -> f32 {
    match kind {
        Kind::Shadows | Kind::TreeShadows if k < campus_map::INK_FROM => NONE,
        Kind::Trees | Kind::TreeShadows => campus_map::trees_shown(k),
        _ => 1.0,
    }
}

fn colour(c: Rgba) -> Vec4 {
    Vec4::new(
        f32::from(c.r),
        f32::from(c.g),
        f32::from(c.b),
        f32::from(c.a),
    ) / 255.0
}

fn ink(c: Rgba) -> egui::Color32 {
    egui::Color32::from_rgba_unmultiplied(c.r, c.g, c.b, c.a)
}

/// What is on the card.
#[derive(Resource)]
struct Drawn {
    materials: BTreeMap<Kind, Handle<CampusPaint>>,
    /// Every tile hangs from it: the heights' scale, turned into Bevy's axes.
    root: Entity,
    grass: Entity,
    pieces: BTreeMap<Piece, Vec<Entity>>,
    route: Vec<Entity>,
    /// What it and the one-way roads' arrows were drawn for.
    route_for: Option<RouteFor>,
    /// Each car's arrow, by name (`""`: the car followed), and the colour it has.
    cars: BTreeMap<String, (Entity, Rgba)>,
}

/// The route is cut again when one of these changes.
#[derive(Debug, Clone, Copy, PartialEq)]
struct RouteFor {
    plan: u64,
    /// The scale, thousandths of a pixel a metre.
    k: i32,
    /// The tilted view's heading, in 3 degree steps: what a building covers.
    heading: Option<i32>,
    /// More tiles, more buildings to hide behind; and the campus, its one-way roads.
    pieces: usize,
}

/// This frame's view of the ground, in the window's points.
#[derive(Clone, Copy)]
struct Frame {
    ground: Ground,
    room: Room,
    /// The window's scale: 1 at 1600 x 900, never so small that a word can't be read.
    u: f32,
    /// Points a metre.
    k: f32,
}

impl Frame {
    fn new(now: &MapNow, camera: &Camera, per_point: f32) -> Option<Self> {
        let vp = camera.viewport.as_ref()?;
        let points = |v: UVec2| v.as_dvec2() / f64::from(per_point);
        let (at, size) = (points(vp.physical_position), points(vp.physical_size));
        let room = Room {
            x: at.x,
            y: at.y,
            width: size.x,
            height: size.y,
        };
        let k = size.y / f64::from(map::span(now.look));
        (k > 0.0).then(|| Self {
            ground: campus_map::view(now.look, now.centre, now.car_yaw, k),
            room,
            u: (size.x / 1600.0).min(size.y / 900.0).clamp(0.7, 1.2) as f32,
            k: k as f32,
        })
    }
}

pub struct CampusPlugin;

impl Plugin for CampusPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "campus.wesl");
        app.add_plugins(MaterialPlugin::<CampusPaint>::default())
            .add_systems(Startup, setup)
            .add_systems(
                Update,
                (
                    which_map,
                    (pieces, paints, route, cars)
                        .run_if(|m: Res<Model>| !m.0.campus_map.is_plain()),
                )
                    .chain()
                    .after(crate::follow),
            )
            .add_systems(
                EguiPrimaryContextPass,
                words.run_if(|m: Res<Model>| !m.0.campus_map.is_plain()),
            );
    }
}

/// On the map camera's own layer, always drawn: a tile is never far off it.
fn on_the_map() -> impl Bundle {
    (
        RenderLayers::layer(CAMPUS),
        NotShadowCaster,
        NoFrustumCulling,
    )
}

fn setup(
    mut commands: Commands,
    model: Res<Model>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut paints: ResMut<Assets<CampusPaint>>,
) {
    let materials: BTreeMap<Kind, Handle<CampusPaint>> = Kind::ALL
        .into_iter()
        .map(|kind| (kind, paints.add(CampusPaint::new(kind))))
        .collect();
    let root = commands
        .spawn((turned(Transform::default()), Visibility::default()))
        .id();
    // The grass: a disc a metre wide, a little deeper towards its rim.
    let look = model.0.campus_map.look();
    let mut disc = Batch::default();
    let around = |i: u32| {
        let (s, c) = (std::f32::consts::TAU * i as f32 / 48.0).sin_cos();
        [c, s, 0.0]
    };
    for i in 0..48 {
        for (at, c) in [
            ([0.0; 3], look.grass),
            (around(i), look.grass_far),
            (around(i + 1), look.grass_far),
        ] {
            disc.at.push(at);
            disc.push.push([0.0; 3]);
            disc.extra.push([-1.0; 2]);
            disc.colour.push([c.r, c.g, c.b, 255]);
        }
    }
    let grass = commands
        .spawn((
            mesh(disc)
                .map(|m| Mesh3d(meshes.add(m)))
                .unwrap_or_default(),
            MeshMaterial3d(materials[&Kind::Grass].clone()),
            Transform::default(),
            on_the_map(),
        ))
        .id();
    commands.insert_resource(Drawn {
        materials,
        root,
        grass,
        pieces: BTreeMap::new(),
        route: Vec::new(),
        route_for: None,
        cars: BTreeMap::new(),
    });
}

/// The map camera sees this map's layer, or the plain map's two.
fn which_map(
    model: Res<Model>,
    mut cameras: Query<(&View, &mut Camera, &mut RenderLayers)>,
    mut was_plain: Local<Option<bool>>,
) {
    let plain = model.0.campus_map.is_plain();
    if *was_plain == Some(plain) {
        return;
    }
    *was_plain = Some(plain);
    for (view, mut camera, mut layers) in &mut cameras {
        if !matches!(view, View::Map) {
            continue;
        }
        let far = model.0.campus_map.look().grass_far;
        let (seen, back) = if plain {
            (RenderLayers::from_layers(&[MAP, SHARED]), map::PLAIN_BACK)
        } else {
            (
                RenderLayers::layer(CAMPUS),
                Color::srgb_u8(far.r, far.g, far.b),
            )
        };
        *layers = seen;
        camera.clear_color = ClearColorConfig::Custom(back);
    }
}

/// The map camera and its window's scale.
type TheMap<'w, 's> = (
    Single<'w, 's, &'static Window, With<PrimaryWindow>>,
    Query<'w, 's, (&'static Camera, &'static View)>,
);

/// This frame's view, from the map camera's viewport.
fn frame_of(now: &MapNow, window: &Window, cameras: &Query<(&Camera, &View)>) -> Option<Frame> {
    let (camera, _) = cameras.iter().find(|(_, v)| matches!(v, View::Map))?;
    Frame::new(now, camera, window.scale_factor())
}

/// The tiles that came go on the card, those let go leave it; the model hears what ground
/// shows.
fn pieces(
    mut commands: Commands,
    mut model: ResMut<Model>,
    now: Res<MapNow>,
    the_map: TheMap,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    let map = &mut model.0.campus_map;
    if let Some(f) = frame_of(&now, &the_map.0, &the_map.1) {
        map.look_at(f.ground.visible(&f.room));
    }
    for piece in map.take_gone() {
        for e in drawn.pieces.remove(&piece).unwrap_or_default() {
            commands.entity(e).despawn();
        }
    }
    for (piece, mut shapes) in map.take_new() {
        number(&mut shapes.trees, TREE_CORNERS);
        number(&mut shapes.tree_shadows, TREE_SHADOW_CORNERS);
        let campus = piece == Piece::Campus;
        let over = |tile, own| if campus { own } else { tile };
        let batches = [
            (over(Kind::Areas, Kind::CampusAreas), shapes.areas),
            (over(Kind::Thin, Kind::CampusThin), shapes.thin),
            (Kind::RoadEdges, shapes.roads.clone()),
            (Kind::Roads, shapes.roads),
            (Kind::Shadows, shapes.shadows),
            (Kind::TreeShadows, shapes.tree_shadows),
            (Kind::Solids, shapes.solids),
            (Kind::Ink, shapes.ink),
            (Kind::Trees, shapes.trees),
        ];
        let mut entities = Vec::new();
        for (kind, batch) in batches {
            let Some(m) = mesh(batch) else {
                continue;
            };
            let e = commands.spawn((
                Mesh3d(meshes.add(m)),
                MeshMaterial3d(drawn.materials[&kind].clone()),
                Transform::default(),
                on_the_map(),
                ChildOf(drawn.root),
            ));
            entities.push(e.id());
        }
        drawn.pieces.insert(piece, entities);
    }
}

/// Each kind's material for this view: the scale, the circle round the car, the colours;
/// and how tall a metre stands.
#[allow(clippy::too_many_arguments)]
fn paints(
    model: Res<Model>,
    now: Res<MapNow>,
    time: Res<Time<Real>>,
    the_map: TheMap,
    drawn: Res<Drawn>,
    mut paints: ResMut<Assets<CampusPaint>>,
    mut placed: Query<&mut Transform>,
) {
    let Some(f) = frame_of(&now, &the_map.0, &the_map.1) else {
        return;
    };
    let per_point = the_map.0.scale_factor();
    let look = *model.0.campus_map.look();
    let car = model.0.car_now(time.elapsed_secs_f64()).map(|c| {
        (TURN * Vec3::new(c.x as f32, c.y as f32, 0.5))
            .extend(map_look::SEE_THROUGH_PX as f32 * per_point)
    });
    for (&kind, handle) in &drawn.materials {
        let px = f.u * per_point;
        let grow = match kind {
            Kind::RoadEdges => 1.4 * px,
            // Far out an outline would only be noise.
            Kind::Ink if f.k < campus_map::INK_FROM => 0.0,
            Kind::Ink => (0.25 * f.k).clamp(0.45, 0.9) * px,
            Kind::Car => campus_map::arrow_size(f.k, px),
            Kind::Others => campus_map::arrow_size(f.k, px) * 0.8,
            _ => 0.0,
        };
        let mut wanted = CampusPaint::new(kind);
        wanted.scale = Vec4::new(f.k * per_point, px, grow, f.k);
        if kind == Kind::RoadEdges {
            wanted.tint = colour(look.edge);
        }
        wanted.glass = colour(look.glass.alpha(230));
        let shadow = if kind.is_shadow() { 1.0 } else { 0.0 };
        wanted.what = Vec4::new(
            kind.shape() as u8 as f32,
            kind.depth(),
            share(kind, f.k),
            shadow,
        );
        if kind.stands() {
            wanted.car = car.unwrap_or(Vec4::ZERO);
        }
        if paints.get(handle).is_some_and(|p| *p != wanted) {
            if let Some(mut paint) = paints.get_mut(handle) {
                *paint = wanted;
            }
        }
    }
    let mut set = |e: Entity, to: Transform| {
        if let Ok(mut t) = placed.get_mut(e) {
            if *t != to {
                *t = to;
            }
        }
    };
    // Bevy's camera raises a metre by the tilt's sine: the dash's a little more.
    let tall = campus_map::rise(now.look) / now.look.tilt().sin().max(1e-3);
    let tall = if tall > 0.0 { tall as f32 } else { 1.0 };
    set(
        drawn.root,
        turned(Transform::from_scale(Vec3::new(1.0, 1.0, tall))),
    );
    let reach = f.room.width.max(f.room.height) / f.ground.scale.0 * 0.9;
    let grass = Transform::from_xyz(now.centre[0] as f32, now.centre[1] as f32, 0.0)
        .with_scale(Vec3::new(reach as f32, reach as f32, 1.0));
    set(drawn.grass, turned(grass));
}

/// The route and the one-way roads' arrows, cut again when the plan or the view changed.
fn route(
    mut commands: Commands,
    model: Res<Model>,
    now: Res<MapNow>,
    the_map: TheMap,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    let Some(f) = frame_of(&now, &the_map.0, &the_map.1) else {
        return;
    };
    let map = &model.0.campus_map;
    let tilted = f.ground.tilt.is_raised();
    let wanted = RouteFor {
        plan: model.0.changes.plan,
        k: (f.k * 1000.0) as i32,
        heading: tilted.then(|| (f.ground.tilt.turn.to_degrees() / 3.0).round() as i32),
        pieces: drawn.pieces.len(),
    };
    if drawn.route_for == Some(wanted) {
        return;
    }
    drawn.route_for = Some(wanted);
    for e in drawn.route.drain(..) {
        commands.entity(e).despawn();
    }
    let covers = map.covers(f.ground.tilt);
    // From straight above no building hides the road under its eaves: only when tilted.
    let covered = |p| tilted && covers(p);
    let cut = campus_map::route(&model.0.plan, map.look(), f.k, f.u, covered);
    let ways = campus_map::way_arrows(map.campus(), map.look(), &f.ground, f.u);
    for (kind, batch) in [
        (Kind::WayArrows, ways),
        (Kind::RouteEdge, cut.edge),
        (Kind::Route, cut.line),
        (Kind::RouteFaint, cut.faint),
        (Kind::RouteArrows, cut.arrows),
    ] {
        let Some(m) = mesh(batch) else {
            continue;
        };
        let e = commands.spawn((
            Mesh3d(meshes.add(m)),
            MeshMaterial3d(drawn.materials[&kind].clone()),
            turned(Transform::default()),
            on_the_map(),
        ));
        let e = e.id();
        drawn.route.push(e);
    }
}

/// A position this old, seconds: the car's arrow goes grey.
const OLD: f64 = 1.0;

/// The car's red arrow over everything, the other virtual cars' smaller, in their colours.
fn cars(
    mut commands: Commands,
    model: Res<Model>,
    time: Res<Time<Real>>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut placed: Query<&mut Transform>,
) {
    let model = &model.0;
    let look: &Illustrated = model.campus_map.look();
    let seconds = time.elapsed_secs_f64();
    let mut wanted: BTreeMap<String, ([f64; 3], Rgba)> = model
        .others
        .iter()
        .map(|o| {
            let [r, g, b] = o.colour();
            (
                o.name.clone(),
                ([o.x, o.y, o.yaw], Rgba { r, g, b, a: 255 }),
            )
        })
        .collect();
    if let (Some(car), Some((_, heard))) = (model.car_now(seconds), model.car) {
        let old = seconds - heard > OLD;
        let body = if old { look.driven } else { look.car };
        wanted.insert(String::new(), ([car.x, car.y, car.yaw], body));
    }
    drawn.cars.retain(|name, (entity, body)| {
        let keep = wanted.get(name).is_some_and(|(_, colour)| colour == body);
        if !keep {
            commands.entity(*entity).despawn();
        }
        keep
    });
    for (name, ([x, y, yaw], body)) in wanted {
        let at = turned(
            Transform::from_xyz(x as f32, y as f32, 0.0)
                .with_rotation(Quat::from_rotation_z(yaw as f32)),
        );
        if let Some((entity, _)) = drawn.cars.get(&name) {
            if let Ok(mut t) = placed.get_mut(*entity) {
                *t = at;
            }
            continue;
        }
        let kind = if name.is_empty() {
            Kind::Car
        } else {
            Kind::Others
        };
        let Some(m) = mesh(campus_map::car_arrow(body, look.car_edge)) else {
            continue;
        };
        let e = commands.spawn((
            Mesh3d(meshes.add(m)),
            MeshMaterial3d(drawn.materials[&kind].clone()),
            at,
            on_the_map(),
        ));
        let e = e.id();
        drawn.cars.insert(name, (e, body));
    }
}

/// The marks' colours from the HUD face's cards.
fn mark_colours(look: &Illustrated) -> MarkColours {
    let face = &look.face;
    MarkColours {
        back: ink(face.card.alpha(235)),
        edge: ink(face.edge),
        ink: ink(face.ink),
        north: ink(face.bar),
        south: ink(face.caption),
    }
}

/// The names, the pins, the compass, the scale bar, the buttons and the credit.
fn words(
    mut contexts: EguiContexts,
    model: Res<Model>,
    mut now: ResMut<MapNow>,
    time: Res<Time<Real>>,
    the_map: TheMap,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let Some(f) = frame_of(&now, &the_map.0, &the_map.1) else {
        return Ok(());
    };
    let map = &model.0.campus_map;
    let look = map.look();
    let rect = egui::Rect::from_min_size(
        egui::pos2(f.room.x as f32, f.room.y as f32),
        egui::vec2(f.room.width as f32, f.room.height as f32),
    );
    let painter = ctx
        .layer_painter(egui::LayerId::new(
            egui::Order::Background,
            egui::Id::new("campus words"),
        ))
        .with_clip_rect(rect);
    let car = model.0.car_now(time.elapsed_secs_f64()).map(|c| {
        let at = f.ground.to_screen(Point::new(c.x, c.y), &f.room);
        Clear {
            at: [at.x as f32, at.y as f32],
            half: 30.0 * f.u,
        }
    });
    let signs = place_signs(&painter, &f, map, car.as_slice());
    let mut clear: Vec<Clear> = car.into_iter().collect();
    clear.extend(signs.iter().map(|s| Clear {
        at: s.at,
        half: s.half[0].max(s.half[1]) + 6.0 * f.u,
    }));
    street_names(&painter, &f, map, &model.0.plan, &mut clear);
    draw_signs(&painter, look, &signs, &f);
    let marks = mark_colours(look);
    let north = f.ground.tilt.project(Point::new(0.0, 1.0));
    let long = north.x.hypot(north.y).max(1e-12);
    map_marks::compass(
        &painter,
        rect.right_top() + egui::vec2(-34.0, 40.0),
        [north.x / long, north.y / long],
        &marks,
    );
    map_marks::scale(
        &painter,
        rect,
        f.ground.scale.0,
        f64::from(rect.width()) * 0.3,
        &marks,
    );
    credit(&painter, rect, &marks);
    map::buttons(ctx, rect.min, &mut now, Some(&marks));
    Ok(())
}

/// The data's credit, bottom left.
fn credit(painter: &egui::Painter, rect: egui::Rect, marks: &MarkColours) {
    let font = egui::FontId::proportional(11.0);
    let words = painter.layout_no_wrap(CREDIT.to_owned(), font, marks.ink);
    let at = rect.left_bottom() + egui::vec2(8.0, -8.0 - words.size().y);
    let back = egui::Rect::from_min_size(at, words.size()).expand(3.0);
    painter.rect_filled(back, 4.0, marks.back);
    painter.galley(at, words, marks.ink);
}

/// How wide a line of words is, points.
fn wide(painter: &egui::Painter, text: &str, size: f32) -> f32 {
    let font = egui::FontId::proportional(size);
    let words = painter.layout_no_wrap(text.to_owned(), font, egui::Color32::WHITE);
    words.size().x
}

/// A pin's radius without its edge, its edge, and the letters (the dash's, at 1600 x 900).
const PIN: f32 = 14.0;
const PIN_EDGE: f32 = 2.5;
const PIN_WORDS: f32 = 14.5;

fn place_signs<'a>(
    painter: &egui::Painter,
    f: &Frame,
    map: &'a campus_map::CampusMap,
    busy: &[Clear],
) -> Vec<Sign<'a>> {
    if signs::shown(&f.ground, f.u) <= 0.0 {
        return Vec::new();
    }
    let u = f.u;
    let sizes = Sizes {
        pin: (PIN + PIN_EDGE) * u,
        stalk: (PIN + 7.0) * u,
        tag: 11.5 * u,
        margin: 7.0 * u,
        gap: 2.0 * u,
    };
    let measure = |text: &str| wide(painter, text, PIN_WORDS * u);
    signs::place(map.campus(), &f.ground, &f.room, &sizes, measure, busy)
}

fn draw_signs(painter: &egui::Painter, look: &Illustrated, signs: &[Sign], f: &Frame) {
    let shown = signs::shown(&f.ground, f.u);
    let see = |c: Rgba| ink(c.alpha((255.0 * shown) as u8));
    let (edge, letters) = (see(look.sign_ink), see(look.sign_ink));
    let font = egui::FontId::proportional(PIN_WORDS * f.u);
    let mut order: Vec<&Sign> = signs.iter().collect();
    order.sort_by(|a, b| a.at[1].total_cmp(&b.at[1]));
    for sign in order {
        let at = egui::pos2(sign.at[0], sign.at[1]);
        match sign.marks {
            Marks::Building(_) => {
                // A short point down to the roof, under the round part.
                let point = [(-5.0, PIN), (0.0, PIN + 9.0), (5.0, PIN)];
                let point = point.map(|(x, y)| at + egui::vec2(x, y) * f.u);
                painter.add(egui::Shape::convex_polygon(
                    point.to_vec(),
                    edge,
                    egui::Stroke::NONE,
                ));
                painter.circle_filled(at, (PIN + PIN_EDGE) * f.u, edge);
                painter.circle_filled(at, PIN * f.u, see(look.pin));
            }
            Marks::Lot => {
                let half = egui::vec2(sign.half[0], sign.half[1]);
                let box_ = egui::Rect::from_center_size(at, half * 2.0);
                painter.rect_filled(box_, 4.0 * f.u, edge);
                painter.rect_filled(box_.shrink(1.5 * f.u), 3.0 * f.u, see(look.sign));
            }
        }
        let middle = egui::Align2::CENTER_CENTER;
        painter.text(at, middle, sign.text, font.clone(), letters);
    }
}

/// The street names along their streets, off the cars, the route and the pins.
fn street_names(
    painter: &egui::Painter,
    f: &Frame,
    map: &campus_map::CampusMap,
    plan: &[[f64; 2]],
    clear: &mut Vec<Clear>,
) {
    let (u, look) = (f.u, map.look());
    let route_px = (f.k * 4.8).clamp(11.0 * u, 20.0 * u) * 1.45;
    let mut last: Option<[f32; 2]> = None;
    for p in plan {
        let s = f.ground.to_screen(Point::new(p[0], p[1]), &f.room);
        let at = [s.x as f32, s.y as f32];
        let near = |q: [f32; 2]| (q[0] - at[0]).hypot(q[1] - at[1]) < route_px;
        if !f.room.contains(s) || last.is_some_and(near) {
            continue;
        }
        last = Some(at);
        let half = route_px / 2.0;
        clear.push(Clear { at, half });
    }
    let rules = Rules {
        size: 15.0 * u,
        gap: 8.0 * u,
        repeat: 420.0 * u,
        most: 14,
        beside: route_px / 2.0,
    };
    // Off the buttons along the top and the marks along the bottom.
    let room = Room {
        x: f.room.x + 12.0,
        y: f.room.y + 70.0,
        width: (f.room.width - 24.0).max(1.0),
        height: (f.room.height - 110.0).max(1.0),
    };
    let covers = map.covers(f.ground.tilt);
    let covered = |at: [f32; 2]| {
        let at = ScreenPoint::new(at[0].into(), at[1].into());
        let p = f.ground.to_map(at, &f.room);
        covers([p.x as f32, p.y as f32])
    };
    let measure = |text: &str| wide(painter, &text.to_uppercase(), rules.size);
    let placed = labels::place(
        map.labels(),
        &f.ground,
        &f.room,
        &room,
        &rules,
        clear,
        measure,
        covered,
    );
    let font = egui::FontId::proportional(rules.size);
    for name in placed {
        let at = egui::pos2(name.at[0], name.at[1]);
        let words = name.text.to_uppercase();
        let galley = painter.layout_no_wrap(words, font.clone(), ink(look.name));
        // One solid strip for a halo: egui's soft edges blend to grey here, so the dash's
        // eight white copies of the words come out speckled.
        let along = egui::Vec2::angled(name.turn.to_radians()) * (galley.size().x / 2.0);
        let (halo, half) = (ink(look.name_halo), rules.size * 0.55);
        painter.line_segment([at - along, at + along], (2.0 * half, halo));
        painter.circle_filled(at - along, half, halo);
        painter.circle_filled(at + along, half, halo);
        let corner = at - galley.size() / 2.0;
        let turned = epaint::TextShape::new(corner, galley, ink(look.name))
            .with_angle_and_anchor(name.turn.to_radians(), egui::Align2::CENTER_CENTER);
        painter.add(turned);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_flat_layers_are_under_the_buildings_and_the_car_over_all() {
        let flat: Vec<f32> = Kind::ALL
            .into_iter()
            .filter(|k| !k.stands())
            .map(Kind::depth)
            .collect();
        assert!(flat.windows(2).all(|w| w[0] < w[1]), "each over the last");
        assert!(Kind::Route.depth() < 0.2, "under the buildings");
        assert!(Kind::RouteFaint.depth() > 0.9 && Kind::Car.depth() < 1.0);
        for (i, kind) in Kind::ALL.into_iter().enumerate() {
            assert_eq!(kind as usize, i, "ALL is in the order drawn");
        }
    }

    #[test]
    fn every_tree_has_one_number() {
        let mut trees = Batch::default();
        for _ in 0..4 * TREE_CORNERS {
            trees.at.push([0.0; 3]);
            trees.extra.push([0.0; 2]);
        }
        number(&mut trees, TREE_CORNERS);
        let each: Vec<f32> = trees
            .extra
            .chunks(TREE_CORNERS)
            .map(|t| {
                assert!(t.iter().all(|e| *e == t[0]), "a whole tree");
                t[0][0]
            })
            .collect();
        assert_eq!(each, [0.125, 0.375, 0.625, 0.875]);
    }

    #[test]
    fn a_trees_shadow_goes_with_its_tree_and_far_out_none_shows() {
        for k in [0.8, 1.2, 3.0] {
            assert_eq!(share(Kind::TreeShadows, k), share(Kind::Trees, k));
            assert!(share(Kind::Shadows, k) > -1.0);
        }
        assert!(share(Kind::Trees, 0.6) > 0.0);
        for kind in [Kind::Shadows, Kind::TreeShadows] {
            assert!(share(kind, 0.6) < -1.0, "{kind:?}");
        }
    }

    #[test]
    fn a_batch_becomes_a_mesh_with_every_attribute() {
        assert!(mesh(Batch::default()).is_none());
        let look = Illustrated::FRESH;
        let m = mesh(campus_map::car_arrow(look.car, look.car_edge)).expect("a mesh");
        for a in [Mesh::ATTRIBUTE_POSITION, PUSH, EXTRA, COLOUR] {
            assert!(m.attribute(a).is_some(), "{}", a.name);
        }
    }
}
