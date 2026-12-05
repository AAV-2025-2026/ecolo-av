//! The views in a browser (the digital twin, step 8; section 10 of
//! `docs/designs/2026-12-03_digital-twin.md`): one Bevy app, built for wasm32 and WebGL2,
//! served by `aav_web --views` as `/views/` and shown in the web page's Views tab.
//!
//! One canvas, `#views`, with three cameras on three viewports (the spike, 3 Dec: a second
//! Bevy window on a second canvas panics in wgpu's WebGL2 backend, in Safari and Chrome):
//!
//! ```text
//! ┌──────────────────────────┬──────────────┐
//! │ the world: the campus     │ the lidar:   │
//! │ model, the car, the plan, │ its cubes    │
//! │ the things, the cubes;    ├──────────────┤
//! │ a chase camera            │ the map      │
//! └──────────────────────────┴──────────────┘
//! ```
//!
//! | Reads | From |
//! |---|---|
//! | the pose, the plan, the things, the voxels | `GET /ws/views` (a WebSocket, `ws_feed`) |
//! | the chunks' grid and map, the lanes, the meshes | `GET /views/assets/...` (`assets`) |
//!
//! It sends nothing: the views only watch. What to draw is `world_view::view::ViewModel`'s
//! (no Bevy, tested there); this file only draws it.

mod assets;
#[cfg(feature = "spike")]
mod spike;
mod ws_feed;

use bevy::{
    asset::RenderAssetUsages,
    camera::{visibility::RenderLayers, ScalingMode, Viewport},
    image::ImageSampler,
    mesh::PrimitiveTopology,
    prelude::*,
    render::{
        render_resource::{Extent3d, TextureDimension, TextureFormat},
        view::Tonemapping,
    },
    window::PrimaryWindow,
};
use views_wire::Band;
use world_view::{
    lanes::LaneLook,
    view::{ChunkGrid, Link, ViewFeed, ViewModel},
};

/// The world camera's layers: the campus model only it draws.
const MODEL: usize = 0;
/// The map's own layer: the chunks' saved map.
const MAP: usize = 1;
/// What every view draws: the cubes, the lanes, the lines.
const SHARED: usize = 2;
/// The world view's share of the canvas's width.
const WORLD_SHARE: f32 = 0.62;
/// The map view's height, metres.
const MAP_SPAN: f32 = 300.0;
/// The lidar camera's height over the car, metres.
const LIDAR_HEIGHT: f32 = 45.0;
/// A voxel's side, metres (aav_voxels' cubes).
const CUBE: f32 = 0.25;
/// Whether Bevy's Atmosphere draws the world view's sky: step 0's spike on WebGPU.
const ATMOSPHERE: bool = cfg!(all(feature = "spike", feature = "webgpu"));
/// The scene's turn into Bevy's axes. The scene is in ROS's (z up); Bevy's Atmosphere
/// needs y up, so under it everything turns a quarter about x (`sim_cameras`'
/// `ros_to_bevy`). Otherwise none.
const TURN: Quat = if ATMOSPHERE {
    Quat::from_xyzw(
        -std::f32::consts::FRAC_1_SQRT_2,
        0.0,
        0.0,
        std::f32::consts::FRAC_1_SQRT_2,
    )
} else {
    Quat::IDENTITY
};

/// A transform in ROS's axes, turned into the scene's ([`TURN`]).
fn turned(t: Transform) -> Transform {
    Transform::from_rotation(TURN) * t
}

#[derive(Component)]
enum View {
    World,
    Lidar,
    Map,
}

/// The feed: not `Send` in the browser, so a non-send resource.
struct Feed(Box<dyn ViewFeed>);

/// What to draw.
#[derive(Resource, Default)]
struct Model(ViewModel);

/// The changes drawn so far, to rebuild a part only when it changed.
#[derive(Resource, Default)]
struct Drawn {
    voxels: u64,
    chunks: usize,
    lanes: u64,
    meshes: usize,
}

/// The voxels' pool: one cube mesh, two materials, `MAX_VOXELS` entities.
#[derive(Resource)]
struct Cubes {
    still: Handle<StandardMaterial>,
    moving: Handle<StandardMaterial>,
}

#[derive(Component)]
struct Cube;

/// The page's address: the WebSocket's, its origin, and the files' base.
fn addresses() -> (String, String, String) {
    #[cfg(target_arch = "wasm32")]
    {
        let location = web_sys::window().map(|w| w.location());
        let host = location
            .as_ref()
            .and_then(|l| l.host().ok())
            .unwrap_or_else(|| "127.0.0.1:8780".to_owned());
        let secure = location
            .and_then(|l| l.protocol().ok())
            .is_some_and(|p| p == "https:");
        let (ws, http) = if secure {
            ("wss", "https")
        } else {
            ("ws", "http")
        };
        (
            format!("{ws}://{host}/ws/views"),
            format!("{http}://{host}"),
            "assets/".to_owned(),
        )
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        // On a laptop, for a try beside aav_web: AAV_WEB names it (host:port).
        let host = std::env::var("AAV_WEB").unwrap_or_else(|_| "127.0.0.1:8780".to_owned());
        (
            format!("ws://{host}/ws/views"),
            format!("http://{host}"),
            format!("http://{host}/views/assets/"),
        )
    }
}

fn main() {
    let (ws, origin, files) = addresses();
    let mut app = App::new();
    app.insert_resource(ClearColor(Color::srgb(0.04, 0.04, 0.05)))
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "AAV views".to_owned(),
                canvas: Some("#views".to_owned()),
                fit_canvas_to_parent: true,
                ..default()
            }),
            ..default()
        }))
        .insert_non_send(Feed(Box::new(ws_feed::WsFeed::new(ws, origin, files))))
        .init_resource::<Model>()
        .init_resource::<Drawn>()
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                pump,
                (
                    layout,
                    follow,
                    draw_lines,
                    sync_voxels,
                    sync_chunks,
                    sync_lanes,
                    sync_meshes,
                    status,
                ),
            )
                .chain(),
        );
    #[cfg(feature = "spike")]
    app.add_plugins(spike::SpikePlugin);
    app.run();
}

fn setup(
    mut commands: Commands,
    #[cfg(all(feature = "spike", feature = "webgpu"))] mut media: ResMut<
        Assets<bevy::light::atmosphere::ScatteringMedium>,
    >,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut gizmos: ResMut<GizmoConfigStore>,
) {
    let (config, _) = gizmos.config_mut::<DefaultGizmoConfigGroup>();
    config.render_layers = RenderLayers::layer(SHARED);
    config.line.width = 2.0;
    let camera = |order: isize, layers: &[usize]| {
        (
            Camera3d::default(),
            Camera { order, ..default() },
            // No tonemapping tables in the bundle: plain colours.
            Tonemapping::None,
            RenderLayers::from_layers(layers),
        )
    };
    let world = commands
        .spawn((
            camera(0, &[MODEL, SHARED]),
            View::World,
            Transform::default(),
        ))
        .id();
    #[cfg(all(feature = "spike", feature = "webgpu"))]
    spike::atmosphere(&mut commands, &mut media, world);
    if ATMOSPHERE {
        // The atmosphere is laid over what is behind it, as space is: black. The other
        // two views keep today's colour.
        commands.insert_resource(ClearColor(Color::BLACK));
    }
    let _ = world;
    let keep = |mut c: (Camera3d, Camera, Tonemapping, RenderLayers)| {
        c.1.clear_color = ClearColorConfig::Custom(Color::srgb(0.04, 0.04, 0.05));
        c
    };
    commands.spawn((
        keep(camera(1, &[SHARED])),
        View::Lidar,
        Transform::default(),
    ));
    commands.spawn((
        keep(camera(2, &[MAP, SHARED])),
        View::Map,
        Projection::Orthographic(OrthographicProjection {
            scaling_mode: ScalingMode::FixedVertical {
                viewport_height: MAP_SPAN,
            },
            ..OrthographicProjection::default_3d()
        }),
        Transform::default(),
    ));
    #[cfg(feature = "spike")]
    let (sun, lux) = (
        spike::sun_direction(),
        if ATMOSPHERE { 3_000.0 } else { 6_000.0 },
    );
    #[cfg(not(feature = "spike"))]
    let (sun, lux) = (Vec3::new(80.0, 60.0, -200.0), 6_000.0);
    commands.spawn((
        DirectionalLight {
            illuminance: lux,
            ..default()
        },
        turned(Transform::default().looking_to(sun, Vec3::Z)),
        RenderLayers::from_layers(&[MODEL, SHARED]),
    ));
    let unlit = |c: Color| StandardMaterial {
        base_color: c,
        unlit: true,
        ..default()
    };
    let cubes = Cubes {
        still: materials.add(unlit(Color::srgb(0.6, 0.6, 0.62))),
        moving: materials.add(unlit(Color::srgb(1.0, 0.55, 0.1))),
    };
    let cube = meshes.add(Cuboid::from_length(CUBE));
    for _ in 0..views_wire::MAX_VOXELS {
        commands.spawn((
            Cube,
            Mesh3d(cube.clone()),
            MeshMaterial3d(cubes.still.clone()),
            Transform::default(),
            Visibility::Hidden,
            RenderLayers::layer(SHARED),
        ));
    }
    commands.insert_resource(cubes);
}

/// The feed's news into the model, and the files it now wants asked for.
fn pump(mut feed: NonSendMut<Feed>, mut model: ResMut<Model>, time: Res<Time<Real>>) {
    model.0.pump(feed.0.as_mut(), time.elapsed_secs_f64());
}

/// The three viewports, from the canvas's size.
fn layout(window: Single<&Window, With<PrimaryWindow>>, mut cameras: Query<(&mut Camera, &View)>) {
    let (w, h) = (window.physical_width(), window.physical_height());
    if w < 4 || h < 4 {
        return;
    }
    let left = (w as f32 * WORLD_SHARE) as u32;
    let (right, half) = (w - left, h / 2);
    for (mut camera, view) in &mut cameras {
        let (at, size) = match view {
            View::World => (UVec2::ZERO, UVec2::new(left, h)),
            View::Lidar => (UVec2::new(left, 0), UVec2::new(right, half)),
            View::Map => (UVec2::new(left, half), UVec2::new(right, h - half)),
        };
        camera.viewport = Some(Viewport {
            physical_position: at,
            physical_size: size.max(UVec2::ONE),
            ..default()
        });
    }
}

/// Each camera on the car: chasing it, over it (the lidar, the car's way up), and the
/// map north up.
fn follow(model: Res<Model>, time: Res<Time<Real>>, mut cameras: Query<(&mut Transform, &View)>) {
    let now = time.elapsed_secs_f64();
    let (at, way, demo) = match model.0.car_now(now) {
        Some(car) => (
            Vec3::new(car.x as f32, car.y as f32, 0.0),
            Vec3::new(car.yaw.cos() as f32, car.yaw.sin() as f32, 0.0),
            false,
        ),
        // Step 0's spike: no car heard, so a demo orbit, the same each run: round the
        // campus's middle, 250 m out and 45 m up, looking in across it (sky and ground).
        None if cfg!(feature = "spike") => {
            let a = (now * 0.05) as f32;
            (
                Vec3::new(250.0 * a.cos(), 250.0 * a.sin(), 0.0),
                Vec3::new(-a.cos(), -a.sin(), 0.0),
                true,
            )
        }
        None => return,
    };
    for (mut transform, view) in &mut cameras {
        *transform = turned(match view {
            View::World if demo => Transform::from_translation(at + Vec3::Z * 45.0)
                .looking_at(at + way * 250.0, Vec3::Z),
            View::World => Transform::from_translation(at - way * 14.0 + Vec3::Z * 7.0)
                .looking_at(at + way * 6.0, Vec3::Z),
            View::Lidar => {
                Transform::from_translation(at + Vec3::Z * LIDAR_HEIGHT).looking_at(at, way)
            }
            View::Map => Transform::from_translation(at + Vec3::Z * 400.0).looking_at(at, Vec3::Y),
        });
    }
}

/// A thing's colour by its kind, as the HUD's (`hud_core::things`).
fn kind_colour(kind: &str) -> Color {
    match kind {
        "person" => Color::srgb(1.0, 0.85, 0.1),
        "car" | "truck" | "bus" | "motorcycle" => Color::srgb(0.25, 0.5, 1.0),
        "stop sign" => Color::srgb(0.95, 0.15, 0.15),
        "" | "unknown" => Color::srgb(1.0, 0.55, 0.1),
        _ => Color::srgb(0.3, 0.85, 0.35),
    }
}

/// The car, the plan and the things: lines, each frame.
fn draw_lines(model: Res<Model>, time: Res<Time<Real>>, mut gizmos: Gizmos) {
    let model = &model.0;
    let plan = model
        .plan
        .iter()
        .map(|p| TURN * Vec3::new(p[0] as f32, p[1] as f32, 0.1));
    gizmos.linestrip(plan, Color::srgb(0.2, 0.9, 0.4));
    for t in &model.things {
        gizmos.cube(
            turned(
                Transform::from_xyz(t.x as f32, t.y as f32, 0.8)
                    .with_rotation(Quat::from_rotation_z(t.yaw as f32))
                    .with_scale(Vec3::new(t.l.max(0.2) as f32, t.w.max(0.2) as f32, 1.6)),
            ),
            kind_colour(&t.kind),
        );
    }
    if let Some(car) = model.car_now(time.elapsed_secs_f64()) {
        let (x, y, yaw) = (car.x as f32, car.y as f32, car.yaw as f32);
        let white = Color::WHITE;
        gizmos.cube(
            turned(
                Transform::from_xyz(x, y, 0.75)
                    .with_rotation(Quat::from_rotation_z(yaw))
                    .with_scale(Vec3::new(2.8, 1.4, 1.5)),
            ),
            white,
        );
        let at = Vec3::new(x, y, 0.05);
        let tip = at + Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 3.0;
        gizmos.arrow(TURN * at, TURN * tip, white);
    }
}

/// The pool's cubes moved to this frame's voxels.
fn sync_voxels(
    model: Res<Model>,
    cubes: Res<Cubes>,
    mut drawn: ResMut<Drawn>,
    mut pool: Query<
        (
            &mut Transform,
            &mut Visibility,
            &mut MeshMaterial3d<StandardMaterial>,
        ),
        With<Cube>,
    >,
) {
    let model = &model.0;
    if drawn.voxels == model.changes.voxels {
        return;
    }
    drawn.voxels = model.changes.voxels;
    let mut voxels = model.voxels.iter();
    for (mut transform, mut visible, mut material) in &mut pool {
        match voxels.next() {
            Some(v) => {
                transform.translation = TURN * Vec3::from_array(v.at);
                transform.rotation = TURN;
                *visible = Visibility::Inherited;
                let wanted = match v.band {
                    Band::Still => &cubes.still,
                    Band::Moving => &cubes.moving,
                };
                if material.0 != *wanted {
                    material.0 = wanted.clone();
                }
            }
            None => *visible = Visibility::Hidden,
        }
    }
}

/// A chunk's grey levels as the map's colours: free (the roads) light, taken dark,
/// unknown darker.
fn chunk_image(side: u32, grey: &[u8]) -> Image {
    let rgba = grey
        .iter()
        .flat_map(|&g| {
            let v: u8 = match g {
                0..=50 => 38,
                230..=255 => 92,
                _ => 22,
            };
            [v, v, v.saturating_add(6), 255]
        })
        .collect();
    let mut image = Image::new(
        Extent3d {
            width: side,
            height: side,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        rgba,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.sampler = ImageSampler::nearest();
    image
}

/// Each new chunk as a square on the map, under everything else.
fn sync_chunks(
    mut commands: Commands,
    model: Res<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut done: Local<std::collections::BTreeSet<(i32, i32)>>,
) {
    let model = &model.0;
    let Some(grid) = model.grid else {
        return;
    };
    if drawn.chunks == model.chunks.len() {
        return;
    }
    drawn.chunks = model.chunks.len();
    let size = grid.size as f32;
    for (key, chunk) in &model.chunks {
        if !done.insert(*key) {
            continue;
        }
        let [x, y] = ChunkGrid::corner(&grid, *key);
        let material = materials.add(StandardMaterial {
            base_color_texture: Some(images.add(chunk_image(chunk.side, &chunk.grey))),
            unlit: true,
            ..default()
        });
        commands.spawn((
            Mesh3d(meshes.add(Rectangle::new(size, size))),
            MeshMaterial3d(material),
            turned(Transform::from_xyz(
                x as f32 + size / 2.0,
                y as f32 + size / 2.0,
                -0.2,
            )),
            RenderLayers::layer(MAP),
        ));
    }
}

/// The lane map's lines as one mesh of line pieces, in their looks' colours.
fn sync_lanes(
    mut commands: Commands,
    model: Res<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let model = &model.0;
    if drawn.lanes == model.changes.lanes {
        return;
    }
    drawn.lanes = model.changes.lanes;
    let (mut positions, mut colours) = (Vec::new(), Vec::new());
    for (points, look) in &model.lanes {
        let colour = match look {
            LaneLook::Solid => [0.9, 0.9, 0.9, 1.0],
            LaneLook::Dashed => [0.6, 0.6, 0.6, 1.0],
            LaneLook::Stop => [0.92, 0.16, 0.16, 1.0],
            LaneLook::Curb => [0.78, 0.67, 0.24, 1.0],
        };
        for pair in points.windows(2) {
            for p in pair {
                positions.push([p[0] as f32, p[1] as f32, 0.06]);
                colours.push(colour);
            }
        }
    }
    let mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours);
    commands.spawn((
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            unlit: true,
            ..default()
        })),
        turned(Transform::default()),
        RenderLayers::layer(SHARED),
    ));
}

/// The campus model's colour for a mesh, by its name.
fn mesh_colour(name: &str) -> Color {
    match name {
        "road" | "lot" => Color::srgb(0.22, 0.22, 0.24),
        "paint" => Color::srgb(0.85, 0.85, 0.8),
        "kerb" | "edge" | "stone" => Color::srgb(0.55, 0.55, 0.52),
        "brick" => Color::srgb(0.55, 0.3, 0.22),
        "roof" => Color::srgb(0.35, 0.33, 0.33),
        "water" => Color::srgb(0.15, 0.3, 0.5),
        "rail" | "fence" => Color::srgb(0.4, 0.4, 0.4),
        _ => Color::srgb(0.62, 0.6, 0.56),
    }
}

/// Each new mesh of the campus model, in the world view only.
fn sync_meshes(
    mut commands: Commands,
    model: Res<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut done: Local<std::collections::BTreeSet<String>>,
) {
    let model = &model.0;
    if drawn.meshes == model.meshes.len() {
        return;
    }
    drawn.meshes = model.meshes.len();
    for (name, tri) in &model.meshes {
        if !done.insert(name.clone()) {
            continue;
        }
        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, tri.positions.clone())
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, tri.normals.clone());
        commands.spawn((
            Mesh3d(meshes.add(mesh)),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: mesh_colour(name),
                perceptual_roughness: 0.9,
                ..default()
            })),
            turned(Transform::default()),
            RenderLayers::layer(MODEL),
        ));
    }
}

/// One line under the views: the link, the frames, the files read.
fn status(model: Res<Model>, time: Res<Time<Real>>, mut last: Local<f64>) {
    let now = time.elapsed_secs_f64();
    if now - *last < 0.5 {
        return;
    }
    *last = now;
    let m = &model.0;
    let link = match &m.link {
        Link::Connecting => "CONNECTING".to_owned(),
        Link::Open => "LIVE".to_owned(),
        Link::Closed(why) => format!("NO LINK ({why}): trying again"),
    };
    let car = m.car_now(now).map_or("no pose yet".to_owned(), |p| {
        format!("car x {:.1} y {:.1} at {:.1} m/s", p.x, p.y, p.v)
    });
    let line = format!(
        "{link} · {} frames · {car} · {} cubes · {} things · {} chunks · {} meshes{}",
        m.frames,
        m.voxels.len(),
        m.things.len(),
        m.chunks.len(),
        m.meshes.len(),
        m.errors.last().map_or(String::new(), |e| format!(
            " · {} file(s) not read: {e}",
            m.errors.len()
        )),
    );
    show_status(&line);
}

/// The status line under the views.
fn show_status(line: &str) {
    show_in("status", line);
}

/// Text into the page's element `id` (on a laptop, the log).
#[cfg(target_arch = "wasm32")]
fn show_in(id: &str, text: &str) {
    if let Some(element) = web_sys::window()
        .and_then(|w| w.document())
        .and_then(|d| d.get_element_by_id(id))
    {
        element.set_text_content(Some(text));
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn show_in(id: &str, text: &str) {
    bevy::log::info!("{id}: {text}");
}
