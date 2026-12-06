//! The views in a browser (the digital twin, step 8; section 10 of
//! `docs/designs/2026-12-03_digital-twin.md`): one Bevy app, built for wasm32 twice, WebGPU
//! (Bevy's Atmosphere) and WebGL2 (the skybox), served by `aav_web --views` as `/views/` and
//! shown in the web page's Views tab. The page's loader picks the build
//! (`docs/designs/2026-12-05_screens-in-the-browser.md`, section 1); [`overlay`] tells it
//! when this one draws, or fails.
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
//! | the pose, the plan, the things, the voxels | `GET /ws/car/<id>` for the page's `?car=<id>`, else `/ws/views` (a WebSocket, `ws_feed`); the parent page's `postMessage` switches the car |
//! | the chunks' grid and map, the lanes, the campus world (`campus.sdf`, its meshes and pictures) | `GET /views/assets/...` (`assets`) |
//!
//! It sends nothing: the views only watch. What to draw is `world_view::view::ViewModel`'s
//! (no Bevy, tested there); this file only draws it. The campus world is drawn with
//! Ravensim's own look (`scene`, `world-look`).
//!
//! The page's address may end in `#key=value&...`: `sun=2026-06-21T12:00` (the sun then,
//! not now), `orbit=30` (the demo orbit held still at 30 degrees: for frame diffs),
//! `height=2` (the demo orbit that high, not 45 m), `at=X,Y,DEG` (a still camera there,
//! 1.6 m up, looking DEG from east), `season=christmas|none|auto`, `bumps`
//! (fetch the normal maps too), `grass=off`; the MAP view's `map=2.5d`, `map-up=car` and
//! `car=X,Y,DEG` (a pretend car while none is heard; `map`); `fly=X0,Y0,X1,Y1[,SPEED[,HEIGHT]]`
//! (no car heard: the camera flies that line, 30 m/s and 40 m up by default, looking along it,
//! after `fly-wait=S` seconds; the chunks stream round it: the screens in the browser, step 3).
//!
//! The map's files come from `aav_web --maps` when `/api/maps` answers (streamed round the
//! camera, nearest first: `world_view::stream`), else from `/views/assets/` whole.

mod assets;
mod map;
mod overlay;
mod scene;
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
    view::{ChunkGrid, Link, Source, ViewFeed, ViewModel},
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
/// The scene's turn into Bevy's axes. The scene is in ROS's (z up); Bevy's Atmosphere
/// needs y up, so everything turns a quarter about x (`sim_cameras`' `ros_to_bevy`). The
/// skybox turns the same way.
const TURN: Quat = Quat::from_xyzw(
    -std::f32::consts::FRAC_1_SQRT_2,
    0.0,
    0.0,
    std::f32::consts::FRAC_1_SQRT_2,
);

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
    chunks: u64,
    lanes: u64,
    /// The lane lines' entity: replaced on each change.
    lane_lines: Option<Entity>,
    /// Each coarse chunk's square on the map.
    squares: std::collections::BTreeMap<(i32, i32), Entity>,
    /// The map's start (a new `rev` starts it again).
    generation: u64,
}

/// The voxels' pool: one cube mesh, two materials, `MAX_VOXELS` entities.
#[derive(Resource)]
struct Cubes {
    still: Handle<StandardMaterial>,
    moving: Handle<StandardMaterial>,
}

#[derive(Component)]
struct Cube;

/// The page's address: the WebSockets' base (`ws://HOST`), its origin, the files' base,
/// and the car its `?car=<id>` names (the screens in the browser, step 2).
fn addresses() -> (String, String, String, Option<String>) {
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
        let car = web_sys::window()
            .and_then(|w| w.location().search().ok())
            .and_then(|q| {
                q.trim_start_matches('?')
                    .split('&')
                    .find_map(|pair| pair.strip_prefix("car=").map(str::to_owned))
            })
            .map(|id| id.replace("%40", "@"))
            .and_then(|id| ws_feed::car_id(&id));
        (
            format!("{ws}://{host}"),
            format!("{http}://{host}"),
            "assets/".to_owned(),
            car,
        )
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        // On a laptop, for a try beside aav_web: AAV_WEB names it (host:port).
        let host = std::env::var("AAV_WEB").unwrap_or_else(|_| "127.0.0.1:8780".to_owned());
        // AAV_CAR: a car's id, as the page's ?car=.
        let car = std::env::var("AAV_CAR")
            .ok()
            .and_then(|id| ws_feed::car_id(&id));
        (
            format!("ws://{host}"),
            format!("http://{host}"),
            format!("http://{host}/views/assets/"),
            car,
        )
    }
}

fn main() {
    let (ws, origin, files, car) = addresses();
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
        .insert_non_send(Feed(Box::new(ws_feed::WsFeed::new(ws, origin, files, car))))
        .insert_resource(Model({
            let mut model = ViewModel::default();
            model.bumps = overlay::page_value("bumps").is_some();
            // Ask aav_web for its maps first (--maps): answered, the chunks stream.
            model.source = Source::Asking;
            model
        }))
        .init_resource::<Drawn>()
        .add_plugins(overlay::OverlayPlugin)
        .add_plugins(scene::ScenePlugin)
        .add_plugins(map::MapPlugin)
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
                    status,
                ),
            )
                .chain(),
        );
    app.run();
}

fn setup(
    mut commands: Commands,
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
    // The world view's sky comes once the GPU is known (overlay::choose_sky).
    commands.spawn((
        camera(0, &[MODEL, SHARED]),
        View::World,
        overlay::WorldCamera,
        Transform::default(),
    ));
    let keep = |mut c: (Camera3d, Camera, Tonemapping, RenderLayers)| {
        c.1.clear_color = ClearColorConfig::Custom(Color::srgb(0.04, 0.04, 0.05));
        c
    };
    let lidar = commands
        .spawn((
            keep(camera(1, &[SHARED])),
            View::Lidar,
            Transform::default(),
        ))
        .id();
    let map = commands
        .spawn((
            keep(camera(2, &[MAP, SHARED])),
            View::Map,
            Projection::Orthographic(OrthographicProjection {
                scaling_mode: ScalingMode::FixedVertical {
                    viewport_height: MAP_SPAN,
                },
                ..OrthographicProjection::default_3d()
            }),
            Transform::default(),
        ))
        .id();
    // Grass blades only in the world view.
    #[cfg(feature = "webgpu")]
    for e in [lidar, map] {
        commands.entity(e).insert(bevy_grass::prelude::NoGrass);
    }
    #[cfg(not(feature = "webgpu"))]
    let _ = (lidar, map);
    // The sun, the ambient and the sky: the scene's, once the GPU is known (scene.rs).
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

/// The page's camera settings, read once: the orbit's angle held, its height, a still
/// camera's place (`#orbit=`, `#height=`, `#at=`).
type Held = (Option<f32>, f32, Option<[f32; 3]>);

/// `#fly=X0,Y0,X1,Y1[,SPEED[,HEIGHT]]` and `#fly-wait=S`: a flight along a line.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Flight {
    from: Vec2,
    to: Vec2,
    speed: f32,
    height: f32,
    wait: f32,
}

impl Flight {
    /// From the page's address, if it asks for one.
    fn from_page() -> Option<Self> {
        let n: Vec<f32> = overlay::page_value("fly")?
            .split(',')
            .filter_map(|p| p.parse().ok())
            .collect();
        (n.len() >= 4).then(|| Self {
            from: Vec2::new(n[0], n[1]),
            to: Vec2::new(n[2], n[3]),
            speed: n.get(4).copied().unwrap_or(30.0),
            height: n.get(5).copied().unwrap_or(40.0),
            wait: overlay::page_value("fly-wait")
                .and_then(|w| w.parse().ok())
                .unwrap_or(0.0),
        })
    }

    /// Where it is `t` seconds after the page started, and its way.
    fn at(&self, t: f32) -> (Vec2, Vec2) {
        let line = self.to - self.from;
        let way = line.normalize_or(Vec2::X);
        let gone = ((t - self.wait).max(0.0) * self.speed).min(line.length());
        (self.from + way * gone, way)
    }
}

/// Each camera on the car: chasing it, over it (the lidar, the car's way up), and the
/// map north up.
fn follow(
    mut model: ResMut<Model>,
    time: Res<Time<Real>>,
    mut cameras: Query<(&mut Transform, &View, &mut Projection)>,
    mut held: Local<Option<Held>>,
    mut flight: Local<Option<Option<Flight>>>,
    mut map_now: ResMut<map::MapNow>,
) {
    let now = time.elapsed_secs_f64();
    let flight = *flight.get_or_insert_with(Flight::from_page);
    // The streamed chunks come round the car's chunks and where the world camera looks.
    let car = model.0.car_now(now);
    model.0.focus.car = car.map(|c| [c.x, c.y]);
    model.0.focus.route = model.0.plan.clone();
    // `#orbit=DEG`: the demo orbit held still there (a still camera shows a flicker).
    // `#height=M`: the demo orbit this high (45 m by default; 2 m to see the grass).
    // `#at=X,Y,DEG`: no orbit, a still camera there (the map's metres), looking DEG from
    // east, `height` up (1.6 m here by default): close to a road.
    let (held, height, still) = *held.get_or_insert_with(|| {
        let number = |key| overlay::page_value(key).and_then(|d| d.parse::<f32>().ok());
        let still = overlay::page_value("at").and_then(|v| {
            let n: Vec<f32> = v.split(',').filter_map(|p| p.parse().ok()).collect();
            (n.len() == 3).then(|| [n[0], n[1], n[2].to_radians()])
        });
        let default_height = if still.is_some() { 1.6 } else { 45.0 };
        (
            number("orbit").map(f32::to_radians),
            number("height").unwrap_or(default_height),
            still,
        )
    });
    let (at, way, demo) = match car {
        Some(car) => {
            model.0.focus.at = [car.x, car.y];
            model.0.focus.height = 7.0;
            (
                Vec3::new(car.x as f32, car.y as f32, 0.0),
                Vec3::new(car.yaw.cos() as f32, car.yaw.sin() as f32, 0.0),
                false,
            )
        }
        // `#fly=`: along the line, looking along it, the map under it.
        None if flight.is_some() => {
            let f = flight.unwrap_or(Flight {
                from: Vec2::ZERO,
                to: Vec2::X,
                speed: 0.0,
                height: 40.0,
                wait: 0.0,
            });
            let (p, w) = f.at(now as f32);
            model.0.focus.at = [f64::from(p.x), f64::from(p.y)];
            model.0.focus.height = f64::from(f.height);
            let at = Vec3::new(p.x, p.y, 0.0);
            let way = Vec3::new(w.x, w.y, 0.0);
            for (mut transform, view, mut projection) in &mut cameras {
                match view {
                    View::World => {
                        *transform = turned(
                            Transform::from_translation(at + Vec3::Z * f.height)
                                .looking_at(at + way * 120.0, Vec3::Z),
                        );
                    }
                    View::Lidar => {
                        *transform = turned(
                            Transform::from_translation(at + Vec3::Z * LIDAR_HEIGHT)
                                .looking_at(at, way),
                        );
                    }
                    View::Map => map::place(
                        &mut map_now,
                        at,
                        w.y.atan2(w.x),
                        &mut transform,
                        &mut projection,
                    ),
                }
            }
            return;
        }
        // No car heard: a demo orbit, the same each run (the frame rate's measure): round
        // the campus's middle, 250 m out and 45 m up, looking in across it (sky and ground).
        None if still.is_some() => {
            let [x, y, a] = still.unwrap_or_default();
            model.0.focus.at = [f64::from(x), f64::from(y)];
            model.0.focus.height = f64::from(height);
            let way = Vec3::new(a.cos(), a.sin(), 0.0);
            for (mut transform, view, _) in &mut cameras {
                if matches!(view, View::World) {
                    *transform = turned(
                        Transform::from_translation(Vec3::new(x, y, height))
                            .looking_at(Vec3::new(x, y, 0.0) + way * 30.0, Vec3::Z),
                    );
                }
            }
            return;
        }
        None => {
            let a = held.unwrap_or((now * 0.05) as f32);
            // The orbit's camera is over the ground 250 m out: the chunks round it.
            model.0.focus.at = [f64::from(250.0 * a.cos()), f64::from(250.0 * a.sin())];
            model.0.focus.height = f64::from(height);
            (
                Vec3::new(250.0 * a.cos(), 250.0 * a.sin(), 0.0),
                Vec3::new(-a.cos(), -a.sin(), 0.0),
                true,
            )
        }
    };
    let yaw = way.y.atan2(way.x);
    for (mut transform, view, mut projection) in &mut cameras {
        *transform = turned(match view {
            View::World if demo => Transform::from_translation(at + Vec3::Z * height)
                .looking_at(at + way * 250.0, Vec3::Z),
            View::World => Transform::from_translation(at - way * 14.0 + Vec3::Z * 7.0)
                .looking_at(at + way * 6.0, Vec3::Z),
            View::Lidar => {
                Transform::from_translation(at + Vec3::Z * LIDAR_HEIGHT).looking_at(at, way)
            }
            View::Map => {
                map::place(&mut map_now, at, yaw, &mut transform, &mut projection);
                continue;
            }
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

/// The car, the plan, the things and the other virtual cars: lines, each frame.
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
    // The other virtual cars (the digital twin), each a box its size in its own colour.
    for other in &model.others {
        let [r, g, b] = other.colour();
        let colour = Color::srgb_u8(r, g, b);
        let (x, y, yaw) = (other.x as f32, other.y as f32, other.yaw as f32);
        gizmos.cube(
            turned(
                Transform::from_xyz(x, y, 0.75)
                    .with_rotation(Quat::from_rotation_z(yaw))
                    .with_scale(Vec3::new(2.8, 1.4, 1.5)),
            ),
            colour,
        );
        let at = Vec3::new(x, y, 0.05);
        let tip = at + Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 3.0;
        gizmos.arrow(TURN * at, TURN * tip, colour);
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
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut model: ResMut<Model>,
) {
    // The map started again (a new rev), or chunks let go: their squares go.
    let mut gone: Vec<(i32, i32)> = std::mem::take(&mut model.0.chunks_gone);
    if drawn.generation != model.0.changes.generation {
        drawn.generation = model.0.changes.generation;
        gone.extend(drawn.squares.keys().copied());
    }
    for key in gone {
        if let Some(e) = drawn.squares.remove(&key) {
            commands.entity(e).despawn();
        }
    }
    let model = &model.0;
    let Some(grid) = model.grid else {
        return;
    };
    if drawn.chunks == model.changes.chunks {
        return;
    }
    drawn.chunks = model.changes.chunks;
    let size = grid.size as f32;
    for (key, chunk) in &model.chunks {
        if drawn.squares.contains_key(key) {
            continue;
        }
        let [x, y] = ChunkGrid::corner(&grid, *key);
        let material = materials.add(StandardMaterial {
            base_color_texture: Some(images.add(chunk_image(chunk.side, &chunk.grey))),
            unlit: true,
            ..default()
        });
        let square = commands
            .spawn((
                Mesh3d(meshes.add(Rectangle::new(size, size))),
                MeshMaterial3d(material),
                turned(Transform::from_xyz(
                    x as f32 + size / 2.0,
                    y as f32 + size / 2.0,
                    -0.2,
                )),
                RenderLayers::layer(MAP),
            ))
            .id();
        drawn.squares.insert(*key, square);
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
    // The lines drawn before go: streamed, they change as the chunks come and go.
    if let Some(old) = drawn.lane_lines.take() {
        commands.entity(old).despawn();
    }
    let lines = commands.spawn((
        Mesh3d(meshes.add(mesh)),
        MeshMaterial3d(materials.add(StandardMaterial {
            unlit: true,
            ..default()
        })),
        turned(Transform::default()),
        RenderLayers::layer(SHARED),
    ));
    drawn.lane_lines = Some(lines.id());
}

/// One line under the views: the link, the frames, the files read.
fn status(
    model: Res<Model>,
    time: Res<Time<Real>>,
    sky: Res<overlay::SkyNow>,
    frames: Res<overlay::Frames>,
    scene: Res<scene::Scene>,
    mut last: Local<f64>,
) {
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
    // The car followed (the page's car picker): its name and domain first.
    let following = m
        .selected
        .as_ref()
        .map_or(String::new(), |c| format!("{} ({}): ", c.name, c.domain));
    let car = m
        .car_now(now)
        .map_or(format!("{following}no pose yet: a demo orbit"), |p| {
            format!("{following}car x {:.1} y {:.1} at {:.1} m/s", p.x, p.y, p.v)
        });
    // Streamed: the map and its rev, the chunks held and their MB, the requests out and
    // cancelled (the checks read them from the page too: `aavStream`).
    let streamed = match &m.source {
        Source::Maps(map) => {
            let c = m.streamer.counts;
            let stats = format!(
                "{{\"map\":\"{}\",\"rev\":\"{}\",\"held\":{},\"held_bytes\":{},\"in_flight\":{},\"asked\":{},\"arrived\":{},\"cancelled\":{},\"dropped\":{},\"bytes\":{},\"scene_drawn\":{},\"focus\":[{:.1},{:.1}]}}",
                map.map,
                map.rev,
                m.streamer.held_count(),
                m.streamer.held_bytes(),
                m.streamer.in_flight(),
                c.asked,
                c.arrived,
                c.cancelled,
                c.dropped,
                m.map_bytes,
                m.scene_drawn.len(),
                m.focus.at[0],
                m.focus.at[1],
            );
            set_page("aavStream", &stats);
            format!(
                " · map {} rev {} · {} held ({:.1} MB) · {} out · {} cancelled",
                map.map,
                map.rev,
                m.streamer.held_count(),
                m.streamer.held_bytes() as f64 / 1e6,
                m.streamer.in_flight(),
                c.cancelled
            )
        }
        Source::Asking => " · asking for maps".to_owned(),
        Source::Assets => String::new(),
    };
    let line = format!(
        "{} · {link} · {} frames · {car} · {} cubes · {} things · {} chunks · {} shapes{streamed}{}{}",
        overlay::status_head(sky.0, frames.now),
        m.frames,
        m.voxels.len(),
        m.things.len(),
        m.chunks.len(),
        scene.drawn,
        if scene.left_out > 0 {
            format!(" ({} left out)", scene.left_out)
        } else {
            String::new()
        },
        m.errors.last().map_or(String::new(), |e| format!(
            " · {} file(s) not read: {e}",
            m.errors.len()
        )),
    );
    show_status(&line);
}

/// A value on the page's `window` (`aavStream`), for the checks.
#[cfg(target_arch = "wasm32")]
fn set_page(name: &str, value: &str) {
    if let Some(window) = web_sys::window() {
        let _ = js_sys::Reflect::set(&window, &name.into(), &value.into());
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn set_page(_name: &str, _value: &str) {}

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
