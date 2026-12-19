//! The campus world in the WORLD view, with Ravensim's own look (`world-look`, shared with
//! `sim_cameras`): `campus.sdf` read as Ravensim reads it, each shape drawn as Ravensim
//! draws it once its files have come over HTTP (`/views/assets/`).
//!
//! | Part | WebGPU build | WebGL2 build |
//! |---|---|---|
//! | the ground, roads, kerbs, paint, lots, paths, buildings, trees: their pictures and materials | yes | yes |
//! | the river and the canal (`world_look::water`): moving, the sky in them; frozen at Christmas | yes | yes |
//! | the sun (Ottawa's now, or `#sun=`), its shadows, the ambient, the exposure | four cascades out to 300 m | one, out to 80 m |
//! | the stop signs (campus.sdf's `model://stop_sign`, `world_look::signs`) | yes | yes |
//! | Christmas (`#season=`, by the date by default): winter (snow over the grass, white roofs, wet roads, snow banks, evergreens and bare trees) and the trees' lights | yes | yes |
//! | grass blades (bevy_grass) | yes | no: compute shaders |
//! | the road paint from the lane map (`lanes.yaml`): centre, lane, edge and stop lines | yes | yes |
//! | bumps (normal maps) | made from the pictures; the campus's own with `#bumps` (33 MB more) | the same |
//!
//! One shape is drawn a frame (a mesh's OBJ is parsed then), so a big one costs one
//! slow frame, not a frozen page: the first whose files are in, in the load order
//! (`world_view::loading`: the roads first, the trees last), so the ground shows while the
//! rest still comes. The lawn and the Christmas lights come once every shape is in; then
//! the files are let go. How far it has got goes to the page's loading screen
//! (`aavProgress`, four times a second until done).
//!
//! **Streamed** (`aav_web --maps`; the screens in the browser, step 3): the shapes cut into
//! chunks (`chunks/scene/`) come chunk by chunk round the camera. One chunk a frame, the
//! nearest whose pictures are in: each part drawn as its shape in `campus.sdf` is (the same
//! `world-look`, the mesh straight from the chunk's bytes: `Files::mesh`, no OBJ), its
//! Christmas lights and its grass blades with it; a chunk let go takes its entities with
//! it. The shapes not cut (the ground plane, the water) are drawn whole as before.

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use bevy::{camera::visibility::RenderLayers, prelude::*};
use camera_core::{Graphics, Rgb, Season, SeasonChoice, SimWorld, Sky, TriMesh};
use map_chunks::scene::{Part, SceneChunk};
use world_look::{christmas, Dressing, LightLook, LightPlace, Shadows};

use crate::{overlay, Model, MODEL, SHARED, TURN};

/// What has been drawn of the campus world.
#[derive(Resource, Default)]
pub struct Scene {
    /// Everything the world hangs under: ROS's axes turned into Bevy's.
    root: Option<Entity>,
    /// The light spawned (the sun, the atmosphere), and whether from the campus's own
    /// numbers (before `campus.sdf` comes, a stand-in's).
    light: Vec<Entity>,
    lit_by_campus: bool,
    /// The lawn and the Christmas lights, once every shape is in.
    finished: bool,
    /// The road paint drawn (or none came).
    painted: bool,
    /// The stop signs drawn.
    signs: bool,
    /// Shapes drawn, and left out (a file missing or unreadable).
    pub drawn: usize,
    pub left_out: usize,
    /// The season, from `#season=` or the date.
    pub season: Season,
    /// Streamed: each scene chunk's entities, to take away when it is let go.
    chunks: BTreeMap<(i32, i32), Vec<Entity>>,
    /// Scene chunks drawn so far (the status line).
    pub chunks_drawn: u64,
    /// The map's start drawn (a new `rev` starts it again).
    generation: u64,
    /// The time of day lit (`overlay::SunChoice::version`): the slider lights it again.
    sun_version: u64,
}

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        let season = overlay::page_value("season")
            .and_then(|s| s.parse::<SeasonChoice>().ok())
            .unwrap_or_default()
            .on(overlay::month_day());
        app.insert_resource(Scene {
            season,
            ..default()
        })
        .add_plugins(world_look::WaterPlugin)
        .add_plugins(world_look::FacadePlugin)
        .add_plugins(world_look::PaintPlugin)
        .add_plugins(crate::lamps::LampsPlugin)
        .add_systems(Update, (sync_scene, twinkle, report));
        #[cfg(feature = "webgpu")]
        if overlay::page_value("grass").as_deref() != Some("off") {
            app.add_plugins(world_look::grass::plugins(
                world_look::grass::browser_settings(),
            ))
            .insert_resource(world_look::grass::wind());
        }
    }
}

/// Carleton's light before `campus.sdf` comes (its numbers, as Ravensim reads them).
fn stand_in() -> SimWorld {
    SimWorld {
        sky: Rgb::new(0.62, 0.76, 0.92),
        ambient: camera_core::core_world::LIGHT * 0.55,
        sun: Some(camera_core::Sun {
            direction: camera_core::Vec3::new(-0.5, 0.3, -0.8),
            strength: camera_core::core_world::LIGHT * 0.92,
        }),
        shapes: Vec::new(),
        car: Vec::new(),
        markings: Vec::new(),
    }
}

impl Scene {
    /// What the campus hangs under (ROS's axes turned into Bevy's), once made.
    #[must_use]
    pub fn root(&self) -> Option<Entity> {
        self.root
    }
}

/// The world's light once the sky is known, then each shape as its files come.
pub fn sync_scene(world: &mut World) {
    let Some(sky) = world.resource::<overlay::SkyNow>().0 else {
        return;
    };
    world.resource_scope::<Scene, _>(|world, mut scene| {
        world.resource_scope::<Model, _>(|world, mut model| {
            step(world, &mut scene, &mut model.0, sky);
        });
    });
}

fn step(world: &mut World, scene: &mut Scene, model: &mut world_view::view::ViewModel, sky: Sky) {
    // A new rev: everything drawn of the map goes, and it is drawn again.
    if scene.generation != model.changes.generation {
        scene.generation = model.changes.generation;
        if let Some(root) = scene.root.take() {
            if let Ok(e) = world.get_entity_mut(root) {
                e.despawn();
            }
        }
        *scene = Scene {
            season: scene.season,
            generation: scene.generation,
            chunks_drawn: scene.chunks_drawn,
            ..Scene::default()
        };
    }
    // Chunks let go: their entities go.
    for key in std::mem::take(&mut model.scene_gone) {
        for e in scene.chunks.remove(&key).unwrap_or_default() {
            if let Ok(e) = world.get_entity_mut(e) {
                e.despawn();
            }
        }
    }
    let root = *scene.root.get_or_insert_with(|| {
        world
            .spawn((
                Transform::from_rotation(TURN),
                Visibility::default(),
                Name::new("the campus"),
            ))
            .id()
    });
    // The light: a stand-in's at once, the campus's own when it comes; the sun where it
    // is over Carleton (now, or #sun=).
    let campus = model.scene.as_ref();
    let sun = world.resource::<overlay::SunChoice>().clone();
    if scene.light.is_empty()
        || (campus.is_some() && !scene.lit_by_campus)
        || scene.sun_version != sun.version
    {
        scene.sun_version = sun.version;
        for e in scene.light.drain(..) {
            if let Ok(e) = world.get_entity_mut(e) {
                e.despawn();
            }
        }
        let lit = sun.position().light(campus.unwrap_or(&stand_in()));
        let cameras: Vec<Entity> = world
            .query_filtered::<Entity, With<overlay::WorldCamera>>()
            .iter(world)
            .collect();
        let shadows = Shadows::browser(cfg!(feature = "webgl2"));
        let look = LightLook {
            pretty: true,
            season: scene.season,
            sky,
            shadows: &shadows,
        };
        let place = LightPlace {
            cameras: &cameras,
            rotation: TURN,
            layers: RenderLayers::from_layers(&[MODEL, SHARED]),
            root: Some(root),
        };
        scene.light = world_look::spawn_light(world, &lit, look, place);
        scene.lit_by_campus = campus.is_some();
    }
    // A copy: the drawing below changes the model (33 shapes, cheap).
    let Some(campus) = model.scene.clone() else {
        return;
    };
    // The road paint first (lanes.yaml, asked for with campus.sdf): whether it came says
    // whether the campus's own paint shapes are drawn.
    let Some(markings) = model.markings.as_ref() else {
        return;
    };
    let lane_paint = !markings.is_empty();
    if lane_paint && !scene.painted {
        world_look::markings::spawn(world, markings, &RenderLayers::layer(MODEL), Some(root));
    }
    scene.painted = true;
    // The stop signs, where Ravensim's bodies are (campus.sdf's model://stop_sign).
    if !scene.signs && !model.stop_signs.is_empty() {
        world_look::signs::spawn(
            world,
            &model.stop_signs,
            &RenderLayers::layer(MODEL),
            Some(root),
        );
        scene.signs = true;
    }
    // Streamed: the shapes cut into chunks aren't drawn whole.
    let cut: Vec<usize> = (0..campus.shapes.len())
        .filter(|&i| !model.drawn.contains(&i) && model.chunked(&campus.shapes[i]))
        .collect();
    model.drawn.extend(cut);
    let streamed = matches!(model.source, world_view::view::Source::Maps(_));
    if streamed && draw_a_chunk(world, scene, model, root, lane_paint) {
        return;
    }
    // One shape a frame: the first in the load order whose files are in.
    let ready = model
        .load_order()
        .into_iter()
        .find(|&i| !model.drawn.contains(&i) && model.shape_ready(&campus.shapes[i]));
    if let Some(i) = ready {
        let shape = &campus.shapes[i];
        model.drawn.insert(i);
        if model.shape_missing(shape) {
            scene.left_out += 1;
            return;
        }
        // Bumps from the pictures (their own _n.png only with #bumps: 33 MB more).
        let dressing = Dressing {
            graphics: Graphics::Pretty,
            season: scene.season,
            derive_bumps: true,
            lane_paint,
        };
        match world_look::spawn_shape(
            world,
            shape,
            RenderLayers::layer(MODEL),
            Some(root),
            dressing,
            &model.scene_files,
        ) {
            Ok(_) => scene.drawn += 1,
            Err(e) => {
                scene.left_out += 1;
                model.errors.push(e.to_string());
            }
        }
        // The files no shape still needs go at once, not at the end: the browser's memory
        // (Safari ended the page at 1 GB, 5 Dec). The lawn's and the lights' meshes stay.
        // Streamed, the pictures stay: the next chunk may need them.
        let season = scene.season;
        if !streamed {
            for path in model.files_done_with(&model.drawn, |s| read_at_the_end(s, season)) {
                model.scene_files.remove(&path);
            }
        }
        return;
    }
    if model.drawn.len() < campus.shapes.len() || scene.finished {
        return;
    }
    scene.finished = true;
    // Only what came: a shape whose files didn't (or the paint the lane map's replaced) is
    // left out of the lawn and the lights.
    let present = SimWorld {
        shapes: campus
            .shapes
            .iter()
            .filter(|s| !model.shape_missing(s) && !model.painted_over(s) && !model.chunked(s))
            .cloned()
            .collect(),
        ..campus.clone()
    };
    if scene.season == Season::Christmas {
        world.insert_resource(christmas::Lights::default());
        if let Err(e) = christmas::spawn(
            world,
            &present,
            root,
            &RenderLayers::layer(MODEL),
            &model.scene_files,
        ) {
            model.errors.push(e.to_string());
        }
    }
    #[cfg(feature = "webgpu")]
    if overlay::page_value("grass").as_deref() != Some("off") {
        lawn(
            world,
            &present,
            scene.season,
            &model.scene_files,
            &mut model.errors,
        );
    }
    // Drawn: the bytes can go (streamed, the pictures stay for the chunks to come).
    if !streamed {
        model.scene_files.clear();
    }
}

/// A scene chunk's files: the pictures fetched, and its parts' meshes, already read.
struct ChunkFiles<'a> {
    pictures: &'a BTreeMap<PathBuf, Vec<u8>>,
    meshes: BTreeMap<PathBuf, TriMesh>,
}

impl world_look::Files for ChunkFiles<'_> {
    fn bytes(&self, path: &Path) -> Result<Cow<'_, [u8]>, String> {
        self.pictures.bytes(path)
    }

    fn mesh(&self, path: &Path) -> Option<TriMesh> {
        self.meshes.get(path).cloned()
    }
}

/// A part's triangles as a soup, as an OBJ reads (three corners each; OBJ's own picture
/// coordinates and linear corner colours).
fn soup(part: &Part) -> TriMesh {
    let corner = |i: &u32| *i as usize;
    let at = |v: &[[f32; 3]]| part.indices.iter().map(|i| v[corner(i)]).collect();
    TriMesh {
        positions: at(&part.positions),
        normals: at(&part.normals),
        uvs: part.uvs.as_ref().map_or_else(
            || vec![[0.0, 0.0]; part.indices.len()],
            |uv| part.indices.iter().map(|i| uv[corner(i)]).collect(),
        ),
        colours: part.colours.as_ref().map_or_else(Vec::new, |c| {
            part.indices
                .iter()
                .map(|i| {
                    let [r, g, b, _] = c[corner(i)];
                    [r, g, b].map(|v| f32::from(v) / 255.0)
                })
                .collect()
        }),
    }
}

/// A chunk's world: each part as its shape in `campus.sdf` (a name it doesn't know: a
/// plain shape in the part's own colour), at the chunk's corner, its mesh the part's.
fn chunk_world(
    model: &world_view::view::ViewModel,
    chunk: &SceneChunk,
) -> (SimWorld, BTreeMap<PathBuf, TriMesh>) {
    let mut meshes = BTreeMap::new();
    let mut shapes = Vec::new();
    for (n, part) in chunk.parts.iter().enumerate() {
        let file = PathBuf::from(format!("scene/{}_{}/{n}", chunk.key.i, chunk.key.j));
        let mut shape = model
            .shape_named(&part.material.name)
            .cloned()
            .unwrap_or_else(|| {
                let [r, g, b, _] = part.material.rgba;
                let c = |v: u8| (f32::from(v) / 255.0).powf(2.2);
                camera_core::Shape {
                    name: part.material.name.clone(),
                    geometry: camera_core::Geometry::Plane { x: 1.0, y: 1.0 },
                    pose: camera_core::Pose::planar(0.0, 0.0, 0.0),
                    look: camera_core::Look::colour(c(r), c(g), c(b)),
                }
            });
        shape.pose = camera_core::Pose::planar(chunk.origin.x, chunk.origin.y, 0.0);
        shape.geometry = camera_core::Geometry::Mesh {
            file: file.clone(),
            scale: [1.0; 3],
        };
        meshes.insert(file, soup(part));
        shapes.push(shape);
    }
    let campus = model.scene.clone().unwrap_or_else(stand_in);
    (
        SimWorld {
            shapes,
            car: Vec::new(),
            markings: Vec::new(),
            ..campus
        },
        meshes,
    )
}

/// Streamed: the nearest scene chunk whose pictures are in, drawn (its parts, its
/// Christmas lights, its grass blades). Whether one was.
fn draw_a_chunk(
    world: &mut World,
    scene: &mut Scene,
    model: &mut world_view::view::ViewModel,
    root: Entity,
    lane_paint: bool,
) -> bool {
    let size = model.grid.map_or(64.0, |g| g.size);
    let [fx, fy] = model.focus.at;
    let next = model
        .scene_chunks
        .iter()
        .filter(|(_, c)| model.chunk_ready(c))
        .min_by(|a, b| {
            let d =
                |c: &SceneChunk| (c.origin.x + size / 2.0 - fx).hypot(c.origin.y + size / 2.0 - fy);
            d(a.1).total_cmp(&d(b.1))
        })
        .map(|(k, _)| *k);
    let Some(key) = next else {
        return false;
    };
    let Some(chunk) = model.scene_chunks.remove(&key) else {
        return false;
    };
    let (present, meshes) = chunk_world(model, &chunk);
    let files = ChunkFiles {
        pictures: &model.scene_files,
        meshes,
    };
    let dressing = Dressing {
        graphics: Graphics::Pretty,
        season: scene.season,
        derive_bumps: true,
        lane_paint,
    };
    let mut entities = Vec::new();
    for shape in &present.shapes {
        match world_look::spawn_shape(
            world,
            shape,
            RenderLayers::layer(MODEL),
            Some(root),
            dressing,
            &files,
        ) {
            Ok(e) => entities.push(e),
            Err(e) => model.errors.push(e.to_string()),
        }
    }
    if scene.season == Season::Christmas {
        if !world.contains_resource::<christmas::Lights>() {
            world.insert_resource(christmas::Lights::default());
        }
        match christmas::spawn(world, &present, root, &RenderLayers::layer(MODEL), &files) {
            Ok(lights) => entities.extend(lights),
            Err(e) => model.errors.push(e.to_string()),
        }
    }
    #[cfg(feature = "webgpu")]
    if overlay::page_value("grass").as_deref() != Some("off") {
        use camera_core::lawn::{Lawn, LawnError};
        let lawn = Lawn::of_with(&present, 1.0, |path| {
            world_look::material::read_obj(path, &files).map_err(|e| LawnError::Mesh(e.to_string()))
        });
        match lawn {
            Ok(Some(lawn)) => {
                entities.push(world_look::grass::spawn_field(world, &lawn, scene.season))
            }
            Ok(None) => {}
            Err(e) => model.errors.push(e.to_string()),
        }
    }
    scene.chunks.insert(key, entities);
    scene.chunks_drawn += 1;
    model.scene_drawn.insert(key);
    true
}

/// Whether a shape's mesh is read again once every shape is drawn: the lawn reads every
/// mesh it grows on or keeps clear of (WebGPU, grass on); the Christmas lights the trees'
/// crowns and the kerbs (`world_look::christmas`).
fn read_at_the_end(shape: &camera_core::Shape, season: Season) -> bool {
    use camera_core::lawn::Role;
    let lawn = cfg!(feature = "webgpu") && overlay::page_value("grass").as_deref() != Some("off");
    let christmas = season == Season::Christmas
        && (Role::of(&shape.name, &shape.look) == Role::Skip
            || camera_core::winter::is_kerb(&shape.name));
    lawn || christmas
}

/// The grass blades over the lawn (WebGPU: bevy_grass's compute shaders). Cells of 1 m,
/// not Ravensim's 0.5 m: a quarter of the memory and the time in a browser.
#[cfg(feature = "webgpu")]
fn lawn(
    world: &mut World,
    present: &SimWorld,
    season: Season,
    files: &std::collections::BTreeMap<std::path::PathBuf, Vec<u8>>,
    errors: &mut Vec<String>,
) {
    use camera_core::lawn::{Lawn, LawnError};
    let lawn = Lawn::of_with(present, 1.0, |path| {
        world_look::material::read_obj(path, files).map_err(|e| LawnError::Mesh(e.to_string()))
    });
    match lawn {
        Ok(Some(lawn)) => {
            world_look::grass::spawn_field(world, &lawn, season);
        }
        Ok(None) => {}
        Err(e) => errors.push(e.to_string()),
    }
}

/// How far the campus has loaded, to the page's loading screen: four times a second until
/// it is all in (or no campus is served), then once more.
fn report(
    model: Res<Model>,
    scene: Res<Scene>,
    sun: Res<overlay::SunChoice>,
    time: Res<Time<Real>>,
    mut last: Local<Option<f64>>,
    mut over: Local<bool>,
    mut sun_seen: Local<u64>,
) {
    let now = time.elapsed_secs_f64();
    // The time of day moved: the night notice is said again.
    if std::mem::replace(&mut *sun_seen, sun.version) != sun.version {
        *over = false;
    }
    if *over || last.is_some_and(|t| now - t < 0.25) {
        return;
    }
    *last = Some(now);
    let mut progress = model.0.progress(&model.0.drawn, scene.finished);
    // Below civil twilight: say why the world is dark (the lamps and the moon only).
    progress.night = sun.position().elevation.to_degrees() < -6.0;
    *over = progress.done || progress.no_campus.is_some();
    overlay::call_page("aavProgress", &progress.to_json());
}

/// The Christmas lights' slow twinkle, on the page's clock.
fn twinkle(world: &mut World) {
    if world.resource::<Scene>().season != Season::Christmas {
        return;
    }
    let now = world.resource::<Time<Real>>().elapsed_secs_f64();
    christmas::twinkle(world, now);
}
