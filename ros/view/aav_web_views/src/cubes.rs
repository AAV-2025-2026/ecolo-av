//! The CUBES view (top right; Ben, 5 Dec: "the same camera angle at the top but show blue
//! cubes for ndt and orange wireframe cubes for dynamic objects"): the world view's own
//! camera, every frame, over what the car's map and lidar hold.
//!
//! | Drawn | From | Look |
//! |---|---|---|
//! | the map's static cells near where the views look | the map's `cells/` layer (`world_view::cells`), streamed with the chunks | blue cubes, lighter the higher; one mesh a chunk, the faces no neighbour hides |
//! | the lidar's cubes the map doesn't explain | the `voxels` frame (attached), each checked against the cells (`cells::dynamic`) | orange wireframes, one mesh |
//! | the voxel map: fine near the car, coarse far | the `voxel_map` frame (attached; `/perception/voxel_map/lod`), placed with the global pose | see-through cubes with outlines (`cells::lod_shell`; two meshes: the faces and the edges), each its own size (0.25, 0.5, 1, 2 m), blue, lighter the higher above the road, orange where not on the baked map (`/perception/voxel_map/new`); the road's own cubes fainter (SHOW GROUND hides them); SHOW VOXEL MAP hides it all |
//! | the things whose middle the map doesn't explain | the `things` frame | a box in its kind's colour (people yellow) |
//! | the road: its paint, every lane's centre and its way | `lanes.yaml` (`camera_core::paint`), as the world view's paint | light lines and paint over the dark ground; a chevron every 25 m along each lane |
//! | the lanes, the plan, the cars | shared with the world and the map | |
//!
//! A cube on a wall, a fence, a tree or a sign is the map's: blue, never orange, whatever
//! the tracker says of its cluster's speed (it gave walls 0.5 m/s and more as the car
//! drove past them: the 5 Dec screenshots).

use std::collections::BTreeMap;

use bevy::{
    asset::RenderAssetUsages, camera::visibility::RenderLayers, mesh::PrimitiveTopology, prelude::*,
};
use world_view::cells;

use crate::{Model, CUBES, TURN};

/// A lidar cube's side, m (aav_voxels_py').
const VOXEL: f32 = 0.25;

/// SHOW VOXEL MAP (the ATTACH panel's box, key V, or `#voxels` in the address): off by
/// default (Ben, 16 Dec: "I didn't see at any point where that was useful. Maybe when we
/// are driving the real car but not now").
#[derive(Resource)]
pub struct ShowVoxelMap(pub bool);

impl Default for ShowVoxelMap {
    fn default() -> Self {
        Self(crate::overlay::page_value("voxels").is_some())
    }
}

/// The voxel map's cubes on the road itself: hidden (Ben, 16 Dec: "not all the ground
/// stuff"); `#voxels=ground` in the address draws them, fainter.
#[derive(Resource)]
pub struct ShowGround(pub bool);

impl Default for ShowGround {
    fn default() -> Self {
        Self(crate::overlay::page_value("voxels").as_deref() == Some("ground"))
    }
}

/// Key V turns the voxel map on and off (Safari's clicks don't always reach the panel).
fn toggle_voxel_map(
    keys: Res<ButtonInput<KeyCode>>,
    mut contexts: bevy_egui::EguiContexts,
    mut show: ResMut<ShowVoxelMap>,
) {
    let typing = contexts
        .ctx_mut()
        .is_ok_and(|ctx| ctx.egui_wants_keyboard_input());
    if !typing && keys.just_pressed(KeyCode::KeyV) {
        show.0 = !show.0;
    }
}

/// What the cubes view has drawn of the voxel map: its entities (the faces, the edges),
/// the changes and switches they were built for, and their see-through material.
#[derive(Resource, Default)]
struct DrawnVoxelMap {
    entities: Vec<Entity>,
    built: Option<(u64, bool, bool)>,
    look: Option<Handle<StandardMaterial>>,
}

/// What the cubes view has drawn.
#[derive(Resource, Default)]
pub struct Drawn {
    /// Each chunk's cells mesh.
    chunks: BTreeMap<(i32, i32), Entity>,
    /// The orange wireframes' entity and the changes it was built for.
    wires: Option<Entity>,
    voxels: u64,
    cells: u64,
    /// The cells the wires were last checked against.
    wire_cells: u64,
    generation: u64,
    /// The materials: the cells' (vertex colours, lit by nothing but themselves) and the
    /// wires' (orange).
    looks: Option<(Handle<StandardMaterial>, Handle<StandardMaterial>)>,
    /// The road's mesh, and the map start it was built for.
    road: Option<(Entity, u64)>,
}

/// m between a lane's direction chevrons, and their size.
const ARROW_EVERY: f64 = 25.0;
const ARROW_SIZE: f64 = 1.2;

/// The things' boxes in the cubes view only.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct CubesGizmos;

pub struct CubesPlugin;

impl Plugin for CubesPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Drawn>()
            .init_resource::<ShowVoxelMap>()
            .init_resource::<ShowGround>()
            .init_resource::<DrawnVoxelMap>()
            .init_gizmo_group::<CubesGizmos>()
            .add_systems(Startup, setup)
            .add_systems(
                Update,
                (
                    sync_cells,
                    sync_wires,
                    toggle_voxel_map,
                    sync_voxel_map,
                    draw_things,
                    sync_road,
                ),
            );
    }
}

fn setup(
    mut drawn: ResMut<Drawn>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut gizmos: ResMut<GizmoConfigStore>,
) {
    let (config, _) = gizmos.config_mut::<CubesGizmos>();
    config.render_layers = RenderLayers::layer(CUBES);
    config.line.width = 2.0;
    let cells = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        unlit: true,
        ..default()
    });
    let wires = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.55, 0.1),
        unlit: true,
        ..default()
    });
    drawn.looks = Some((cells, wires));
}

/// Each chunk of cells come: one mesh; let go: its entity goes.
fn sync_cells(
    mut commands: Commands,
    mut model: ResMut<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    let model = &mut model.0;
    if drawn.generation != model.changes.generation {
        drawn.generation = model.changes.generation;
        for (_, e) in std::mem::take(&mut drawn.chunks) {
            commands.entity(e).despawn();
        }
    }
    if drawn.cells == model.changes.cells {
        return;
    }
    drawn.cells = model.changes.cells;
    for key in std::mem::take(&mut model.cells_gone) {
        if let Some(e) = drawn.chunks.remove(&key) {
            commands.entity(e).despawn();
        }
    }
    let Some((look, _)) = drawn.looks.clone() else {
        return;
    };
    for key in std::mem::take(&mut model.cells_new) {
        let Some(chunk) = model.cells.chunk(key) else {
            continue;
        };
        let (positions, normals, colours) = cells::faces(&model.cells, chunk);
        if positions.is_empty() {
            continue;
        }
        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours);
        if let Some(old) = drawn.chunks.remove(&key) {
            commands.entity(old).despawn();
        }
        let e = commands
            .spawn((
                Mesh3d(meshes.add(mesh)),
                MeshMaterial3d(look.clone()),
                Transform::from_rotation(TURN),
                RenderLayers::layer(CUBES),
            ))
            .id();
        drawn.chunks.insert(key, e);
    }
}

/// The lidar's cubes the map doesn't explain, as orange wireframes: rebuilt when the
/// voxels or the cells change.
fn sync_wires(
    mut commands: Commands,
    model: Res<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut said: Local<usize>,
) {
    let m = &model.0;
    if drawn.voxels == m.changes.voxels && drawn.wire_cells == m.changes.cells {
        return;
    }
    drawn.voxels = m.changes.voxels;
    drawn.wire_cells = m.changes.cells;
    let moving: Vec<[f32; 3]> = cells::dynamic(&m.cells, m.voxels.iter().map(|v| v.at)).collect();
    if *said != moving.len() {
        *said = moving.len();
        crate::set_page(
            "aavCubes",
            &format!(
                "{{\"voxels\":{},\"dynamic\":{},\"cells\":{},\"cell_chunks\":{}}}",
                m.voxels.len(),
                moving.len(),
                m.cells.len(),
                drawn.chunks.len()
            ),
        );
    }
    let lines = cells::wire_cubes(moving, VOXEL * 0.95);
    let mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, lines);
    if let Some(old) = drawn.wires.take() {
        commands.entity(old).despawn();
    }
    let Some((_, look)) = drawn.looks.clone() else {
        return;
    };
    drawn.wires = Some(
        commands
            .spawn((
                Mesh3d(meshes.add(mesh)),
                MeshMaterial3d(look),
                Transform::from_rotation(TURN),
                RenderLayers::layer(CUBES),
            ))
            .id(),
    );
}

/// The voxel map's cubes, each its own size, see-through and outlined, blue by its height
/// above the road (`cells::lod_shell`): rebuilt when a new `voxel_map` frame comes or a
/// switch turns; none while SHOW VOXEL MAP is off, the road's own none while SHOW GROUND is.
/// What the baked map doesn't explain (the frame's `new`: `/perception/voxel_map/new`, with
/// a baked background) orange, as the lidar's cubes.
fn sync_voxel_map(
    mut commands: Commands,
    model: Res<Model>,
    show: Res<ShowVoxelMap>,
    ground: Res<ShowGround>,
    mut drawn: ResMut<DrawnVoxelMap>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let now = (model.0.changes.voxel_map, show.0, ground.0);
    if drawn.built == Some(now) {
        return;
    }
    drawn.built = Some(now);
    for old in std::mem::take(&mut drawn.entities) {
        commands.entity(old).despawn();
    }
    let cubes = &model.0.voxel_map;
    if !show.0 || cubes.is_empty() {
        return;
    }
    let shell = cells::lod_shell(
        cubes.iter().map(|v| cells::LodCube {
            at: v.at,
            size: v.size,
            ground: v.ground,
            new: v.new,
        }),
        ground.0,
    );
    crate::set_page(
        "aavVoxelMap",
        &format!(
            "{{\"things\":{},\"new\":{},\"ground\":{},\"ground_hidden\":{}}}",
            shell.things, shell.new, shell.ground, shell.ground_hidden
        ),
    );
    let (positions, normals, colours) = shell.fill;
    let faces = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours);
    let edges = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, shell.edges)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, shell.edge_colours);
    // See-through: the vertex colours' alpha, blended; no depth written, so the cubes
    // behind show through the ones in front.
    let look = drawn
        .look
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::WHITE,
                unlit: true,
                alpha_mode: AlphaMode::Blend,
                ..default()
            })
        })
        .clone();
    for mesh in [faces, edges] {
        let e = commands
            .spawn((
                Mesh3d(meshes.add(mesh)),
                MeshMaterial3d(look.clone()),
                Transform::from_rotation(TURN),
                RenderLayers::layer(CUBES),
            ))
            .id();
        drawn.entities.push(e);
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

/// The things the map doesn't explain (their middle, at knee height, not by a static
/// cell): a box each, in the cubes view only. A wall's or a sign's cluster is the map's.
fn draw_things(model: Res<Model>, mut gizmos: Gizmos<CubesGizmos>) {
    let m = &model.0;
    for t in &m.things {
        let (x, y) = (t.x as f32, t.y as f32);
        let explained = [0.5, 1.5, 2.5]
            .into_iter()
            .any(|z| m.cells.explains([x, y, z]));
        if explained {
            continue;
        }
        gizmos.cube(
            Transform::from_rotation(TURN)
                * Transform::from_xyz(x, y, 0.8)
                    .with_rotation(Quat::from_rotation_z(t.yaw as f32))
                    .with_scale(Vec3::new(t.l.max(0.2) as f32, t.w.max(0.2) as f32, 1.6)),
            kind_colour(&t.kind),
        );
    }
}

/// The road information in the cubes view (Ben, 5 Dec: "it would be good to have all the
/// road markings and stuff in the top right debug window"): the paint as light shapes,
/// each lane's centre as a faint line and a chevron every [`ARROW_EVERY`] m its traffic's
/// way. Built once, when `lanes.yaml` has come (again after a new map start). The stop
/// lines are paint; the lane edges and kerbs are the shared lane lines.
fn sync_road(
    mut commands: Commands,
    model: Res<Model>,
    mut drawn: ResMut<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    use camera_core::paint::{self, PaintColour};
    let m = &model.0;
    let generation = m.changes.generation;
    let Some(marks) = m.markings.as_ref() else {
        return;
    };
    if drawn.road.is_some_and(|(_, g)| g == generation) {
        return;
    }
    if let Some((old, _)) = drawn.road.take() {
        commands.entity(old).despawn();
    }
    // Paint: brighter than the world's worn paint, it reads over the dark ground.
    let mut tri_at = Vec::new();
    let mut tri_colour = Vec::new();
    for (colour, rgba) in [
        (PaintColour::White, [0.85, 0.85, 0.85, 1.0]),
        (PaintColour::Yellow, [0.95, 0.75, 0.2, 1.0]),
    ] {
        let t = paint::triangles(marks, colour, 0.04);
        tri_colour.extend(std::iter::repeat_n(rgba, t.len()));
        tri_at.extend(t);
    }
    let normals = vec![[0.0f32, 0.0, 1.0]; tri_at.len()];
    let paint_mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, tri_at)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, tri_colour);
    // Lane centres and their chevrons, as lines.
    let centre = [0.35, 0.55, 0.7, 1.0];
    let arrow = [0.55, 0.8, 0.95, 1.0];
    let (mut at, mut colour) = (Vec::<[f32; 3]>::new(), Vec::<[f32; 4]>::new());
    let p = |q: [f64; 2]| [q[0] as f32, q[1] as f32, 0.05];
    for lane in &m.lane_centres {
        for pair in lane.windows(2) {
            at.extend([p(pair[0]), p(pair[1])]);
            colour.extend([centre, centre]);
        }
        for (q, heading) in paint::along(lane, ARROW_EVERY) {
            let (s, c) = heading.sin_cos();
            let tip = [q[0] + c * ARROW_SIZE / 2.0, q[1] + s * ARROW_SIZE / 2.0];
            for side in [1.0, -1.0] {
                let back = [
                    tip[0] - c * ARROW_SIZE - side * s * ARROW_SIZE * 0.6,
                    tip[1] - s * ARROW_SIZE + side * c * ARROW_SIZE * 0.6,
                ];
                at.extend([p(tip), p(back)]);
                colour.extend([arrow, arrow]);
            }
        }
    }
    let line_mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::RENDER_WORLD)
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, at)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colour);
    let look = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        unlit: true,
        ..default()
    });
    let root = commands
        .spawn((
            Transform::from_rotation(TURN),
            Visibility::default(),
            RenderLayers::layer(CUBES),
        ))
        .with_children(|road| {
            road.spawn((
                Mesh3d(meshes.add(paint_mesh)),
                MeshMaterial3d(look.clone()),
                RenderLayers::layer(CUBES),
            ));
            road.spawn((
                Mesh3d(meshes.add(line_mesh)),
                MeshMaterial3d(look),
                RenderLayers::layer(CUBES),
            ));
        })
        .id();
    drawn.road = Some((root, generation));
}
