//! The map's static cells and stop signs in the 3D view of the developer window and the
//! world sim (Ben, 5 Dec: "The map should know about the ndt cubes"), as the browser's
//! CUBES view draws them: blue cubes, lighter the higher, from the map's `cells/` layer
//! (`--chunks DIR`; [`crate::cells`]); and each stop sign of the world beside the chunks
//! (`DIR/../campus.sdf`, `model://stop_sign`) as a post and a red octagon, where
//! Ravensim's bodies are. Key Y turns them on and off (on).
//!
//! The scene lives in odom: the cells (map frame) hang under one entity moved from map to
//! odom each frame with the car's two poses.

use std::collections::BTreeMap;
use std::path::PathBuf;

use bevy::{asset::RenderAssetUsages, mesh::PrimitiveTopology, prelude::*};
use camera_core::stop_sign::{self, Placed};

use crate::cells::{self, StaticCells};
use crate::panels;

/// How far round the car the cells are drawn, m; how far it moves before they're looked
/// for again.
const REACH: f64 = 120.0;
const AGAIN_AFTER: f64 = 20.0;

/// What is drawn of the static map.
#[derive(Resource, Default)]
pub struct StaticDrawn {
    root: Option<Entity>,
    folder: Option<PathBuf>,
    cells: StaticCells,
    chunks: BTreeMap<(i32, i32), Entity>,
    looked_at: Option<[f64; 2]>,
    signs: Vec<Placed>,
    material: Option<Handle<StandardMaterial>>,
}

/// Loads and drops the chunks of cells round the car, and keeps them in odom.
pub fn sync_static(
    mut commands: Commands,
    state: Res<panels::UiState>,
    mut drawn: ResMut<StaticDrawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut roots: Query<(&mut Transform, &mut Visibility)>,
) {
    let world = &state.world;
    let (Some(grid), Some(folder)) = (world.chunks.as_ref(), world.chunk_folder.clone()) else {
        return;
    };
    if drawn.folder.as_ref() != Some(&folder) {
        drawn.folder = Some(folder.clone());
        drawn.signs = std::fs::read_to_string(folder.join("..").join("campus.sdf"))
            .map(|t| stop_sign::placed(&t))
            .unwrap_or_default();
        let corner = grid.corner(map_chunks::ChunkKey::new(0, 0));
        drawn.cells = StaticCells::new([corner.x, corner.y]);
    }
    let root = *drawn.root.get_or_insert_with(|| {
        commands
            .spawn((
                Transform::default(),
                Visibility::default(),
                Name::new("the static map"),
            ))
            .id()
    });
    // Map to odom: the car's map pose onto its odom pose.
    let (m, o) = (world.car_map, world.car_odom);
    let turn = (o.yaw - m.yaw) as f32;
    let rot = Quat::from_rotation_z(turn);
    let shift = Vec3::new(o.position.x as f32, o.position.y as f32, 0.0)
        - rot * Vec3::new(m.position.x as f32, m.position.y as f32, 0.0);
    if let Ok((mut t, mut seen)) = roots.get_mut(root) {
        *t = Transform::from_translation(shift).with_rotation(rot);
        let want = if state.layers.static_map {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
        if *seen != want {
            *seen = want;
        }
    }
    let car = [m.position.x, m.position.y];
    if drawn
        .looked_at
        .is_some_and(|at| (at[0] - car[0]).hypot(at[1] - car[1]) < AGAIN_AFTER)
    {
        return;
    }
    drawn.looked_at = Some(car);
    let material = drawn
        .material
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::WHITE,
                unlit: true,
                ..default()
            })
        })
        .clone();
    let near: Vec<(i32, i32)> = {
        let size = grid.size();
        let corner = grid.corner(map_chunks::ChunkKey::new(0, 0));
        let n = (REACH / size).ceil() as i32;
        let here = (
            ((car[0] - corner.x) / size).floor() as i32,
            ((car[1] - corner.y) / size).floor() as i32,
        );
        (-n..=n)
            .flat_map(|di| (-n..=n).map(move |dj| (here.0 + di, here.1 + dj)))
            .collect()
    };
    let gone: Vec<(i32, i32)> = drawn
        .chunks
        .keys()
        .copied()
        .filter(|k| !near.contains(k))
        .collect();
    for k in gone {
        drawn.cells.let_go(k);
        if let Some(e) = drawn.chunks.remove(&k) {
            commands.entity(e).despawn();
        }
    }
    let mut new = Vec::new();
    for k in near {
        if drawn.chunks.contains_key(&k) {
            continue;
        }
        let path = folder.join("cells").join(format!("{}_{}.bin", k.0, k.1));
        let Ok(bytes) = std::fs::read(&path) else {
            continue;
        };
        if let Ok(chunk) = cells::read(&bytes, k, grid.size()) {
            drawn.cells.insert(k, chunk);
            new.push(k);
        }
    }
    for k in new {
        let Some(chunk) = drawn.cells.chunk(k) else {
            continue;
        };
        let (p, n, c) = cells::faces(&drawn.cells, chunk);
        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, p)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, n)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, c);
        let e = commands
            .spawn((
                Mesh3d(meshes.add(mesh)),
                MeshMaterial3d(material.clone()),
                Transform::default(),
                ChildOf(root),
            ))
            .id();
        drawn.chunks.insert(k, e);
    }
}

/// The stop signs near the car: a post and a red octagon each (odom), facing the traffic.
pub fn draw_signs(state: Res<panels::UiState>, drawn: Res<StaticDrawn>, mut gizmos: Gizmos) {
    if !state.layers.static_map || drawn.signs.is_empty() {
        return;
    }
    let world = &state.world;
    let car = world.car_map.position;
    for sign in drawn
        .signs
        .iter()
        .filter(|s| (s.x - car.x).hypot(s.y - car.y) < REACH)
    {
        let odom = |p: [f32; 3]| {
            let (s, c) = (sign.yaw as f32).sin_cos();
            let at = [
                sign.x as f32 + p[0] * c - p[1] * s,
                sign.y as f32 + p[0] * s + p[1] * c,
            ];
            let o = crate::feed::odom_to_map(at, world.car_map, world.car_odom);
            Vec3::new(o.x as f32, o.y as f32, p[2])
        };
        let grey = Color::srgb(0.6, 0.6, 0.62);
        gizmos.line(
            odom([stop_sign::POST_X, 0.0, 0.0]),
            odom([stop_sign::POST_X, 0.0, stop_sign::POST_HEIGHT]),
            grey,
        );
        let ring = stop_sign::plate_corners();
        let red = Color::srgb(0.9, 0.08, 0.08);
        for k in 0..ring.len() {
            gizmos.line(odom(ring[k]), odom(ring[(k + 1) % ring.len()]), red);
        }
    }
}
