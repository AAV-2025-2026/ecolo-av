//! Christmas on the campus (`season:=christmas`, Ben's idea, 29 Nov), in Bevy.
//!
//! | Part | How |
//! |---|---|
//! | snow on the grass and the roofs | their material turns snow-white, its bumps kept ([`snowy`], `material::spawn_shape`); the blades turn frosted (bevy_grass's frosted meadow, `grass`) |
//! | snow on the trees | a copy of each crown's upward faces, lifted 4 cm, in snow (`camera_core::season::snow_caps`) |
//! | lights on the trees | a string wound round each crown: small glowing bulbs in five colours, merged into one mesh per 64 m tile, colour and twinkle group, so far tiles are culled |
//! | the twinkle | three groups out of step, slow ([`twinkle`]): on the pictures' sim time in Ravensim, the same picture every run |
//!
//! Only with `graphics:=pretty`. The rays never see any of it.

use std::collections::BTreeMap;

use bevy::{
    asset::RenderAssetUsages,
    camera::visibility::RenderLayers,
    light::NotShadowCaster,
    mesh::{Indices, PrimitiveTopology},
    prelude::*,
};
use camera_core::{
    lawn::Role,
    season::{self, BulbColour, Crown, PHASES},
    Geometry, Shape, SimWorld,
};

use crate::material::{read_obj, transform, SNOW};
use crate::{Files, LookError};

/// A bulb's size (m across the middle).
const BULB_RADIUS: f32 = 0.08;
/// The tiles bulbs are merged in (m).
const TILE: f64 = 64.0;
/// A bulb at full twinkle: its colour a little past full, so its own channel saturates
/// (much more washes every colour to white). Bevy does not scale emissive light by the
/// exposure (`emissive_exposure_weight` 0).
const GLOW: f32 = 1.5;

/// Whether a shape wears snow: the grass and the roofs.
#[must_use]
pub fn snowy(shape: &Shape) -> bool {
    let own = shape
        .name
        .rsplit('/')
        .find(|p| !p.is_empty() && *p != "visual")
        .unwrap_or("")
        .to_ascii_lowercase();
    Role::of(&shape.name, &shape.look) == Role::Lawn || own.contains("roof")
}

/// The bulbs' materials, one per colour and twinkle group, to twinkle each picture.
#[derive(Resource, Default)]
pub struct Lights(Vec<(Handle<StandardMaterial>, BulbColour, u8)>);

/// Spawns the trees' snow and lights under `root` on `layers`, the crowns' meshes from
/// `files`; returns every entity.
///
/// # Errors
///
/// [`LookError::Mesh`] if a crown's mesh can't be read.
pub fn spawn(
    ecs: &mut World,
    world: &SimWorld,
    root: Entity,
    layers: &RenderLayers,
    files: &dyn Files,
) -> Result<Vec<Entity>, LookError> {
    let mut out = Vec::new();
    let mut crowns: Vec<Crown> = Vec::new();
    let snow = ecs
        .resource_mut::<Assets<StandardMaterial>>()
        .add(StandardMaterial {
            base_color: Color::linear_rgb(SNOW[0], SNOW[1], SNOW[2]),
            perceptual_roughness: 0.8,
            reflectance: 0.2,
            ..default()
        });
    for shape in &world.shapes {
        let Geometry::Mesh { ref file, scale } = shape.geometry else {
            continue;
        };
        if Role::of(&shape.name, &shape.look) != Role::Skip {
            continue;
        }
        let soup = read_obj(file, files)?.scaled(scale.map(|s| s as f32));
        // Up (the map's z) in the shape's own frame.
        let up = shape
            .pose
            .rotation
            .inverse()
            .apply(camera_core::Vec3::new(0.0, 0.0, 1.0));
        let caps = season::snow_caps(&soup.positions, [up.x as f32, up.y as f32, up.z as f32]);
        if !caps.is_empty() {
            let mesh = ecs.resource_mut::<Assets<Mesh>>().add(flat_mesh(&caps));
            out.push(
                ecs.spawn((
                    Mesh3d(mesh),
                    MeshMaterial3d(snow.clone()),
                    transform(&shape.pose),
                    layers.clone(),
                    ChildOf(root),
                    Name::new(format!("{}/snow", shape.name)),
                ))
                .id(),
            );
        }
        let in_map: Vec<[f32; 3]> = soup
            .positions
            .iter()
            .map(|p| {
                let w = shape.pose.apply(camera_core::Vec3::new(
                    f64::from(p[0]),
                    f64::from(p[1]),
                    f64::from(p[2]),
                ));
                [w.x as f32, w.y as f32, w.z as f32]
            })
            .collect();
        crowns.extend(season::crowns(&in_map));
    }
    out.extend(spawn_lights(ecs, &crowns, root, layers));
    Ok(out)
}

/// The bulbs, merged by tile, colour and twinkle group (sorted: the same meshes every run).
fn spawn_lights(
    ecs: &mut World,
    crowns: &[Crown],
    root: Entity,
    layers: &RenderLayers,
) -> Vec<Entity> {
    let mut groups: BTreeMap<(i64, i64, usize, u8), Vec<[f32; 3]>> = BTreeMap::new();
    for b in season::bulbs(crowns) {
        let colour = BulbColour::ALL
            .iter()
            .position(|c| *c == b.colour)
            .unwrap_or(0);
        let key = (
            (b.at[0] / TILE).floor() as i64,
            (b.at[1] / TILE).floor() as i64,
            colour,
            b.phase,
        );
        groups.entry(key).or_default().push(b.at.map(|v| v as f32));
    }
    ecs.init_resource::<Lights>();
    let materials: Vec<Vec<Handle<StandardMaterial>>> = BulbColour::ALL
        .iter()
        .map(|&colour| {
            (0..PHASES)
                .map(|phase| {
                    let handle = ecs
                        .resource_mut::<Assets<StandardMaterial>>()
                        .add(bulb_material(colour, season::twinkle(phase, 0.0)));
                    ecs.resource_mut::<Lights>()
                        .0
                        .push((handle.clone(), colour, phase));
                    handle
                })
                .collect()
        })
        .collect();
    groups
        .into_iter()
        .map(|((_, _, colour, phase), at)| {
            let mesh = ecs.resource_mut::<Assets<Mesh>>().add(bulbs_mesh(&at));
            ecs.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(materials[colour][usize::from(phase)].clone()),
                Transform::default(),
                layers.clone(),
                NotShadowCaster,
                ChildOf(root),
                Name::new("christmas lights"),
            ))
            .id()
        })
        .collect()
}

/// A bulb's glow at `strength` (0 to 1): its colour, as bright as the picture shows.
fn bulb_material(colour: BulbColour, strength: f32) -> StandardMaterial {
    let [r, g, b] = colour.rgb().map(|c| c * GLOW * strength);
    StandardMaterial {
        base_color: Color::BLACK,
        emissive: LinearRgba::rgb(r, g, b),
        perceptual_roughness: 0.4,
        ..default()
    }
}

/// Before a picture at time `stamp` (s): each group's glow.
pub fn twinkle(ecs: &mut World, stamp: f64) {
    let lights: Vec<_> = ecs
        .get_resource::<Lights>()
        .map(|l| l.0.clone())
        .unwrap_or_default();
    let mut materials = ecs.resource_mut::<Assets<StandardMaterial>>();
    for (handle, colour, phase) in lights {
        if let Some(mut m) = materials.get_mut(&handle) {
            *m = bulb_material(colour, season::twinkle(phase, stamp));
        }
    }
}

/// Triangles (three corners each) with each face's own normal.
fn flat_mesh(corners: &[[f32; 3]]) -> Mesh {
    let normals: Vec<[f32; 3]> = corners
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|&[a, b, c]| {
            let n = (Vec3::from(b) - Vec3::from(a))
                .cross(Vec3::from(c) - Vec3::from(a))
                .normalize_or(Vec3::Z);
            [n.to_array(); 3]
        })
        .collect();
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, corners.to_vec())
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
}

/// Each bulb a small eight-sided gem (an octahedron), in the map frame.
fn bulbs_mesh(at: &[[f32; 3]]) -> Mesh {
    const TIPS: [[f32; 3]; 6] = [
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -1.0],
    ];
    const FACES: [[u32; 3]; 8] = [
        [0, 2, 4],
        [2, 1, 4],
        [1, 3, 4],
        [3, 0, 4],
        [2, 0, 5],
        [1, 2, 5],
        [3, 1, 5],
        [0, 3, 5],
    ];
    let positions: Vec<[f32; 3]> = at
        .iter()
        .flat_map(|c| TIPS.map(|t| [0, 1, 2].map(|k| c[k] + t[k] * BULB_RADIUS)))
        .collect();
    let normals: Vec<[f32; 3]> = at.iter().flat_map(|_| TIPS).collect();
    let indices: Vec<u32> = (0..at.len() as u32)
        .flat_map(|i| FACES.iter().flat_map(move |f| f.map(|k| 6 * i + k)))
        .collect();
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_indices(Indices::U32(indices))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_bulb_is_a_gem_of_eight_faces() {
        let mesh = bulbs_mesh(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        assert_eq!(mesh.count_vertices(), 12);
        assert_eq!(mesh.indices().map_or(0, Indices::len), 2 * 8 * 3);
    }
}
