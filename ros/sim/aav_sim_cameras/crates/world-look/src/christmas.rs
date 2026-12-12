//! Christmas on the campus (`season:=christmas`, Ben's idea, 29 Nov), in Bevy: winter
//! (Ben, 5 Dec: "snow and grass and stuff").
//!
//! | Part | How |
//! |---|---|
//! | each surface | `camera_core::winter::Dress`, in `material::spawn_shape`: snow over the grass with some green showing, white roofs, roads and kerbs cleared and wet; the blades frosted (`grass`) |
//! | the trees | each crown (`camera_core::season::crowns`) drawn again: three in ten evergreen (tiers of needles, snow on each tier's top), the rest bare (a leader and forked limbs) (`camera_core::winter`) |
//! | snow banks | a ploughed ridge along every kerb (`camera_core::winter::snow_banks`) |
//! | lights on the trees | a string wound round each crown (up an evergreen's cone): small glowing bulbs in five colours, merged into one mesh per 128 m tile and twinkle group (the colours in the mesh), drawn within 150 m of a camera |
//! | the twinkle | three groups out of step, slow ([`twinkle`]): on the pictures' sim time in Ravensim, the same picture every run |
//!
//! Only with `graphics:=pretty`. The rays never see any of it.

use std::collections::BTreeMap;

use bevy::{
    asset::RenderAssetUsages,
    camera::visibility::{RenderLayers, VisibilityRange},
    light::NotShadowCaster,
    mesh::{Indices, PrimitiveTopology},
    prelude::*,
};
use camera_core::{
    lawn::Role,
    season::{self, BulbColour, Crown, PHASES},
    winter, Geometry, SimWorld,
};

use crate::material::{read_obj, SNOW};
use crate::{Files, LookError};

/// A bulb's size (m across the middle).
const BULB_RADIUS: f32 = 0.08;
/// The tiles bulbs and winter's shapes are merged in (m).
const TILE: f64 = 64.0;
/// A bulb at full twinkle: its colour a little past full, so its own channel saturates
/// (much more washes every colour to white). Bevy does not scale emissive light by the
/// exposure (`emissive_exposure_weight` 0).
const GLOW: f32 = 1.5;
/// m from a camera the bulbs are drawn: past it each is under a pixel.
const BULBS_REACH: f32 = 150.0;
/// m: the tiles the bulbs are merged in.
const LIGHTS_TILE: f64 = 128.0;
/// m from a camera the bare trees' limbs are drawn: thin, a pixel or less past it.
const LIMBS_REACH: f32 = 220.0;
/// m from a camera the snow banks are drawn.
const BANKS_REACH: f32 = 220.0;

/// Drawn within `reach` m of a camera (by the tile's box). Cut off, not faded: Bevy's
/// dithered fade held WebGL2 at 3 fps (5 Dec).
fn within(reach: f32) -> VisibilityRange {
    VisibilityRange {
        start_margin: 0.0..0.0,
        end_margin: reach..reach,
        use_aabb: true,
    }
}

/// Evergreen needles (linear): a dark blue-green.
const NEEDLES: [f32; 3] = [0.025, 0.06, 0.03];
/// Bare winter wood (linear): grey-brown.
const WOOD: [f32; 3] = [0.10, 0.085, 0.07];

/// A bulb: where, and its colour.
type Bulb = ([f32; 3], BulbColour);

/// The bulbs' materials, one per colour and twinkle group, to twinkle each picture.
#[derive(Resource, Default)]
pub struct Lights(Vec<(Handle<StandardMaterial>, u8)>);

/// Spawns winter's trees, snow banks and lights under `root` on `layers`, the crowns' and
/// kerbs' meshes from `files`; returns every entity.
///
/// # Errors
///
/// [`LookError::Mesh`] if a crown's or a kerb's mesh can't be read.
pub fn spawn(
    ecs: &mut World,
    world: &SimWorld,
    root: Entity,
    layers: &RenderLayers,
    files: &dyn Files,
) -> Result<Vec<Entity>, LookError> {
    let mut crowns: Vec<Crown> = Vec::new();
    let mut banks: Vec<[f32; 3]> = Vec::new();
    for shape in &world.shapes {
        let Geometry::Mesh { ref file, scale } = shape.geometry else {
            continue;
        };
        let crown = Role::of(&shape.name, &shape.look) == Role::Skip;
        let kerb = winter::is_kerb(&shape.name);
        if !crown && !kerb {
            continue;
        }
        let soup = read_obj(file, files)?.scaled(scale.map(|s| s as f32));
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
        if crown {
            crowns.extend(season::crowns(&in_map));
        } else {
            banks.extend(winter::snow_banks(&in_map));
        }
    }
    let (mut needles, mut snow, mut wood) = (Vec::new(), Vec::new(), Vec::new());
    for crown in &crowns {
        if winter::is_evergreen(crown) {
            let (n, s) = winter::conifer(crown);
            needles.extend(n);
            snow.extend(s);
        } else {
            wood.extend(winter::bare_limbs(crown));
        }
    }
    let mut out = Vec::new();
    for (corners, colour, roughness, shadows, smooth, reach, name) in [
        (needles, NEEDLES, 0.9, true, false, None, "evergreens"),
        (snow, SNOW, 0.8, true, false, None, "snow on the evergreens"),
        (
            wood,
            WOOD,
            0.9,
            true,
            false,
            Some(LIMBS_REACH),
            "bare trees",
        ),
        (
            banks,
            SNOW,
            0.8,
            false,
            true,
            Some(BANKS_REACH),
            "snow banks",
        ),
    ] {
        let material = ecs
            .resource_mut::<Assets<StandardMaterial>>()
            .add(StandardMaterial {
                base_color: Color::linear_rgb(colour[0], colour[1], colour[2]),
                perceptual_roughness: roughness,
                reflectance: 0.2,
                ..default()
            });
        let look = Tiled {
            material,
            shadows,
            smooth,
            reach,
            name,
        };
        out.extend(spawn_tiled(ecs, &corners, &look, root, layers));
    }
    out.extend(spawn_lights(ecs, &crowns, root, layers));
    Ok(out)
}

/// How a set of winter's triangles is drawn.
struct Tiled<'a> {
    material: Handle<StandardMaterial>,
    /// Casts the sun's shadows.
    shadows: bool,
    /// Smooth (a snow bank's soft ridge), not faceted.
    smooth: bool,
    /// How far from a camera it is drawn (m), if not everywhere.
    reach: Option<f32>,
    name: &'a str,
}

/// Triangles merged by the 64 m tile of their first corner, one mesh each, so far tiles
/// are culled.
fn spawn_tiled(
    ecs: &mut World,
    corners: &[[f32; 3]],
    look: &Tiled,
    root: Entity,
    layers: &RenderLayers,
) -> Vec<Entity> {
    let mut tiles: BTreeMap<(i64, i64), Vec<[f32; 3]>> = BTreeMap::new();
    for t in corners.as_chunks::<3>().0 {
        let key = (
            (f64::from(t[0][0]) / TILE).floor() as i64,
            (f64::from(t[0][1]) / TILE).floor() as i64,
        );
        tiles.entry(key).or_default().extend(t);
    }
    tiles
        .into_values()
        .map(|tris| {
            let mesh = if look.smooth {
                smooth_mesh(&tris)
            } else {
                flat_mesh(&tris)
            };
            let mesh = ecs.resource_mut::<Assets<Mesh>>().add(mesh);
            let mut e = ecs.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(look.material.clone()),
                Transform::default(),
                layers.clone(),
                ChildOf(root),
                Name::new(look.name.to_owned()),
            ));
            if !look.shadows {
                e.insert(NotShadowCaster);
            }
            if let Some(reach) = look.reach {
                e.insert(within(reach));
            }
            e.id()
        })
        .collect()
}

/// Triangles with their shared corners joined, each corner's normal the mean of its faces'.
fn smooth_mesh(corners: &[[f32; 3]]) -> Mesh {
    let mut index: std::collections::HashMap<[u32; 3], u32> = std::collections::HashMap::new();
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let indices: Vec<u32> = corners
        .iter()
        .map(|p| {
            *index.entry(p.map(f32::to_bits)).or_insert_with(|| {
                positions.push(*p);
                (positions.len() - 1) as u32
            })
        })
        .collect();
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_indices(Indices::U32(indices));
    mesh.compute_smooth_normals();
    mesh
}

/// The bulbs, merged by 128 m tile and twinkle group, their colours in the mesh (sorted:
/// the same meshes every run). Few entities: one per colour too (64 m tiles) was 9,000 on
/// the campus, and held WebGL2 under 30 fps even where none was drawn.
fn spawn_lights(
    ecs: &mut World,
    crowns: &[Crown],
    root: Entity,
    layers: &RenderLayers,
) -> Vec<Entity> {
    let mut groups: BTreeMap<(i64, i64, u8), Vec<Bulb>> = BTreeMap::new();
    for b in winter::bulbs(crowns) {
        let key = (
            (b.at[0] / LIGHTS_TILE).floor() as i64,
            (b.at[1] / LIGHTS_TILE).floor() as i64,
            b.phase,
        );
        groups
            .entry(key)
            .or_default()
            .push((b.at.map(|v| v as f32), b.colour));
    }
    ecs.init_resource::<Lights>();
    let materials: Vec<Handle<StandardMaterial>> = (0..PHASES)
        .map(|phase| {
            let handle = ecs
                .resource_mut::<Assets<StandardMaterial>>()
                .add(bulb_material(season::twinkle(phase, 0.0)));
            ecs.resource_mut::<Lights>().0.push((handle.clone(), phase));
            handle
        })
        .collect();
    groups
        .into_iter()
        .map(|((_, _, phase), bulbs)| {
            let mesh = ecs.resource_mut::<Assets<Mesh>>().add(bulbs_mesh(&bulbs));
            ecs.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(materials[usize::from(phase)].clone()),
                Transform::default(),
                layers.clone(),
                NotShadowCaster,
                within(BULBS_REACH),
                ChildOf(root),
                Name::new("christmas lights"),
            ))
            .id()
        })
        .collect()
}

/// A twinkle group's glow at `strength` (0 to 1): each bulb its own colour (the mesh's),
/// as bright as the picture shows. Unlit, so the colours need no light.
fn bulb_material(strength: f32) -> StandardMaterial {
    let k = GLOW * strength;
    StandardMaterial {
        base_color: Color::linear_rgb(k, k, k),
        unlit: true,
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
    for (handle, phase) in lights {
        if let Some(mut m) = materials.get_mut(&handle) {
            *m = bulb_material(season::twinkle(phase, stamp));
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
fn bulbs_mesh(bulbs: &[Bulb]) -> Mesh {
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
    let positions: Vec<[f32; 3]> = bulbs
        .iter()
        .flat_map(|(c, _)| TIPS.map(|t| [0, 1, 2].map(|k| c[k] + t[k] * BULB_RADIUS)))
        .collect();
    let normals: Vec<[f32; 3]> = bulbs.iter().flat_map(|_| TIPS).collect();
    let colours: Vec<[f32; 4]> = bulbs
        .iter()
        .flat_map(|(_, colour)| {
            let [r, g, b] = colour.rgb();
            [[r, g, b, 1.0]; 6]
        })
        .collect();
    let indices: Vec<u32> = (0..bulbs.len() as u32)
        .flat_map(|i| FACES.iter().flat_map(move |f| f.map(|k| 6 * i + k)))
        .collect();
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
    .with_inserted_indices(Indices::U32(indices))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_bulb_is_a_gem_of_eight_faces() {
        let mesh = bulbs_mesh(&[
            ([0.0, 0.0, 0.0], BulbColour::Red),
            ([1.0, 0.0, 0.0], BulbColour::Gold),
        ]);
        assert_eq!(mesh.count_vertices(), 12);
        assert_eq!(mesh.indices().map_or(0, Indices::len), 2 * 8 * 3);
    }
}
