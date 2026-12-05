//! The road paint from the lane map (`camera_core::paint`), drawn crisp on the road: a
//! few millimetres above the tarmac and pulled towards the camera by a depth bias, so it
//! never flickers against the road under it, even far off at a low angle. Pretty only.

use bevy::{
    asset::RenderAssetUsages, camera::visibility::RenderLayers, light::NotShadowCaster,
    mesh::PrimitiveTopology, prelude::*,
};
use camera_core::paint::{self, Marking, PaintColour};

/// m: the paint's height in the map (the campus's road is at -0.01, its old paint -0.005).
pub const PAINT_Z: f64 = -0.004;
/// Bevy's depth bias for the paint: in the depth buffer's own steps, so it shrinks with
/// distance as the depth's precision does.
pub const DEPTH_BIAS: f32 = 100.0;

/// Spawns the paint under `parent` on `layers`, one mesh per colour; returns them.
pub fn spawn(
    ecs: &mut World,
    marks: &[Marking],
    layers: &RenderLayers,
    parent: Option<Entity>,
) -> Vec<Entity> {
    [PaintColour::White, PaintColour::Yellow]
        .into_iter()
        .filter_map(|colour| {
            let corners = paint::triangles(marks, colour, PAINT_Z);
            if corners.is_empty() {
                return None;
            }
            let normals = vec![[0.0, 0.0, 1.0]; corners.len()];
            let mesh = Mesh::new(
                PrimitiveTopology::TriangleList,
                RenderAssetUsages::RENDER_WORLD,
            )
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, corners)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
            let [r, g, b] = colour.rgb();
            let material = ecs
                .resource_mut::<Assets<StandardMaterial>>()
                .add(StandardMaterial {
                    base_color: Color::linear_rgb(r, g, b),
                    perceptual_roughness: 0.6,
                    reflectance: 0.3,
                    depth_bias: DEPTH_BIAS,
                    ..default()
                });
            let mesh = ecs.resource_mut::<Assets<Mesh>>().add(mesh);
            let mut e = ecs.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(material),
                Transform::default(),
                layers.clone(),
                NotShadowCaster,
                Name::new(format!("road paint ({colour:?})")),
            ));
            if let Some(parent) = parent {
                e.insert(ChildOf(parent));
            }
            Some(e.id())
        })
        .collect()
}
