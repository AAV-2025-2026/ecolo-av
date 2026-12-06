//! The road paint from the lane map (`camera_core::paint`), drawn crisp on the road: a
//! few millimetres above the tarmac and pulled towards the camera by a depth bias, so it
//! never flickers against the road under it, even far off at a low angle. Pretty only.
//!
//! With [`PaintPlugin`] (both apps add it) the paint is [`PaintMaterial`]: Bevy's standard
//! one, then `paint.wesl`, which fades a line where it is thinner than about two pixels on
//! the screen (Ben, 5 Dec: the lots' lines "hard to look at": a 15 cm line far off covers
//! less than a pixel and crawls as the camera moves). Near lines are as before.

use bevy::{
    asset::{embedded_asset, RenderAssetUsages},
    camera::visibility::RenderLayers,
    light::NotShadowCaster,
    mesh::PrimitiveTopology,
    pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin},
    prelude::*,
    render::{
        render_asset::RenderAssets,
        render_resource::{AsBindGroup, AsBindGroupShaderType, ShaderType},
        texture::GpuImage,
    },
    shader::ShaderRef,
};
use camera_core::paint::{self, Marking, PaintColour};

/// The paint's material: Bevy's standard one, then `paint.wesl`.
pub type PaintMaterial = ExtendedMaterial<StandardMaterial, Paint>;

const SHADER: &str = "embedded://world_look/paint.wesl";

/// How many pixels a line must cover to show whole; thinner, it fades.
pub const FULL_PIXELS: f32 = 2.0;

/// Adds [`PaintMaterial`]. Without it the paint is a plain material, as before.
#[derive(Debug, Default, Clone, Copy)]
pub struct PaintPlugin;

impl Plugin for PaintPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "paint.wesl");
        app.add_plugins(MaterialPlugin::<PaintMaterial>::default());
    }
}

/// The paint part of [`PaintMaterial`]: the lines' width.
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
#[uniform(100, PaintUniform)]
pub struct Paint {
    /// The narrowest line, m.
    pub width: f32,
}

/// [`Paint`] as `paint.wesl` reads it: one `vec4` (WebGL2's 16-byte rule).
#[derive(Clone, Copy, Debug, ShaderType)]
pub struct PaintUniform {
    look: Vec4,
}

impl AsBindGroupShaderType<PaintUniform> for Paint {
    fn as_bind_group_shader_type(&self, _images: &RenderAssets<GpuImage>) -> PaintUniform {
        PaintUniform {
            look: Vec4::new(self.width, FULL_PIXELS, 0.0, 0.0),
        }
    }
}

impl MaterialExtension for Paint {
    fn fragment_shader() -> ShaderRef {
        SHADER.into()
    }
}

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
            let base = StandardMaterial {
                base_color: Color::linear_rgb(r, g, b),
                perceptual_roughness: 0.6,
                reflectance: 0.3,
                depth_bias: DEPTH_BIAS,
                ..default()
            };
            let mesh = ecs.resource_mut::<Assets<Mesh>>().add(mesh);
            // Faded where thinner than a pixel or two (PaintPlugin), else plain.
            let faded = ecs
                .get_resource_mut::<Assets<PaintMaterial>>()
                .map(|mut assets| {
                    assets.add(PaintMaterial {
                        base: StandardMaterial {
                            alpha_mode: AlphaMode::Blend,
                            ..base.clone()
                        },
                        extension: Paint {
                            width: paint::STALL_LINE.min(paint::LINE_WIDTH) as f32,
                        },
                    })
                });
            let plain = faded
                .is_none()
                .then(|| ecs.resource_mut::<Assets<StandardMaterial>>().add(base));
            let mut e = ecs.spawn((
                Mesh3d(mesh),
                Transform::default(),
                layers.clone(),
                NotShadowCaster,
                Name::new(format!("road paint ({colour:?})")),
            ));
            if let Some(material) = faded {
                e.insert(MeshMaterial3d(material));
            }
            if let Some(material) = plain {
                e.insert(MeshMaterial3d(material));
            }
            if let Some(parent) = parent {
                e.insert(ChildOf(parent));
            }
            Some(e.id())
        })
        .collect()
}
