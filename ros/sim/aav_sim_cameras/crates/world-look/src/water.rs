//! The campus's water, pretty: the Rideau River and the Rideau Canal (Ben, 5 Dec: "There
//! is also water on either side of the campus that would look nice").
//!
//! | Season | River | Canal, Dow's Lake | Ponds |
//! |---|---|---|---|
//! | summer | moving ripples (they flow), the sky's colour by Fresnel, the sun's glint | the same, calmer | calmer still |
//! | winter | ice 4 to 16 m out from each bank under snow, a grey rim of new ice, dark open water in the middle | frozen across: a polished skating surface with skate marks and snow patches, snow banked at the edges | frozen under snow |
//!
//! One material of our own ([`WaterMaterial`]: Bevy's `StandardMaterial` with
//! `water.wesl` after it), on WebGPU and WebGL2 alike. Reflections: the sky's colour
//! along each reflected ray (a gradient, horizon to overhead), as bright as the ambient
//! light, by Schlick's Fresnel, at most 42 % of it and greyed towards a December river's
//! blue-grey (Ben, 5 Dec: "too light blue"); the sun's glint is Bevy's own lighting. No picture of
//! the world in the water: screen-space reflections need Bevy's deferred renderer (not on
//! WebGL2) and a mirrored camera draws the campus twice.
//!
//! Where the banks are, and what each stretch is, comes from the water map
//! (`camera_core::water`); without one the water is all canal, far from any bank.

use bevy::{
    asset::embedded_asset,
    pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin},
    prelude::*,
    render::{
        render_asset::RenderAssets,
        render_resource::{AsBindGroup, AsBindGroupShaderType, ShaderType, TextureFormat},
        texture::GpuImage,
    },
    shader::ShaderRef,
};
use camera_core::water::{MapPlace, MAP_FAR};
use camera_core::Season;

/// The water's material: Bevy's standard one, then `water.wesl`.
pub type WaterMaterial = ExtendedMaterial<StandardMaterial, Water>;

const SHADER: &str = "embedded://world_look/water.wesl";

/// Adds [`WaterMaterial`]. Without it, [`crate::spawn_shape`] draws the water with a
/// plain material, as before.
#[derive(Debug, Default, Clone, Copy)]
pub struct WaterPlugin;

impl Plugin for WaterPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "water.wesl");
        app.add_plugins(MaterialPlugin::<WaterMaterial>::default());
    }
}

/// The sky the water shows: set by [`crate::spawn_light`] with the world's light.
#[derive(Resource, Clone, Copy, Debug, PartialEq)]
pub struct SkyGlow {
    /// The sky's colour (linear).
    pub colour: [f32; 3],
    /// How bright the sky is in the water, times the ambient light.
    pub gain: f32,
}

impl Default for SkyGlow {
    fn default() -> Self {
        Self {
            colour: [0.62, 0.76, 0.92],
            gain: 0.8,
        }
    }
}

/// The water part of [`WaterMaterial`].
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
#[uniform(100, WaterUniform)]
pub struct Water {
    /// Frozen (Christmas) or not.
    pub winter: bool,
    /// Where the map lies, and its size in pixels; `None`: no map.
    #[reflect(ignore)]
    pub place: Option<(MapPlace, [u32; 2])>,
    /// The sky it shows.
    #[reflect(ignore)]
    pub sky: SkyGlow,
    /// The water map (red: metres from a bank; green: the kind).
    #[texture(101)]
    #[sampler(102)]
    pub map: Option<Handle<Image>>,
}

/// [`Water`] as `water.wesl` reads it: all `vec4`, so WebGL2's 16-byte rule holds.
#[derive(Clone, Copy, Debug, ShaderType)]
pub struct WaterUniform {
    place: Vec4,
    sky: Vec4,
    look: Vec4,
}

impl AsBindGroupShaderType<WaterUniform> for Water {
    fn as_bind_group_shader_type(&self, _images: &RenderAssets<GpuImage>) -> WaterUniform {
        self.uniform()
    }
}

impl Water {
    /// What the shader is given.
    #[must_use]
    pub fn uniform(&self) -> WaterUniform {
        let (place, has_map) = match self.place {
            Some((p, [w, h])) => (
                Vec4::new(
                    p.west,
                    p.south,
                    1.0 / (w.max(1) as f32 * p.cell),
                    1.0 / (h.max(1) as f32 * p.cell),
                ),
                1.0,
            ),
            None => (Vec4::new(0.0, 0.0, 1.0, 1.0), 0.0),
        };
        let [r, g, b] = self.sky.colour;
        let brightest = r.max(g).max(b).max(1e-3);
        WaterUniform {
            place,
            sky: Vec4::new(r / brightest, g / brightest, b / brightest, self.sky.gain),
            look: Vec4::new(f32::from(u8::from(self.winter)), has_map, MAP_FAR, 0.0),
        }
    }
}

impl MaterialExtension for Water {
    fn fragment_shader() -> ShaderRef {
        SHADER.into()
    }
}

/// The water map from its PNG's bytes: the picture (linear, no mipmaps' blur across the
/// banks needed: it is smooth already) and where it lies. `None` if it isn't one.
#[must_use]
pub fn map_image(png: &[u8]) -> Option<(Image, MapPlace, [u32; 2])> {
    let place = MapPlace::from_png(png)?;
    let picture = image::load_from_memory(png).ok()?.to_rgba8();
    let size = [picture.width(), picture.height()];
    let mut img = crate::material::tiled_image(picture, TextureFormat::Rgba8Unorm);
    let mut sampler = bevy::image::ImageSamplerDescriptor::linear();
    sampler.set_address_mode(bevy::image::ImageAddressMode::ClampToEdge);
    img.sampler = bevy::image::ImageSampler::Descriptor(sampler);
    Some((img, place, size))
}

/// The water's material for a season, with its map if there is one.
pub(crate) fn material(
    ecs: &mut World,
    season: Season,
    map: Option<(Image, MapPlace, [u32; 2])>,
) -> Handle<WaterMaterial> {
    let sky = ecs.get_resource::<SkyGlow>().copied().unwrap_or_default();
    let (map, place) = match map {
        Some((img, place, size)) => (
            Some(ecs.resource_mut::<Assets<Image>>().add(img)),
            Some((place, size)),
        ),
        None => (None, None),
    };
    ecs.resource_mut::<Assets<WaterMaterial>>()
        .add(WaterMaterial {
            base: StandardMaterial {
                perceptual_roughness: 0.06,
                reflectance: 0.35,
                ..default()
            },
            extension: Water {
                winter: season == Season::Christmas,
                place,
                sky,
                map,
            },
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_uniform_places_the_map_and_says_the_season() {
        let water = Water {
            winter: true,
            place: Some((
                MapPlace {
                    west: -1700.0,
                    south: -1700.0,
                    cell: 2.0,
                },
                [1600, 1600],
            )),
            sky: SkyGlow::default(),
            map: None,
        };
        let u = water.uniform();
        assert_eq!(u.place.x, -1700.0);
        assert!((u.place.z - 1.0 / 3200.0).abs() < 1e-9);
        assert_eq!(u.look.x, 1.0);
        assert_eq!(u.look.y, 1.0);
        assert!(
            (u.sky.z - 1.0).abs() < 1e-6,
            "the sky's brightest channel is 1"
        );
        let plain = Water {
            winter: false,
            place: None,
            ..water
        };
        assert_eq!(plain.uniform().look.y, 0.0);
        assert_eq!(plain.uniform().look.x, 0.0);
    }
}
