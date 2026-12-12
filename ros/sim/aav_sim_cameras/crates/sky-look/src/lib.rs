//! The pretty sky in Bevy, for `sim_cameras` and the views in a browser (`aav_web_views`):
//! Bevy's [`Atmosphere`] ([`Sky::Atmosphere`]: the sky's colour, the sun's colour through
//! the air and the haze over distance, all from where the sun is), or where the GPU can't
//! run it ([`Sky::Skybox`]), a skybox with haze and the sun's glow, and distance fog in the
//! haze's colour. Which one is `camera_core::sky`'s choice; this crate only draws it.

use bevy::{
    asset::RenderAssetUsages,
    camera::{Exposure, Hdr},
    core_pipeline::tonemapping::Tonemapping,
    light::{atmosphere::ScatteringMedium, Atmosphere, Skybox},
    pbr::{AtmosphereSettings, DistanceFog, FogFalloff},
    prelude::*,
    render::{
        render_resource::{
            DownlevelFlags, Extent3d, TextureDimension, TextureFormat, TextureUsages,
            TextureViewDescriptor, TextureViewDimension,
        },
        renderer::{RenderAdapter, RenderDevice},
    },
};
use camera_core::{pretty, sun::Dusk, GpuCaps, Rgb, Sky};

/// Pixels across a sky face: small, cheap even in software.
pub const SKY_PIXELS: u32 = 64;
/// Haze, m: none nearer than the start (a stop sign, the lane lines and anything the
/// detector reads keep their colours), then more with distance, a fifth at the car
/// cameras' 150 m edge, so it melts into the sky.
pub const FOG_START: f32 = 50.0;
/// Where the haze is whole, m.
pub const FOG_END: f32 = 600.0;
/// Under Bevy's atmosphere, how many times brighter the cameras see the sun and the sky
/// ([`atmosphere`]): 3 gives a clear day's light blue over today's ground.
pub const SKY_GAIN: f32 = 3.0;

/// The exposure every camera uses (Bevy's default, Blender's), as a multiplier.
#[must_use]
pub fn exposure() -> f32 {
    Exposure::BLENDER.exposure()
}

/// The camera's gain over [`exposure`] for this sky: [`SKY_GAIN`] under the atmosphere.
#[must_use]
pub fn sky_gain(sky: Sky) -> f32 {
    if sky == Sky::Atmosphere {
        SKY_GAIN
    } else {
        1.0
    }
}

/// What Bevy's adapter and device offer the atmosphere: the three checks its
/// `AtmospherePlugin` makes.
#[must_use]
pub fn gpu_caps(adapter: &RenderAdapter, device: &RenderDevice) -> GpuCaps {
    GpuCaps {
        compute_shaders: adapter
            .get_downlevel_capabilities()
            .flags
            .contains(DownlevelFlags::COMPUTE_SHADERS),
        rgba16f_storage: adapter
            .get_texture_format_features(TextureFormat::Rgba16Float)
            .allowed_usages
            .contains(TextureUsages::STORAGE_BINDING),
        storage_textures_per_stage: device.limits().max_storage_textures_per_shader_stage,
    }
}

/// Each camera's sky. Flat: the clear colour behind everything. Skybox: the sky as a
/// skybox and fog in the haze's colour, the skybox turned by `rotation` (the scene's axes
/// in Bevy's). Atmosphere: Bevy's, an Earth's air under the world (returned, to remove
/// with the world), its air thickened round sunset (`camera_core::sun::dusk`). Each camera
/// loses the others. `base` is the sky's colour, `sun` which way its light travels (map
/// frame, z up).
pub fn set_sky(
    ecs: &mut World,
    sky: Sky,
    base: Rgb,
    sun: Option<camera_core::Vec3>,
    rotation: Quat,
    cameras: &[Entity],
) -> Option<Entity> {
    for &camera in cameras {
        if let Ok(mut e) = ecs.get_entity_mut(camera) {
            e.remove::<(Skybox, DistanceFog, AtmosphereSettings, Hdr)>()
                .insert((Tonemapping::None, Exposure::BLENDER));
        }
    }
    match sky {
        Sky::Flat => None,
        Sky::Skybox => {
            skybox_and_fog(ecs, base, sun, rotation, cameras);
            None
        }
        Sky::Atmosphere => Some(atmosphere(
            ecs,
            cameras,
            sun.map_or(Dusk::DAY, camera_core::sun::dusk),
        )),
    }
}

/// Bevy's atmosphere (Hillaire 2020, after Bevy's `atmosphere` example): Earth's air, the
/// planet's centre under Bevy's origin (its default place), and each camera looking
/// through it. It lights itself from the world's sun; no skybox, no distance fog. Needs
/// Bevy's y up.
///
/// A real sky is about a tenth as bright as a white wall in the sun, and our worlds' strong
/// ambient made it look dusky. So, as a real camera does, the cameras open up [`SKY_GAIN`]
/// times (the caller brings the ambient down as much: [`sky_gain`]), and a gentle tone
/// curve (Bevy's "somewhat boring display transform", no picture tables needed) keeps the
/// sunlit ground from burning out. `dusk`: the air round sunset ([`dusk_air`]); the sun's
/// own gain is the caller's (`world-look`'s `spawn_light`).
pub fn atmosphere(ecs: &mut World, cameras: &[Entity], dusk: Dusk) -> Entity {
    let medium = ecs
        .resource_mut::<Assets<ScatteringMedium>>()
        .add(dusk_air(dusk));
    let air = ecs.spawn(Atmosphere::earth(medium)).id();
    for &camera in cameras {
        if let Ok(mut e) = ecs.get_entity_mut(camera) {
            e.insert((
                Tonemapping::SomewhatBoringDisplayTransform,
                Exposure {
                    ev100: Exposure::EV100_BLENDER - SKY_GAIN.log2(),
                },
                AtmosphereSettings {
                    // The haze over distance, out to the cameras' far edge and a little more.
                    aerial_view_lut_max_distance: 2_000.0,
                    ..default()
                },
            ));
        }
    }
    air
}

/// Bevy's Earth air ([`ScatteringMedium::default`]) with its ozone thickened for `dusk`
/// ([`Dusk::ozone`], its red [`Dusk::ozone_red`] more again): the third term, the only
/// one with ozone's absorption. By day ([`Dusk::DAY`]) Bevy's Earth as it is.
#[must_use]
pub fn dusk_air(dusk: Dusk) -> ScatteringMedium {
    let mut air = ScatteringMedium::default();
    if let Some(ozone) = air.terms.get_mut(OZONE) {
        ozone.absorption *= dusk.ozone;
        ozone.absorption.x *= dusk.ozone_red;
    }
    air
}

/// Which of [`ScatteringMedium::earth`]'s terms is the ozone (Rayleigh, Mie, ozone).
const OZONE: usize = 2;

/// The sky as a skybox and fog in the haze's colour, with the sun where it is
/// (`camera_core::pretty::sky` and `haze_at`: a dusk and a night too).
pub fn skybox_and_fog(
    ecs: &mut World,
    base: Rgb,
    sun: Option<camera_core::Vec3>,
    rotation: Quat,
    cameras: &[Entity],
) {
    let cube = ecs.resource_mut::<Assets<Image>>().add(sky_cube(base, sun));
    let haze = pretty::haze_at(base, sun);
    let haze = Color::linear_rgb(haze.r, haze.g, haze.b);
    for &camera in cameras {
        if let Ok(mut e) = ecs.get_entity_mut(camera) {
            e.insert((
                Skybox {
                    image: Some(cube.clone()),
                    // The picture's linear colour comes out as it is.
                    brightness: 1.0 / exposure(),
                    // Bevy looks the sky up in its own axes; the cube is in the scene's.
                    rotation,
                },
                DistanceFog {
                    color: haze,
                    directional_light_color: Color::linear_rgba(1.0, 0.92, 0.75, 0.25),
                    directional_light_exponent: 24.0,
                    falloff: FogFalloff::Linear {
                        start: FOG_START,
                        end: FOG_END,
                    },
                },
            ));
        }
    }
}

/// The sky ([`pretty::sky`]) as a cube map: six faces, each the directions it covers.
#[must_use]
pub fn sky_cube(base: Rgb, sun: Option<camera_core::Vec3>) -> Image {
    let n = SKY_PIXELS;
    // Each face's direction for picture coordinates s, t (-1 to 1), as the cube faces are
    // laid out (+x, -x, +y, -y, +z, -z). Bevy's skybox looks up (x, y, -z) for a world
    // direction (x, y, z), so the face's z is turned back.
    let faces: [fn(f64, f64) -> [f64; 3]; 6] = [
        |s, t| [1.0, -t, -s],
        |s, t| [-1.0, -t, s],
        |s, t| [s, 1.0, t],
        |s, t| [s, -1.0, -t],
        |s, t| [s, -t, 1.0],
        |s, t| [-s, -t, -1.0],
    ];
    let pixel = |i: u32| 2.0 * (f64::from(i) + 0.5) / f64::from(n) - 1.0;
    let data: Vec<u8> = faces
        .iter()
        .flat_map(|face| {
            (0..n * n).flat_map(move |i| {
                let [x, y, z] = face(pixel(i % n), pixel(i / n));
                let c = pretty::sky(camera_core::Vec3::new(x, y, -z), base, sun);
                let [r, g, b] = c.to_srgb8();
                [r, g, b, 255]
            })
        })
        .collect();
    let mut img = Image::new(
        Extent3d {
            width: n,
            height: n,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        ..default()
    });
    img
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sky_cube_has_six_square_faces() {
        let cube = sky_cube(camera_core::world::looks::SKY, None);
        assert_eq!(cube.width(), SKY_PIXELS);
        assert_eq!(cube.texture_descriptor.size.depth_or_array_layers, 6);
        let bytes = cube.data.as_ref().map_or(0, Vec::len);
        assert_eq!(bytes as u32, SKY_PIXELS * SKY_PIXELS * 6 * 4);
    }

    #[test]
    fn the_dusk_air_thickens_only_the_ozone() {
        let day = ScatteringMedium::default();
        let same = dusk_air(Dusk::DAY);
        let thick = dusk_air(Dusk {
            ozone: 8.0,
            ozone_red: 2.5,
            sun_gain: 1.0,
        });
        assert_eq!(day.terms.len(), 3);
        for (k, term) in day.terms.iter().enumerate() {
            assert_eq!(same.terms[k].absorption, term.absorption);
            assert_eq!(thick.terms[k].scattering, term.scattering);
        }
        // Bevy's ozone: absorbs green most, then red, little blue.
        let o = day.terms[OZONE].absorption;
        assert!(o.y > o.x && o.x > o.z);
        let t = thick.terms[OZONE].absorption;
        assert!((t.x - o.x * 20.0).abs() < 1e-9 && (t.y - o.y * 8.0).abs() < 1e-9);
        assert_eq!(thick.terms[0].absorption, day.terms[0].absorption);
    }

    #[test]
    fn only_the_atmosphere_opens_the_cameras_up() {
        assert!((sky_gain(Sky::Atmosphere) - SKY_GAIN).abs() < f32::EPSILON);
        assert!((sky_gain(Sky::Skybox) - 1.0).abs() < f32::EPSILON);
        assert!(exposure() > 0.0);
    }
}
