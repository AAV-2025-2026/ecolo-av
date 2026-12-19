//! Ravensim's pretty world in Bevy, for `sim_cameras` and the views in a browser
//! (`aav_web_views`): one copy of the look, so the browser's campus is the simulator's.
//!
//! | Part | Here | Notes |
//! |---|---|---|
//! | the sun, its shadows, the ambient light, the clear colour, the sky | [`spawn_light`] | the sky itself is `sky-look`'s |
//! | each shape: its mesh, its picture, bumps and grain, its material | [`material::spawn_shape`] | files through [`Files`]: the disk, or what a browser fetched |
//! | Christmas: snow on the grass, the roofs and the crowns; lights on the trees | [`christmas`] | |
//! | the river and the canal: moving water, the sky in it; frozen at Christmas | [`water`] | [`WaterPlugin`] in the app |
//! | Carleton's buildings: each its tint, glass with the sky in it | [`facade`] | [`FacadePlugin`] in the app |
//! | grass blades (feature `blades`: compute shaders) | `grass` | WebGPU and the desktop; never WebGL2 |
//!
//! The scene hangs under a root turned by [`ros_to_bevy`]: the world keeps ROS's axes (z
//! up), Bevy's atmosphere and bevy_grass want y up. Nothing here reads a file itself.

pub mod christmas;
pub mod facade;
#[cfg(feature = "blades")]
pub mod grass;
pub mod markings;
pub mod material;
pub mod signs;
pub mod street_lamps;
pub mod water;

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::fmt;
use std::path::{Path, PathBuf};

use bevy::{
    camera::visibility::RenderLayers,
    light::{CascadeShadowConfig, CascadeShadowConfigBuilder, DirectionalLightShadowMap},
    prelude::*,
};
use camera_core::{season::Season, SimWorld, Sky};
use sky_look::{exposure, sky_gain};

pub use facade::FacadePlugin;
pub use markings::PaintPlugin;
pub use material::{spawn_shape, Dressing};
pub use water::{SkyGlow, WaterPlugin};

/// Why a shape couldn't be drawn.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LookError {
    /// A picture couldn't be read.
    Texture(String),
    /// A mesh couldn't be read.
    Mesh(String),
}

impl fmt::Display for LookError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Texture(e) => write!(f, "a shape's picture: {e}"),
            Self::Mesh(e) => write!(f, "a shape's mesh: {e}"),
        }
    }
}

impl std::error::Error for LookError {}

/// Where a shape's files come from: the disk ([`Disk`]), or the bytes a browser fetched
/// (a map from each path to its bytes).
pub trait Files {
    /// A file's bytes, or why not.
    ///
    /// # Errors
    ///
    /// The file can't be read, or hasn't come.
    fn bytes(&self, path: &Path) -> Result<Cow<'_, [u8]>, String>;

    /// A mesh already read, for a path that names no OBJ file (the browser's scene chunks,
    /// read straight from their bytes: the screens in the browser, step 3). `None`, the
    /// default: read the OBJ from [`Self::bytes`].
    fn mesh(&self, _path: &Path) -> Option<camera_core::TriMesh> {
        None
    }
}

/// Files on this computer's disk.
#[derive(Clone, Copy, Debug, Default)]
pub struct Disk;

impl Files for Disk {
    fn bytes(&self, path: &Path) -> Result<Cow<'_, [u8]>, String> {
        std::fs::read(path)
            .map(Cow::Owned)
            .map_err(|e| e.to_string())
    }
}

impl Files for BTreeMap<PathBuf, Vec<u8>> {
    fn bytes(&self, path: &Path) -> Result<Cow<'_, [u8]>, String> {
        self.get(path)
            .map(|b| Cow::Borrowed(b.as_slice()))
            .ok_or_else(|| "not fetched".to_owned())
    }
}

/// ROS's axes (z up) in Bevy's (y up): x stays, z goes up, y goes into the screen's -z.
#[must_use]
pub fn ros_to_bevy() -> Quat {
    Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)
}

/// The sun's shadows: each cascade's picture and how far they reach.
#[derive(Clone, Debug)]
pub struct Shadows {
    /// Pixels across each cascade's picture.
    pub map_size: usize,
    /// The cascades.
    pub cascades: CascadeShadowConfig,
    /// Bevy's biases against shadow acne (stripes on a lit wall).
    pub depth_bias: f32,
    pub normal_bias: f32,
}

impl Shadows {
    /// Ravensim's: simple, two cascades out to 60 m (shadows cost the GPU about half its
    /// time with Bevy's four out to 150 m, measured on an M4 Max); pretty, three out to
    /// 120 m, sharper. Bevy's own biases.
    #[must_use]
    pub fn ravensim(pretty: bool) -> Self {
        let cascades = if pretty {
            CascadeShadowConfigBuilder {
                num_cascades: 3,
                first_cascade_far_bound: 12.0,
                maximum_distance: 120.0,
                ..default()
            }
        } else {
            CascadeShadowConfigBuilder {
                num_cascades: 2,
                first_cascade_far_bound: 15.0,
                maximum_distance: 60.0,
                ..default()
            }
        };
        Self {
            map_size: if pretty { 4096 } else { 2048 },
            cascades: cascades.build(),
            depth_bias: DirectionalLight::DEFAULT_SHADOW_DEPTH_BIAS,
            normal_bias: DirectionalLight::DEFAULT_SHADOW_NORMAL_BIAS,
        }
    }

    /// The views in a browser: a chase camera 14 m behind the car, or the demo orbit
    /// looking 250 m across the campus. Bevy's default (150 m, a 2048 picture: on WebGL2
    /// one cascade) spread a texel over half a metre of wall, and the shadows crawled as
    /// the camera moved (Ben, 5 Dec: "flickering a lot"). Here: four cascades on WebGPU
    /// out to 300 m, the first 20 m, in a 4096 picture; WebGL2 has one cascade, so 2048
    /// over 80 m (only near shadows). Biases a little stronger than Bevy's, for the
    /// campus's long walls under a low winter sun.
    #[must_use]
    pub fn browser(webgl2: bool) -> Self {
        let cascades = if webgl2 {
            CascadeShadowConfigBuilder {
                num_cascades: 1,
                maximum_distance: 80.0,
                ..default()
            }
        } else {
            CascadeShadowConfigBuilder {
                num_cascades: 4,
                first_cascade_far_bound: 20.0,
                maximum_distance: 300.0,
                overlap_proportion: 0.3,
                ..default()
            }
        };
        Self {
            map_size: if webgl2 { 2048 } else { 4096 },
            cascades: cascades.build(),
            depth_bias: 0.04,
            normal_bias: 2.5,
        }
    }
}

/// Winter's sun over the summer's, as a camera opens up for snow.
const WINTER_SUN_GAIN: f32 = 1.3;
/// Winter's daylight ambient over the summer's: the light the snow throws back.
const WINTER_BOUNCE: f32 = 1.7;

/// How [`spawn_light`] lights the world: the look the caller chose.
#[derive(Clone, Copy, Debug)]
pub struct LightLook<'a> {
    /// Pretty pictures: a warm sun and a blue-grey ambient; else plain white light.
    pub pretty: bool,
    /// Christmas (pretty only): a whiter, stronger sun and the light the snow throws back.
    pub season: Season,
    /// What draws the sky.
    pub sky: Sky,
    /// The sun's shadows.
    pub shadows: &'a Shadows,
}

/// Where [`spawn_light`] puts the light.
#[derive(Clone, Debug)]
pub struct LightPlace<'a> {
    /// The cameras that get the sky (and lose any other).
    pub cameras: &'a [Entity],
    /// The scene's axes in Bevy's: turns each camera's sky.
    pub rotation: Quat,
    /// The render layers the sun shines on.
    pub layers: RenderLayers,
    /// The entity the sun goes under, if any.
    pub root: Option<Entity>,
}

/// The world's light: the clear colour, the ambient, the shadows' picture size, each
/// camera's sky (`sky-look`, turned by `place.rotation`) and the sun (on `place.layers`,
/// under `place.root`). Returns what it spawned, to remove with the world.
///
/// Ambient: a white surface comes out `world.ambient` grey (Bevy's ambient is in nits,
/// scaled by the camera's exposure); pretty, a little blue, as light from the sky is; at
/// night (`camera_core::sun::night_share`) moonlight blue-grey, the sun's light out
/// (under the atmosphere the air puts it out; round sunset it shines brighter into the
/// air, `camera_core::sun::dusk`, and at night the sky is the city's glow).
/// Under the atmosphere the cameras open up `SKY_GAIN` times: the ambient keeps its
/// brightness, the sun and the sky gain it. The sun: Lambert's diffuse is albedo / pi
/// times the light, so lux = strength * pi / exposure; pretty, an afternoon sun, a
/// little warm. In winter (`season` Christmas, pretty) the sun is a neutral white and a
/// little stronger, as a camera balances for snow, and by day the ambient is brighter, the
/// light the snow throws back: under December's low sun the snow came out the colour of
/// sand (6 Dec: 172, 158, 143 at noon).
pub fn spawn_light(
    ecs: &mut World,
    world: &SimWorld,
    look: LightLook<'_>,
    place: LightPlace<'_>,
) -> Vec<Entity> {
    let LightLook {
        pretty,
        season,
        sky,
        shadows,
    } = look;
    let LightPlace {
        cameras,
        rotation,
        layers,
        root,
    } = place;
    let background = Color::linear_rgb(world.sky.r, world.sky.g, world.sky.b);
    // At night (the sun below the horizon) the ambient is moonlight: cool blue-grey, and
    // the sun's own light goes out (it would light the world from below).
    let night = world
        .sun
        .map_or(0.0, |s| camera_core::sun::night_share(s.direction));
    // Bevy's atmosphere is laid over what is behind it, as space is: black by day; at
    // night the city's glow, a dark slate blue (`camera_core::sun::night_glow`).
    let glow = world
        .sun
        .map_or([0.0; 3], |s| camera_core::sun::night_glow(s.direction));
    ecs.insert_resource(ClearColor(if sky == Sky::Atmosphere {
        Color::linear_rgb(glow[0], glow[1], glow[2])
    } else {
        background
    }));
    let day_tint = if pretty {
        [0.9, 0.96, 1.08]
    } else {
        [1.0, 1.0, 1.0]
    };
    let moon = [0.62, 0.74, 1.05];
    let tint: [f32; 3] = std::array::from_fn(|k| day_tint[k] + (moon[k] - day_tint[k]) * night);
    // In winter, by day, the snow throws the light back: brighter, bluer shade.
    let winter = pretty && season == Season::Christmas;
    let bounce = if winter {
        1.0 + (WINTER_BOUNCE - 1.0) * (1.0 - night)
    } else {
        1.0
    };
    ecs.insert_resource(GlobalAmbientLight {
        color: Color::linear_rgb(tint[0], tint[1], tint[2]),
        brightness: world.ambient / exposure() / sky_gain(sky) * bounce,
        ..default()
    });
    // The sky the water shows: under the atmosphere the cameras open up, so it is
    // brighter against the ambient.
    ecs.insert_resource(water::SkyGlow {
        colour: [world.sky.r, world.sky.g, world.sky.b],
        gain: water::SkyGlow::default().gain * sky_gain(sky),
    });
    ecs.insert_resource(DirectionalLightShadowMap {
        size: shadows.map_size,
    });
    let mut out = Vec::new();
    let sun = world
        .sun
        .map(|s| camera_core::Vec3::new(s.direction.x, s.direction.y, s.direction.z));
    out.extend(sky_look::set_sky(
        ecs, sky, world.sky, sun, rotation, cameras,
    ));
    if let Some(sun) = world.sun {
        // Under the atmosphere the air itself puts out the sun under the horizon, for the
        // ground and the walls; round sunset it shines brighter into the air, so the sky
        // brightens as an eye adapts (`camera_core::sun::dusk`). Elsewhere it fades out.
        let dusk_or_fade = if sky == Sky::Atmosphere {
            camera_core::sun::dusk(sun.direction).sun_gain
        } else {
            1.0 - night
        };
        let lux = sun.strength * std::f32::consts::PI / exposure()
            * dusk_or_fade
            * if winter { WINTER_SUN_GAIN } else { 1.0 };
        let d = sun.direction;
        let dir = Vec3::new(d.x as f32, d.y as f32, d.z as f32).normalize_or(Vec3::NEG_Z);
        let mut e = ecs.spawn((
            DirectionalLight {
                color: match (pretty, winter) {
                    (true, false) => Color::linear_rgb(1.0, 0.95, 0.86),
                    (true, true) => Color::linear_rgb(0.92, 0.97, 1.0),
                    (false, _) => Color::WHITE,
                },
                illuminance: lux,
                shadow_maps_enabled: true,
                shadow_depth_bias: shadows.depth_bias,
                shadow_normal_bias: shadows.normal_bias,
                ..default()
            },
            shadows.cascades.clone(),
            // A directional light shines along its -z.
            Transform::default().looking_to(dir, Vec3::Z),
            layers,
        ));
        if let Some(root) = root {
            e.insert(ChildOf(root));
        }
        out.push(e.id());
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ravensim_keeps_its_shadows() {
        let pretty = Shadows::ravensim(true);
        assert_eq!(pretty.map_size, 4096);
        assert_eq!(pretty.cascades.bounds.len(), 3);
        assert!((pretty.cascades.bounds[2] - 120.0).abs() < 1e-3);
        let simple = Shadows::ravensim(false);
        assert_eq!(simple.map_size, 2048);
        assert_eq!(simple.cascades.bounds.len(), 2);
        assert!(
            (simple.depth_bias - DirectionalLight::DEFAULT_SHADOW_DEPTH_BIAS).abs() < f32::EPSILON
        );
    }

    #[test]
    fn the_browser_shadows_reach_across_the_campus() {
        let gpu = Shadows::browser(false);
        assert_eq!(gpu.cascades.bounds.len(), 4);
        assert!((gpu.cascades.bounds[3] - 300.0).abs() < 1e-3);
        // WebGL2 has one cascade: a near one.
        assert_eq!(Shadows::browser(true).cascades.bounds.len(), 1);
    }

    #[test]
    fn fetched_files_are_found_by_path() {
        let mut files = BTreeMap::new();
        files.insert(PathBuf::from("meshes/road.obj"), b"v 0 0 0".to_vec());
        assert_eq!(
            files.bytes(Path::new("meshes/road.obj")).unwrap().as_ref(),
            b"v 0 0 0"
        );
        assert!(files.bytes(Path::new("meshes/grass.obj")).is_err());
        assert!(Disk.bytes(Path::new("/no/such/file")).is_err());
    }
}
