//! Which sky a renderer draws, from what its GPU can do. No engine: the simulator's cameras
//! (`sim_cameras`) and the views in a browser (`aav_web_views`) both ask here, and draw it
//! with `sky-look`.
//!
//! | Sky | When |
//! |---|---|
//! | [`Sky::Flat`] | not pretty: the world's flat background colour |
//! | [`Sky::Atmosphere`] | pretty, the atmosphere wanted, and the GPU runs it ([`GpuCaps::atmosphere_works`]) |
//! | [`Sky::Skybox`] | pretty otherwise: a skybox picture and distance fog (WebGL2, lavapipe) |

use std::fmt;

/// What draws the sky behind the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sky {
    /// Simple: the world's flat background colour.
    Flat,
    /// Pretty with no compute shaders (lavapipe, WebGL2): a skybox picture made in
    /// [`crate::pretty::sky`] and distance fog in the haze's colour.
    Skybox,
    /// Pretty on a GPU: Bevy's `Atmosphere` (Hillaire 2020), the sky, the sun's colour
    /// through the air and the haze over distance, from where the sun is.
    Atmosphere,
}

impl Sky {
    /// The sky for a renderer: flat unless `pretty`; Bevy's atmosphere when it is wanted
    /// and `gpu` runs it; else the skybox.
    #[must_use]
    pub fn choose(pretty: bool, wants_atmosphere: bool, gpu: GpuCaps) -> Self {
        match (pretty, wants_atmosphere && gpu.atmosphere_works()) {
            (false, _) => Self::Flat,
            (true, true) => Self::Atmosphere,
            (true, false) => Self::Skybox,
        }
    }
}

impl fmt::Display for Sky {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Flat => "flat",
            Self::Skybox => "skybox",
            Self::Atmosphere => "atmosphere",
        })
    }
}

/// What a GPU adapter offers that Bevy's atmosphere needs (`sky-look::gpu_caps` reads them
/// from Bevy's adapter and device).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GpuCaps {
    /// Compute shaders: WebGPU, Metal, Vulkan; not WebGL2.
    pub compute_shaders: bool,
    /// `Rgba16Float` usable as a storage texture.
    pub rgba16f_storage: bool,
    /// The device's `max_storage_textures_per_shader_stage`.
    pub storage_textures_per_stage: u32,
}

impl GpuCaps {
    /// A browser's WebGPU (and any desktop GPU): everything the atmosphere needs.
    pub const WEBGPU: Self = Self {
        compute_shaders: true,
        rgba16f_storage: true,
        storage_textures_per_stage: 4,
    };
    /// A browser's WebGL2: no compute shaders, no storage textures.
    pub const WEBGL2: Self = Self {
        compute_shaders: false,
        rgba16f_storage: false,
        storage_textures_per_stage: 0,
    };

    /// Whether Bevy's `AtmospherePlugin` loads on this GPU: the same three checks it makes
    /// (`bevy_pbr`'s `atmosphere/mod.rs`). Where it doesn't, an `Atmosphere` draws nothing.
    #[must_use]
    pub fn atmosphere_works(self) -> bool {
        self.compute_shaders && self.rgba16f_storage && self.storage_textures_per_stage > 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn webgpu_gets_the_atmosphere_and_webgl2_the_skybox() {
        assert_eq!(Sky::choose(true, true, GpuCaps::WEBGPU), Sky::Atmosphere);
        assert_eq!(Sky::choose(true, true, GpuCaps::WEBGL2), Sky::Skybox);
    }

    #[test]
    fn each_missing_piece_keeps_the_skybox() {
        for gpu in [
            GpuCaps {
                compute_shaders: false,
                ..GpuCaps::WEBGPU
            },
            GpuCaps {
                rgba16f_storage: false,
                ..GpuCaps::WEBGPU
            },
            GpuCaps {
                storage_textures_per_stage: 0,
                ..GpuCaps::WEBGPU
            },
            GpuCaps::default(),
        ] {
            assert!(!gpu.atmosphere_works(), "{gpu:?}");
            assert_eq!(Sky::choose(true, true, gpu), Sky::Skybox);
        }
    }

    #[test]
    fn simple_is_flat_and_the_atmosphere_only_when_wanted() {
        assert_eq!(Sky::choose(false, true, GpuCaps::WEBGPU), Sky::Flat);
        assert_eq!(Sky::choose(true, false, GpuCaps::WEBGPU), Sky::Skybox);
        assert_eq!(Sky::Atmosphere.to_string(), "atmosphere");
    }
}
