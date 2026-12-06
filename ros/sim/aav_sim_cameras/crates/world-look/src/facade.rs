//! Carleton's buildings, pretty (Ben, 5 Dec: "make them look correct"): their walls tinted
//! each its own colour, their windows glass with the sky in them.
//!
//! | Part | Here |
//! |---|---|
//! | which shapes | [`is_facade`]: the campus's facade meshes (`brick_punched`, `glass`...: `tools/campus_world.py`) |
//! | the wall | the picture (grey) times the corner's colour: the building's own tint |
//! | the windows | where the picture's alpha is 0: untinted dark glass, smooth, the sky's colour by Fresnel (as the water's) |
//! | a glass curtain wall (`glass`) | its panes tinted too: the tint is the glass's colour |
//! | after dark ([`Windows`], [`set_windows`]) | a share of the windows lit, warm (now and then an office's cooler white): each window its own, each building its own (its tint), the same every run; emission only |
//!
//! One material of our own ([`FacadeMaterial`]: Bevy's `StandardMaterial` with
//! `facade.wesl` after it), on WebGPU and WebGL2 alike. Simple pictures never use it: there
//! a facade is a plain `StandardMaterial`, its picture's alpha ignored, matte.

use bevy::{
    asset::embedded_asset,
    pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin},
    prelude::*,
    render::{
        render_asset::RenderAssets,
        render_resource::{AsBindGroup, AsBindGroupShaderType, ShaderType},
        texture::GpuImage,
    },
    shader::ShaderRef,
};

use crate::water::SkyGlow;

/// A facade's material: Bevy's standard one, then `facade.wesl`.
pub type FacadeMaterial = ExtendedMaterial<StandardMaterial, Facade>;

const SHADER: &str = "embedded://world_look/facade.wesl";

/// Families of the campus's facade pictures (`tools/campus_world.py` FACADES): a mesh named
/// `<family>_<windows>`.
const FAMILIES: [&str; 5] = ["brick_", "precast_", "concrete_", "metal_", "stone_"];

/// Adds [`FacadeMaterial`]. Without it, [`crate::spawn_shape`] draws the facades with a
/// plain material, as the simple pictures do.
#[derive(Debug, Default, Clone, Copy)]
pub struct FacadePlugin;

impl Plugin for FacadePlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "facade.wesl");
        app.add_plugins(MaterialPlugin::<FacadeMaterial>::default());
    }
}

/// Whether a shape is one of the campus's facades (by its own name), and whether its
/// glass takes the tint (a glass curtain wall: `glass`).
#[must_use]
pub fn is_facade(name: &str) -> Option<Glass> {
    let own = camera_core::winter::own_name(name);
    if own == "glass" {
        Some(Glass::Tinted)
    } else if FAMILIES.iter().any(|f| own.starts_with(f)) {
        Some(Glass::Clear)
    } else {
        None
    }
}

/// A facade's glass: its building's tint, or its own dark grey.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Glass {
    /// Windows in a wall: their own colour, whatever the wall's.
    #[default]
    Clear,
    /// A glass curtain wall: the tint is the glass's colour.
    Tinted,
}

/// The facade part of [`FacadeMaterial`].
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
#[uniform(100, FacadeUniform)]
pub struct Facade {
    /// Whether the glass takes the tint.
    #[reflect(ignore)]
    pub glass: Glass,
    /// The sky it shows.
    #[reflect(ignore)]
    pub sky: SkyGlow,
    /// Its windows lit after dark.
    #[reflect(ignore)]
    pub windows: Windows,
}

/// The windows lit after dark: the share of them, and how bright on the screen (linear,
/// before the tone curve). None by day ([`Windows::default`]); the views set it from the
/// time of day (`camera_core::lamps::lit_windows`).
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq)]
pub struct Windows {
    /// 0 to 1.
    pub share: f32,
    /// A lit window's brightness.
    pub glow: f32,
}

/// Lights `windows` in every facade drawn and every one drawn after.
pub fn set_windows(ecs: &mut World, windows: Windows) {
    ecs.insert_resource(windows);
    let mut materials = ecs.resource_mut::<Assets<FacadeMaterial>>();
    let ids: Vec<_> = materials.ids().collect();
    for id in ids {
        if let Some(mut m) = materials.get_mut(id) {
            if m.extension.windows != windows {
                m.extension.windows = windows;
            }
        }
    }
}

/// [`Facade`] as `facade.wesl` reads it: all `vec4`, so WebGL2's 16-byte rule holds.
#[derive(Clone, Copy, Debug, ShaderType)]
pub struct FacadeUniform {
    sky: Vec4,
    look: Vec4,
}

impl AsBindGroupShaderType<FacadeUniform> for Facade {
    fn as_bind_group_shader_type(&self, _images: &RenderAssets<GpuImage>) -> FacadeUniform {
        self.uniform()
    }
}

impl Facade {
    /// What the shader is given.
    #[must_use]
    pub fn uniform(&self) -> FacadeUniform {
        let [r, g, b] = self.sky.colour;
        let brightest = r.max(g).max(b).max(1e-3);
        FacadeUniform {
            sky: Vec4::new(r / brightest, g / brightest, b / brightest, self.sky.gain),
            look: Vec4::new(
                f32::from(u8::from(self.glass == Glass::Tinted)),
                self.windows.share,
                self.windows.glow,
                0.0,
            ),
        }
    }
}

impl MaterialExtension for Facade {
    fn fragment_shader() -> ShaderRef {
        SHADER.into()
    }
}

/// A facade's material: `base` (its picture, bumps, roughness), then its glass.
pub(crate) fn material(
    ecs: &mut World,
    base: StandardMaterial,
    glass: Glass,
) -> Handle<FacadeMaterial> {
    let sky = ecs.get_resource::<SkyGlow>().copied().unwrap_or_default();
    let windows = ecs.get_resource::<Windows>().copied().unwrap_or_default();
    ecs.resource_mut::<Assets<FacadeMaterial>>()
        .add(FacadeMaterial {
            base,
            extension: Facade {
                glass,
                sky,
                windows,
            },
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_campus_facades_are_found_by_name_and_nothing_else() {
        assert_eq!(is_facade("campus/link/glass"), Some(Glass::Tinted));
        assert_eq!(
            is_facade("campus/link/visual/brick_punched"),
            Some(Glass::Clear)
        );
        assert_eq!(is_facade("campus/link/metal_ribbon"), Some(Glass::Clear));
        // Unstyled buildings keep their old look; roofs and the rest are no facades.
        for name in [
            "campus/link/brick",
            "campus/link/stone",
            "campus/link/roof_flat",
            "campus/link/roof_metal",
            "campus/link/fabric",
            "road/glassy",
        ] {
            assert_eq!(is_facade(name), None, "{name}");
        }
    }

    #[test]
    fn the_uniform_says_whether_the_glass_is_tinted() {
        let facade = Facade {
            glass: Glass::Tinted,
            sky: SkyGlow::default(),
            windows: Windows::default(),
        };
        let u = facade.uniform();
        assert_eq!(u.look.x, 1.0);
        // By day no window is lit.
        assert_eq!((u.look.y, u.look.z), (0.0, 0.0));
        let night = Facade {
            windows: Windows {
                share: 0.4,
                glow: 0.8,
            },
            ..facade.clone()
        };
        assert_eq!((night.uniform().look.y, night.uniform().look.z), (0.4, 0.8));
        assert!((u.sky.z - 1.0).abs() < 1e-6, "the sky's brightest is 1");
        let clear = Facade {
            glass: Glass::Clear,
            ..facade
        };
        assert_eq!(clear.uniform().look.x, 0.0);
    }
}
