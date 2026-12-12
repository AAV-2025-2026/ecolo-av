//! Grass blades on the world's grass (`graphics:=pretty`, TODO 280), drawn by GEMI's
//! [bevy_grass](https://github.com/GEMI/bevy-grass) (MIT, Bevy 0.20; WebGPU in a browser).
//!
//! | Part | Where |
//! |---|---|
//! | where blades grow: grass on top, nothing over it | `camera_core::lawn` (no engine, tested) |
//! | the blades: built near each camera on the GPU every picture, denser near, thinner far, none past the radius | bevy_grass's compute shaders |
//! | the wind | bevy_grass's; its clock is the user's (sim time in Ravensim) |
//!
//! bevy_grass grows blades up Bevy's +y; our world has z up, so the scene hangs under a
//! root turned by [`crate::ros_to_bevy`] and only the field sits in Bevy's own axes.

use bevy::prelude::*;
use bevy_grass::prelude::*;
use camera_core::{Grass, Lawn, Season};

/// How far from each camera blades are drawn in Ravensim, m: past it the grass is its grain.
pub const RADIUS: f32 = 80.0;
/// The car's cameras with [`Grass::Light`]: a third of the blades, out to 40 m.
const LIGHT_DENSITY: f32 = 0.35;
const LIGHT_RADIUS: f32 = 40.0;

/// The campus's grass: bevy_grass's lawn, a little longer (8 to 18 cm) and sparser (60 a
/// square metre, so a camera's 600,000 blades reach its edge), in the ground picture's
/// greens (`tools/campus_world.py` `grass`), so the blades melt into it far off.
#[must_use]
pub fn campus_lawn() -> GrassStyle {
    GrassStyle {
        blade: GrassBlade {
            height: Vec2::new(0.08, 0.18),
            width: 0.012,
            root_color: Color::srgb(0.14, 0.26, 0.08),
            tip_color: Color::srgb(0.40, 0.58, 0.22),
            root_occlusion: 0.3,
            ..GrassStyle::LAWN.blade
        },
        density: 60.0,
        ..GrassStyle::LAWN
    }
}

/// Christmas's grass: bevy_grass's frosted meadow, shorter (6 to 16 cm, poking through the
/// snow) and half as many as [`campus_lawn`].
#[must_use]
pub fn frosted_lawn() -> GrassStyle {
    GrassStyle {
        blade: GrassBlade {
            height: Vec2::new(0.06, 0.16),
            width: 0.012,
            ..GrassStyle::FROSTED_MEADOW.blade
        },
        density: 30.0,
        species: std::borrow::Cow::Borrowed(&[]),
        ..GrassStyle::FROSTED_MEADOW
    }
}

/// bevy_grass's plugins with these settings (Ravensim: [`GrassSettings::HIGH`] out to
/// [`RADIUS`]; a browser a tier lower, as bevy_grass advises).
pub fn plugins(settings: GrassSettings) -> impl PluginGroup {
    GrassPlugins
        .set(GrassPlugin {
            settings,
            ..default()
        })
        // Our own grain carries the grass past the last blade.
        .build()
        .disable::<FarGrassPlugin>()
}

/// Ravensim's settings: [`GrassSettings::HIGH`] out to [`RADIUS`].
#[must_use]
pub fn ravensim_settings() -> GrassSettings {
    GrassSettings {
        radius: RADIUS,
        ..GrassSettings::HIGH
    }
}

/// The views in a browser: [`GrassSettings::MEDIUM`] out to 60 m (bevy_grass: "grass
/// costs more in a browser than natively on the same GPU, so start a tier lower there").
#[must_use]
pub fn browser_settings() -> GrassSettings {
    GrassSettings {
        radius: 60.0,
        ..GrassSettings::MEDIUM
    }
}

/// The wind: a gentle breeze.
#[must_use]
pub fn wind() -> GrassWind {
    GrassWind {
        strength: 0.35,
        ..GrassWind::BREEZE
    }
}

/// The field over a lawn: frosted at Christmas.
pub fn spawn_field(ecs: &mut World, lawn: &Lawn, season: Season) -> Entity {
    let [w, h] = lawn.size();
    let [cx, cy] = lawn.centre();
    let cell = lawn.cell as f32;
    // A field's point is (x, z) from its middle, in Bevy's axes: map x, and map -y.
    let at = |p: Vec2| lawn.height_at(cx + f64::from(p.x), cy - f64::from(p.y));
    let field = {
        let mut styles = ecs.resource_mut::<Assets<GrassStyle>>();
        let style = match season {
            Season::None => campus_lawn(),
            Season::Christmas => frosted_lawn(),
        };
        GrassField::new(Vec2::new(w as f32, h as f32), style, &mut styles)
    };
    let field = {
        let mut images = ecs.resource_mut::<Assets<Image>>();
        field
            .with_ground_from_fn(&mut images, cell, |p| at(p).unwrap_or(f32::NAN))
            .with_density_from_fn(
                &mut images,
                cell,
                |p| {
                    if at(p).is_some() {
                        1.0
                    } else {
                        0.0
                    }
                },
            )
    };
    ecs.spawn((
        field,
        Transform::from_xyz(cx as f32, 0.0, -cy as f32),
        Name::new("grass blades"),
    ))
    .id()
}

/// A camera's share of the blades: the car's cameras lighter with [`Grass::Light`].
#[must_use]
pub fn for_camera(grass: Grass, sees_car: bool) -> Option<GrassCamera> {
    (grass == Grass::Light && !sees_car).then(|| GrassCamera {
        radius: Some(LIGHT_RADIUS),
        density_scale: Some(LIGHT_DENSITY),
        ..default()
    })
}
