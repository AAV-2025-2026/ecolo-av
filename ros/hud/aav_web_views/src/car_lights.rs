//! The cars' lights in WORLD after dark (the same switch as the street lamps:
//! `camera_core::lamps::on_share`): two warm headlamps and two red tail lamps on every
//! car's body, glowing; on WebGPU the car followed and the one nearest the eye also throw
//! two spot lights each down the road ahead.
//!
//! | | WebGPU build | WebGL2 build |
//! |---|---|---|
//! | the head and tail lamps' glow, every car | yes | yes |
//! | headlight beams | the car followed and the nearest other ([`BEAMS`] cars) | none |

use bevy::{camera::visibility::RenderLayers, prelude::*};

use crate::{overlay, Model, MODEL};

/// Cars at most with real headlight beams: two lights each.
pub const BEAMS: usize = 2;
/// Where the lamps sit on the body (base_link: x forward, y left, z up), m: the body is
/// 2.8 m long round base_link, 1.4 m wide, its lower box 0.18 to 0.93 m up.
const HEAD: [f32; 3] = [1.405, 0.48, 0.72];
const TAIL: [f32; 3] = [-1.405, 0.52, 0.78];
/// A lamp's face: across and high, m.
const FACE: [f32; 2] = [0.26, 0.12];
/// Glow on the screen when on (linear, before the tone curve).
const HEAD_GLOW: f32 = 4.0;
const TAIL_GLOW: f32 = 0.8;
/// A headlamp's warm white, a tail lamp's red.
const HEAD_COLOUR: [f32; 3] = [1.0, 0.9, 0.75];
const TAIL_COLOUR: [f32; 3] = [1.0, 0.02, 0.01];
/// The beam: how bright the road 12 m ahead looks (linear, a white surface straight on),
/// its cone and its reach.
const BEAM_GLOW: f32 = 0.5;
const BEAM_AT: f32 = 12.0;
const BEAM_RANGE: f32 = 45.0;
/// How far the beams dip: tan of their angle below level.
const DIP: f32 = 0.06;

/// The lamps' shared materials and mesh.
#[derive(Resource, Clone)]
pub struct CarLamps {
    head: Handle<StandardMaterial>,
    tail: Handle<StandardMaterial>,
    face: Handle<Mesh>,
    /// How much on, 0 to 1, and the time of day it was set for.
    on: f32,
    version: Option<u64>,
}

/// A headlight beam (a spot light), on a car's body.
#[derive(Component)]
pub struct Beam;

/// The lamps' materials and mesh, made once.
pub fn lamps(
    world_lamps: &mut Option<CarLamps>,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) -> CarLamps {
    world_lamps
        .get_or_insert_with(|| CarLamps {
            head: materials.add(StandardMaterial {
                base_color: Color::srgb(0.85, 0.85, 0.8),
                perceptual_roughness: 0.2,
                // The glow through the cameras' exposure (Bevy's default leaves
                // emission out of it): `sync_car_lights` divides by the exposure.
                emissive_exposure_weight: 1.0,
                ..default()
            }),
            tail: materials.add(StandardMaterial {
                base_color: Color::srgb(0.45, 0.04, 0.04),
                perceptual_roughness: 0.3,
                // The glow through the cameras' exposure (Bevy's default leaves
                // emission out of it): `sync_car_lights` divides by the exposure.
                emissive_exposure_weight: 1.0,
                ..default()
            }),
            // A thin plate facing +x (forward); turned round for the tail.
            face: meshes.add(Cuboid::new(0.02, FACE[0], FACE[1])),
            on: 0.0,
            version: None,
        })
        .clone()
}

/// A car body's four lamps and (WebGPU) its two beams, under `car`.
pub fn add_to(car: &mut ChildSpawnerCommands, lamps: &CarLamps) {
    for side in [-1.0, 1.0] {
        car.spawn((
            Mesh3d(lamps.face.clone()),
            MeshMaterial3d(lamps.head.clone()),
            Transform::from_xyz(HEAD[0], side * HEAD[1], HEAD[2]),
            RenderLayers::layer(MODEL),
        ));
        car.spawn((
            Mesh3d(lamps.face.clone()),
            MeshMaterial3d(lamps.tail.clone()),
            Transform::from_xyz(TAIL[0], side * TAIL[1], TAIL[2]),
            RenderLayers::layer(MODEL),
        ));
        if cfg!(feature = "webgpu") {
            let ahead = Vec3::new(1.0, 0.0, -DIP).normalize();
            car.spawn((
                SpotLight {
                    color: Color::linear_rgb(HEAD_COLOUR[0], HEAD_COLOUR[1], HEAD_COLOUR[2]),
                    intensity: 0.0,
                    range: BEAM_RANGE,
                    radius: 0.05,
                    shadow_maps_enabled: false,
                    outer_angle: 0.5,
                    inner_angle: 0.22,
                    ..default()
                },
                Transform::from_xyz(HEAD[0] + 0.05, side * HEAD[1], HEAD[2])
                    .looking_to(ahead, Vec3::Z),
                Visibility::Hidden,
                RenderLayers::layer(MODEL),
                Beam,
            ));
        }
    }
}

/// A beam's power (Bevy's lumens) so a white surface [`BEAM_AT`] m ahead, straight on,
/// shows [`BEAM_GLOW`] on the screen, through the cameras' `exposure` (times their gain).
#[must_use]
pub fn beam_lumens(exposure: f32) -> f32 {
    let illuminance = BEAM_GLOW * std::f32::consts::PI / exposure.max(1e-9);
    illuminance * BEAM_AT * BEAM_AT * 4.0 * std::f32::consts::PI
}

/// The lamps' glow for the time of day, and which cars' beams are on: the one followed
/// and the nearest others to the eye, [`BEAMS`] in all.
pub fn sync_car_lights(
    sky: Res<overlay::SkyNow>,
    sun: Res<overlay::SunChoice>,
    model: Res<Model>,
    mut store: ResMut<crate::Bodies>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    cars: Query<(&Transform, &Children), Without<Beam>>,
    mut beams: Query<(&mut SpotLight, &mut Visibility), With<Beam>>,
) {
    let Some(sky) = sky.0 else {
        return;
    };
    let exposure = sky_look::exposure() * sky_look::sky_gain(sky);
    let Some(lamps) = store.lamps.as_mut() else {
        return;
    };
    if lamps.version != Some(sun.version) {
        lamps.version = Some(sun.version);
        lamps.on = camera_core::lamps::on_share(sun.position().light_direction());
        let glow = |c: [f32; 3], k: f32| {
            let k = k * lamps.on / exposure.max(1e-9);
            LinearRgba::rgb(c[0] * k, c[1] * k, c[2] * k)
        };
        if let Some(mut m) = materials.get_mut(&lamps.head) {
            m.emissive = glow(HEAD_COLOUR, HEAD_GLOW);
        }
        if let Some(mut m) = materials.get_mut(&lamps.tail) {
            m.emissive = glow(TAIL_COLOUR, TAIL_GLOW);
        }
    }
    if !cfg!(feature = "webgpu") {
        return;
    }
    let on = lamps.on;
    // The followed car first, then the others nearest the eye.
    let eye = model.0.focus.at;
    let mut order: Vec<(f64, Entity)> = store
        .by_name
        .iter()
        .filter_map(|(name, &e)| {
            let (t, _) = cars.get(e).ok()?;
            // The body is under the turn into Bevy's axes: back into the map's.
            let p = crate::TURN.inverse() * t.translation;
            let d = if name.is_empty() {
                -1.0
            } else {
                (f64::from(p.x) - eye[0]).hypot(f64::from(p.y) - eye[1])
            };
            Some((d, e))
        })
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0));
    let lumens = beam_lumens(exposure) * on;
    for (k, (_, car)) in order.into_iter().enumerate() {
        let lit = k < BEAMS && on > 0.0;
        let Ok((_, children)) = cars.get(car) else {
            continue;
        };
        for child in children.iter() {
            if let Ok((mut light, mut visible)) = beams.get_mut(child) {
                let want = if lit {
                    Visibility::Inherited
                } else {
                    Visibility::Hidden
                };
                if *visible != want {
                    *visible = want;
                }
                if (light.intensity - lumens).abs() > 1.0 {
                    light.intensity = lumens;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_brighter_camera_needs_less_beam() {
        assert!(beam_lumens(0.003) > beam_lumens(0.009));
        assert!((beam_lumens(0.003) / beam_lumens(0.006) - 2.0).abs() < 1e-3);
    }
}
