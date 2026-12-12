//! The campus's street lamps in WORLD (`world_look::street_lamps`; the lamps come with the
//! map's `lamps/` chunks, `world_view::view`): each chunk's posts and heads drawn as it
//! comes and taken away as it goes; after dark (the sun 1 degree under the horizon and
//! lower, `camera_core::lamps::on_share`) the heads glow and pools of light lie under them.
//!
//! | | WebGPU build | WebGL2 build |
//! |---|---|---|
//! | posts, heads, glow, pools | yes | yes |
//! | real spot lights | the [`LIGHTS`] nearest the eye (within [`LIGHT_REACH`]), their pools hidden | none |
//!
//! Drawn only: no body (the lidar and NDT's map never see a lamp).
//!
//! With the lamps, the buildings' windows: a share lit after dark (`lamps::lit_windows`:
//! fewer after 23:00), each window and building its own (`world_look::facade::Windows`).

use std::collections::BTreeMap;

use bevy::{camera::visibility::RenderLayers, prelude::*};
use camera_core::lamps;
use world_look::street_lamps;

use crate::{overlay, scene, Model, MODEL};

/// Real lights at most (WebGPU): the frame's budget, with two cars' headlights beside.
pub const LIGHTS: usize = 12;
/// A lamp farther than this from the eye gets no real light, m.
pub const LIGHT_REACH: f64 = 120.0;
/// A lit window's brightness on the screen (linear, before the tone curve).
const WINDOW_GLOW: f32 = 0.55;
/// The eye moves this far before the lights move to the new nearest, m.
const MOVE_ON: f64 = 4.0;

/// What is drawn of the lamps.
#[derive(Resource, Default)]
struct Drawn {
    /// Each chunk's entities.
    chunks: BTreeMap<(i32, i32), Vec<Entity>>,
    /// The map's start they hang under (a new one: drawn again).
    root: Option<Entity>,
    /// The time of day lit, and how much on.
    sun_version: Option<u64>,
    /// Where the lights were placed for, and the lamps' count then.
    placed: Option<([f64; 2], u64)>,
}

pub struct LampsPlugin;

impl Plugin for LampsPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Drawn>()
            .add_systems(Update, sync_lamps.after(scene::sync_scene));
    }
}

fn sync_lamps(world: &mut World) {
    let Some(sky) = world.resource::<overlay::SkyNow>().0 else {
        return;
    };
    let Some(root) = world.resource::<scene::Scene>().root() else {
        return;
    };
    let mut drawn = world.remove_resource::<Drawn>().unwrap_or_default();
    // A new map's start: everything drawn went with the old root.
    if drawn.root != Some(root) {
        drawn = Drawn {
            root: Some(root),
            ..Drawn::default()
        };
        world.remove_resource::<street_lamps::LampLights>();
        let exposure = sky_look::exposure() * sky_look::sky_gain(sky);
        street_lamps::look(world, exposure);
        if cfg!(feature = "webgpu") {
            street_lamps::spawn_lights(world, LIGHTS, &RenderLayers::layer(MODEL), Some(root));
        }
    }
    // The time of day: how much on.
    let sun = world.resource::<overlay::SunChoice>().clone();
    let mut changed = false;
    if drawn.sun_version != Some(sun.version) {
        drawn.sun_version = Some(sun.version);
        let on = lamps::on_share(sun.position().light_direction());
        let exposure = sky_look::exposure() * sky_look::sky_gain(sky);
        street_lamps::set_on(world, on, exposure);
        // The buildings' windows: a share lit after dark, fewer late at night.
        world_look::facade::set_windows(
            world,
            world_look::facade::Windows {
                share: lamps::lit_windows(sun.clock_hours()) * on,
                glow: WINDOW_GLOW,
            },
        );
        changed = true;
    }
    // The chunks come and gone.
    let (new, gone) = world.resource_scope::<Model, _>(|_, mut model| {
        let new: Vec<((i32, i32), Vec<lamps::Lamp>)> = std::mem::take(&mut model.0.lamps_new)
            .into_iter()
            .filter_map(|k| model.0.lamps.get(&k).map(|l| (k, l.clone())))
            .collect();
        (new, std::mem::take(&mut model.0.lamps_gone))
    });
    for k in gone {
        for e in drawn.chunks.remove(&k).unwrap_or_default() {
            if let Ok(e) = world.get_entity_mut(e) {
                e.despawn();
            }
        }
    }
    for (k, found) in new {
        for e in drawn.chunks.remove(&k).unwrap_or_default() {
            if let Ok(e) = world.get_entity_mut(e) {
                e.despawn();
            }
        }
        let entities =
            street_lamps::spawn_chunk(world, &found, &RenderLayers::layer(MODEL), Some(root));
        drawn.chunks.insert(k, entities);
        changed = true;
    }
    // The nearest lamps' real lights (WebGPU), when the eye moved on or the lamps changed.
    let (eye, count) = {
        let model = &world.resource::<Model>().0;
        (model.focus.at, model.changes.lamps)
    };
    let moved = drawn
        .placed
        .is_none_or(|(at, n)| n != count || (at[0] - eye[0]).hypot(at[1] - eye[1]) > MOVE_ON);
    if changed || moved {
        drawn.placed = Some((eye, count));
        let lit = if cfg!(feature = "webgpu") {
            let nearest = {
                let model = &world.resource::<Model>().0;
                lamps::nearest(model.lamps.values().flatten(), eye, LIGHTS, LIGHT_REACH)
            };
            street_lamps::place_lights(world, &nearest)
        } else {
            Vec::new()
        };
        street_lamps::show_pools(world, &lit);
    }
    world.insert_resource(drawn);
}
