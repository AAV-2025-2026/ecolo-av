//! A [`SimWorld`] as Bevy entities: meshes, materials, the sky, the sun (`world-look`,
//! shared with the views in a browser).
//!
//! [`Graphics::Simple`] draws as Gazebo did: plain colours, a flat sky, the sun's shadows.
//! [`Graphics::Pretty`] adds (`camera_core::pretty`): grain on the ground (a small picture
//! made in code, laid in metres), each surface's own roughness, the campus's bump maps, a
//! sky, a warm sun and a blue-grey ambient, and shadows further out. The sky is Bevy's
//! [`Atmosphere`](bevy::light::Atmosphere) ([`Sky::Atmosphere`]: the sky's colour, the
//! sun's colour through the air and the haze over distance, all from where the sun is), or
//! where the adapter can't run it ([`Sky::Skybox`]), a skybox with haze and the sun's glow
//! and distance fog in the haze's colour.

use bevy::{camera::visibility::RenderLayers, prelude::*};
use camera_core::{Graphics, Season, SimWorld};
use world_look::{Disk, Dressing, Shadows};

use crate::{CarRoot, RenderError, Sky};

/// Spawns the world under `root` (ROS's axes in Bevy's); returns every entity, to remove
/// them when the world changes. `cameras` get the `sky` (and lose any other).
#[expect(clippy::too_many_arguments)]
pub(crate) fn spawn(
    ecs: &mut World,
    world: &SimWorld,
    car_layer: usize,
    graphics: Graphics,
    sky: Sky,
    cameras: &[Entity],
    root: Entity,
    season: Season,
) -> Result<Vec<Entity>, RenderError> {
    let pretty = graphics == Graphics::Pretty;
    let mut out = world_look::spawn_light(
        ecs,
        world,
        pretty,
        season,
        sky,
        cameras,
        world_look::ros_to_bevy(),
        &Shadows::ravensim(pretty),
        RenderLayers::from_layers(&[0, car_layer]),
        Some(root),
    );
    // Pretty, the lane map's paint in place of the world's own paint shapes.
    let lane_paint = pretty && !world.markings.is_empty();
    let dressing = Dressing {
        lane_paint,
        ..Dressing::ravensim(graphics, season)
    };
    for shape in &world.shapes {
        out.push(spawn_shape(
            ecs,
            shape,
            RenderLayers::layer(0),
            Some(root),
            dressing,
        )?);
    }
    if lane_paint {
        out.extend(world_look::markings::spawn(
            ecs,
            &world.markings,
            &RenderLayers::layer(0),
            Some(root),
        ));
    }
    if !world.car.is_empty() {
        let root = ecs
            .spawn((
                CarRoot,
                Transform::default(),
                Visibility::default(),
                ChildOf(root),
            ))
            .id();
        out.push(root);
        for shape in &world.car {
            spawn_shape(
                ecs,
                shape,
                RenderLayers::layer(car_layer),
                Some(root),
                Dressing::ravensim(graphics, Season::None),
            )?;
        }
    }
    Ok(out)
}

/// One shape, its files from the disk.
pub(crate) fn spawn_shape(
    ecs: &mut World,
    shape: &camera_core::Shape,
    layers: RenderLayers,
    parent: Option<Entity>,
    dressing: Dressing,
) -> Result<Entity, RenderError> {
    Ok(world_look::spawn_shape(
        ecs, shape, layers, parent, dressing, &Disk,
    )?)
}
