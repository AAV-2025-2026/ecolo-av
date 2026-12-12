//! Grass blades on the world's grass (`graphics:=pretty`, TODO 280): the field, its
//! style and its wind are `world-look`'s (shared with the views in a browser); here only
//! the pictures' clock.
//!
//! The pictures' clock is the sim time they're stamped with, not the wall clock, so a
//! picture of the same pose at the same time is the same picture, run after run.

use std::time::Duration;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use camera_core::{Lawn, Season, SimWorld};

use crate::RenderError;

pub use world_look::grass::{for_camera, RADIUS};
pub use world_look::ros_to_bevy;

/// bevy_grass's plugins, for the app's start.
pub(crate) fn plugins() -> impl PluginGroup {
    world_look::grass::plugins(world_look::grass::ravensim_settings())
}

/// The wind and the clock, once at the start: a gentle breeze, and time that moves only
/// when a picture says so.
pub(crate) fn start(app: &mut App) {
    app.insert_resource(world_look::grass::wind());
    app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::ZERO));
    // A jump of a minute (a sim restarted, a pose from far on) still moves the wind by
    // all of it: the same stamp, the same wind.
    app.world_mut()
        .resource_mut::<Time<Virtual>>()
        .set_max_delta(Duration::from_secs(3600));
}

/// The pictures' clock: the sim time of the last picture.
#[derive(Debug, Default)]
pub(crate) struct Clock {
    at: Duration,
}

impl Clock {
    /// Before a picture stamped `stamp`: Bevy's next step moves time on to it.
    pub(crate) fn step_to(&mut self, ecs: &mut World, stamp: Duration) {
        let delta = stamp.saturating_sub(self.at);
        self.at = self.at.max(stamp);
        ecs.insert_resource(TimeUpdateStrategy::ManualDuration(delta));
    }

    /// After the step that drew it: still time while the copies come back.
    pub(crate) fn hold(ecs: &mut World) {
        ecs.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::ZERO));
    }
}

/// The field over the world's grass, or none when it has none: frosted at Christmas.
pub(crate) fn spawn_field(
    ecs: &mut World,
    world: &SimWorld,
    season: Season,
) -> Result<Option<Entity>, RenderError> {
    let Some(lawn) = Lawn::of(world).map_err(|e| RenderError::Mesh(e.to_string()))? else {
        return Ok(None);
    };
    Ok(Some(world_look::grass::spawn_field(ecs, &lawn, season)))
}
