//! The live map (the design's 3.6 and 3.7): in `odom`, filled by each cloud, its rays
//! cast, its counts halved every `half_life`, its fine voxels forgotten after `forget`.

use crate::grid::Level;
use crate::map::VoxelMap;
use crate::project::Band;
use crate::Vec3;

/// The live map's rules.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiveRules {
    /// m: rays are cast out to here (the design's 15 m).
    pub ray_reach: f64,
    /// s: every count halves this often (2 s).
    pub half_life: f64,
    /// s: a fine voxel not hit for this long is dropped (10 s).
    pub forget: f64,
}

impl Default for LiveRules {
    fn default() -> Self {
        LiveRules {
            ray_reach: 15.0,
            half_life: 2.0,
            forget: 10.0,
        }
    }
}

/// The level the costmap reads, and the rays are cast at: 0.25 m.
pub const COSTMAP_LEVEL: Level = match Level::new(1) {
    Some(level) => level,
    None => Level::FINEST,
};

/// The live map and when it last halved.
#[derive(Debug, Clone, Default)]
pub struct LiveMap {
    /// The map, in `odom`.
    pub map: VoxelMap,
    /// Its rules.
    pub rules: LiveRules,
    /// ms: the first cloud's time; the map's clock counts from it.
    start: Option<f64>,
    /// ms since the start: the last halving.
    halved: u64,
}

/// What one cloud did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Added {
    /// Points that went in.
    pub points: usize,
    /// Rays cast.
    pub rays: usize,
    /// Fine blocks dropped.
    pub dropped: usize,
}

impl LiveMap {
    /// An empty live map with `rules`.
    #[must_use]
    pub fn new(rules: LiveRules) -> Self {
        LiveMap {
            rules,
            ..LiveMap::default()
        }
    }

    /// One cloud: `points` in `odom`, the car (`base_link`) at `car` and the lidar at
    /// `lidar`, both in `odom`, the cloud's stamp `stamp` s. A cloud older than the first
    /// counts as the first.
    pub fn add(&mut self, points: &[Vec3], car: Vec3, lidar: Vec3, stamp: f64) -> Added {
        let start = *self.start.get_or_insert(stamp);
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "ms since the first cloud, clamped at 0"
        )]
        let now = ((stamp - start) * 1e3).max(0.0) as u64;
        let half_life = secs_to_ms(self.rules.half_life);
        if half_life > 0 && now >= self.halved + half_life {
            self.map.halve();
            self.halved = now;
        }
        let used = self.map.insert_cloud(points, car, now);
        let rays = self
            .map
            .cast(lidar, points, COSTMAP_LEVEL, self.rules.ray_reach, now);
        let dropped = self
            .map
            .forget(car, now.saturating_sub(secs_to_ms(self.rules.forget)));
        Added {
            points: used,
            rays,
            dropped,
        }
    }

    /// The costmap's cubes: each occupied 0.25 m voxel in `band`, in `base_link`.
    #[must_use]
    pub fn cubes(
        &self,
        to_base: impl Fn(Vec3) -> Vec3,
        road: impl Fn(f64, f64) -> f64,
        band: Band,
    ) -> Vec<Vec3> {
        self.map.band(COSTMAP_LEVEL, to_base, road, band)
    }
}

#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "a few seconds as ms, clamped at 0"
)]
fn secs_to_ms(s: f64) -> u64 {
    (s * 1e3).max(0.0) as u64
}
