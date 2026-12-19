//! The settings `stands_twin` gives Ravensim's loop: what the twin needs (the truth, the
//! IMU, the GPS), always with `sensor_noise:=plain`.
//!
//! The stands model feeds the real car on its stands (STANDS data), so it names
//! [`NoiseProfile::Plain`] rather than taking "the default": a change to Ravensim's default
//! never reaches the real car (physics and sensor parts, section 10, G9). Its streams are
//! checked against those saved before that design's step 1 (`tests/plain_streams.rs`).

use std::path::PathBuf;

use sim_core::math::Pose;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{Geometry, Mounts, Rates, SensorNoise, Settings};
use sim_core::world::World;

/// m/s²: the stands model's gravity. Ravensim's became 9.81 on 17 Dec (RavenBody DQ4);
/// the stands model keeps the 9.8 it had (DQ10), so the real car's stands data is today's.
pub const GRAVITY: f64 = 9.8;

/// The world as the stands model runs it: `world` with the stands model's own gravity.
#[must_use]
pub fn stands_world(world: World) -> World {
    World {
        gravity: GRAVITY,
        ..world
    }
}

/// The twin's step, s: Ravensim's own.
pub const STEP: f64 = 0.001;

/// What `stands_twin`'s parameters say (vehicle.yaml's numbers, through stands.launch.py).
#[derive(Debug, Clone, PartialEq)]
pub struct TwinSettings {
    /// m.
    pub wheelbase: f64,
    /// m.
    pub track: f64,
    /// m.
    pub wheel_radius: f64,
    /// The IMU's mount: m, rad.
    pub imu_xyz: [f64; 3],
    /// rad.
    pub imu_rpy: [f64; 3],
    /// The GPS antenna's place, m.
    pub gps_xyz: [f64; 3],
    /// m: the highest step a wheel rolls up (1.0: the real wheels never stop for a kerb);
    /// 0 or less: flat ground.
    pub ground_step: f64,
    /// The noise's seed.
    pub seed: u64,
    /// The campus's world file.
    pub world_file: Option<PathBuf>,
}

impl TwinSettings {
    /// Ravensim's settings for the twin: the truth (50 Hz), the IMU (50 Hz) and the GPS
    /// (5 Hz), no clock, no odometry, no joints, no lidar, no body; plain noise.
    #[must_use]
    pub fn settings(&self) -> Settings {
        let mount = |xyz: [f64; 3], rpy: [f64; 3]| Pose::from_xyz_rpy(xyz, rpy);
        Settings {
            step_ns: (STEP * 1e9) as u64,
            geometry: Geometry {
                wheelbase: self.wheelbase,
                track: self.track,
                wheel_radius: self.wheel_radius,
            },
            mounts: Mounts {
                imu: mount(self.imu_xyz, self.imu_rpy),
                gps: mount(self.gps_xyz, [0.0; 3]),
                lidar: Pose::IDENTITY,
                radar: Pose::IDENTITY,
            },
            // Only what the twin gives: the truth, the IMU and the GPS.
            rates: Rates {
                clock: 0.0,
                odom: 0.0,
                joints: 0.0,
                ..Rates::default()
            },
            noise: SensorNoise::default(),
            // Named, never "the default": the real car's stands data stays today's.
            profile: NoiseProfile::Plain,
            components: Components::default(),
            lidar: None,
            radar: None,
            seed: self.seed,
            threads: 1,
            world_file: self.world_file.clone(),
            body: None,
            ground_step: (self.ground_step > 0.0).then_some(self.ground_step),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_twin_is_always_plain() {
        let twin = TwinSettings {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
            imu_xyz: [0.49, 0.0, 1.44],
            imu_rpy: [0.0; 3],
            gps_xyz: [0.0, 0.0, 1.4],
            ground_step: 1.0,
            seed: 11,
            world_file: None,
        };
        let s = twin.settings();
        assert_eq!(s.profile, NoiseProfile::Plain);
        assert_eq!(s.noise, SensorNoise::default());
        assert_eq!(
            (s.rates.clock, s.rates.imu, s.rates.navsat),
            (0.0, 50.0, 5.0)
        );
        assert_eq!(s.ground_step, Some(1.0));
        let flat = TwinSettings {
            ground_step: 0.0,
            ..twin
        };
        assert_eq!(flat.settings().ground_step, None);
    }

    #[test]
    fn the_stands_keep_their_own_gravity() {
        assert_eq!(stands_world(World::flat(10.0)).gravity, 9.8);
        assert_ne!(
            sim_core::world::GRAVITY,
            GRAVITY,
            "Ravensim's moved on (DQ4)"
        );
    }
}
