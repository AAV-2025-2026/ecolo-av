//! Rapier in Ravensim's loop (`rapier:=true`): our car drives into a cone; without physics
//! the cone stops it, as always; with physics it pushes the cone, and the lidar's scene
//! carries the cone where Rapier put it.

use sim_core::car::{Command, TwistFollower};
use sim_core::lidar::LidarSpec;
use sim_core::math::{Pose, Rot3, Vec3};
use sim_core::scene::Mesh;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{Body, Geometry, Mounts, Output, Rates, SensorNoise, Settings, Simulator};
use sim_core::world::World;
use sim_rapier::Rapier;

const CAR: Body = Body {
    length: 2.0,
    width: 1.0,
    rear_overhang: 0.2,
    height: 1.5,
};

fn settings() -> Settings {
    Settings {
        step_ns: 1_000_000,
        geometry: Geometry {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
        },
        mounts: Mounts {
            imu: Pose::IDENTITY,
            gps: Pose::IDENTITY,
            lidar: Pose::IDENTITY,
            radar: Pose::IDENTITY,
        },
        rates: Rates::default(),
        noise: SensorNoise::default(),
        profile: NoiseProfile::Plain,
        components: Components::default(),
        lidar: None::<LidarSpec>,
        radar: None,
        seed: 1,
        threads: 1,
        world_file: None,
        body: Some(CAR),
        ground_step: Some(0.1),
    }
}

/// A cone's mesh: 0.3 x 0.3 x 0.7 m, its origin at its foot.
fn cone() -> Mesh {
    Mesh::cuboid(Vec3::new(0.3, 0.3, 0.7))
        .transformed(&Pose::new(Vec3::new(0.0, 0.0, 0.35), Rot3::IDENTITY))
}

fn drive(physics: bool) -> (Simulator, bool) {
    let car = Box::new(TwistFollower::new(1.561, 0.5));
    let mut sim = Simulator::new(settings(), World::flat(100.0), car, (0.0, 0.0, 0.0));
    if physics {
        sim.set_physics(Box::new(Rapier::new(sim.world().gravity, CAR)));
    }
    let at = Pose::new(Vec3::new(5.0, 0.0, 0.0), Rot3::IDENTITY);
    sim.place_pushable("cone", cone(), &at, 1.0);
    sim.start();
    let go = Command::Twist {
        speed: 1.5,
        yaw_rate: 0.0,
    };
    let mut hit = false;
    for _ in 0..6000 {
        hit |= sim
            .step(&go)
            .iter()
            .any(|o| matches!(o, Output::Hit { .. }));
    }
    (sim, hit)
}

#[test]
fn without_physics_the_cone_stops_the_car() {
    let (sim, hit) = drive(false);
    assert!(hit);
    assert!(!sim.has_physics());
    assert!(sim.car().x < 4.0, "{}", sim.car().x);
}

#[test]
fn with_physics_the_car_pushes_the_cone_and_the_scene_follows() {
    let (sim, hit) = drive(true);
    assert!(!hit, "a pushed cone is no wall");
    let x = sim.car().x;
    assert!(x > 7.0, "the car got to {x}");
    // The scene's cone (what the lidar sees) is ahead of the car's nose, not at 5 m.
    let ray = sim_core::scene::Ray {
        origin: Vec3::new(x + 1.85, 0.0, 0.3),
        direction: Vec3::new(1.0, 0.0, 0.0),
    };
    let ahead = sim.world().scene.cast_hit(&ray, 5.0);
    assert!(
        ahead.is_some_and(|h| h.name == Some("cone")),
        "the cone isn't in front of the car"
    );
}
