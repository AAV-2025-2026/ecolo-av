//! The sample robot (`aav_sim_models/robots/rover`) in Ravensim's loop (RavenBody step 7,
//! CUJ 4 with our own robot standing in for a partner's): read from its URDF, driven by a
//! twist as a differential drive, seen by its own lidar, stopped by a wall.

use std::path::Path;

use sim_core::car::Command;
use sim_core::diff_drive::{DiffDrive, DiffDriveLimits};
use sim_core::lidar::LidarSpec;
use sim_core::math::{Pose, Rot3, Vec3};
use sim_core::scene::Mesh;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{Body, Geometry, Mounts, Output, Rates, SensorNoise, Settings, Simulator};
use sim_core::urdf::{Robot, SensorKind, Urdf};
use sim_core::vehicle::{Physics, Vehicle};
use sim_core::world::World;

fn rover() -> Robot {
    let file = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../aav_sim_models/robots/rover/rover.urdf");
    let text = std::fs::read_to_string(&file).expect("the sample robot's URDF");
    Robot::from_urdf(&Urdf::parse(&text).expect("a URDF")).expect("a robot")
}

/// The node's defaults, as for our car: what the robot's own settings replace.
fn node_defaults() -> Settings {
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
        lidar: Some(LidarSpec::ROOF),
        radar: Some(LidarSpec::RADAR),
        seed: 1,
        threads: 2,
        world_file: None,
        body: Some(Body {
            length: 2.0,
            width: 1.0,
            rear_overhang: 0.2,
            height: 1.5,
        }),
        ground_step: Some(0.1),
    }
}

fn simulator(world: World) -> Simulator {
    let robot = rover();
    let settings = robot.settings(&node_defaults(), 21);
    let track = robot.wheels.map_or(0.4, |w| w.track);
    Simulator::with_vehicle(
        settings,
        world,
        Vehicle::DiffDrive(DiffDrive::new(DiffDriveLimits::for_track(track))),
        (0.0, 0.0, 0.0),
    )
}

fn drive(sim: &mut Simulator, speed: f64, yaw_rate: f64, secs: f64) -> Vec<Output> {
    let command = Command::Twist { speed, yaw_rate };
    let mut out = Vec::new();
    for _ in 0..(secs * 1000.0).round() as usize {
        out.extend(sim.step(&command));
    }
    out
}

#[test]
fn the_rover_reads_as_a_small_two_wheeled_robot() {
    let r = rover();
    let w = r.wheels.expect("two wheels");
    assert!((w.track - 0.45).abs() < 1e-9 && (w.radius - 0.1).abs() < 1e-9);
    assert!((r.body.length - 0.6).abs() < 1e-9 && (r.body.width - 0.45).abs() < 0.06);
    let s = r.settings(&node_defaults(), 21);
    assert_eq!(s.radar, None, "no radar in its URDF");
    let lidar = s.lidar.expect("its own lidar");
    assert_eq!(
        (lidar.h_samples, lidar.v_samples, lidar.range_max),
        (720, 1, 15.0)
    );
    assert_eq!(s.components.imu.rate, 100.0);
    assert!(r.mount(SensorKind::Gps).is_some());
    assert_eq!("diff_drive".parse(), Ok(Physics::DiffDrive));
}

#[test]
fn a_twist_drives_it_and_it_turns_on_the_spot() {
    let mut sim = simulator(World::flat(200.0));
    sim.start();
    drive(&mut sim, 1.0, 0.0, 3.0);
    let at = sim.car();
    // 1 m/s² for 1 s, then 1 m/s for 2 s: 2.5 m.
    assert!((at.x - 2.5).abs() < 0.01 && at.y.abs() < 1e-6, "{at:?}");
    drive(&mut sim, 0.0, 1.0, 2.0);
    let spun = sim.car();
    // It slows from 1 m/s at 1 m/s² (up to 0.5 m on its arc), turning about its wheels.
    assert!(
        (spun.x - at.x).hypot(spun.y) < 0.55,
        "it turns about its own wheels: {spun:?}"
    );
    assert!(spun.yaw > 1.5, "{spun:?}");
    assert_eq!(sim.vehicle().physics(), Physics::DiffDrive);
}

#[test]
fn its_own_lidar_sees_a_wall_and_the_wall_stops_it() {
    let mut world = World::flat(200.0);
    world.scene.place(
        "wall",
        &Mesh::cuboid(Vec3::new(0.2, 6.0, 2.0)),
        &Pose::new(Vec3::new(3.0, 0.0, 1.0), Rot3::IDENTITY),
    );
    let mut sim = simulator(world);
    sim.start();
    let out = drive(&mut sim, 0.0, 0.0, 0.2);
    let scan = out
        .iter()
        .find_map(|o| match o {
            Output::Lidar(s) => Some(s),
            _ => None,
        })
        .expect("a scan");
    // Straight ahead (the middle of 720 rays): the wall's face, 2.9 m from the lidar at 0.15.
    let ahead = scan.ranges[360];
    assert!((ahead - 2.75).abs() < 0.05, "{ahead}");
    let out = drive(&mut sim, 1.0, 0.0, 6.0);
    assert!(out.iter().any(|o| matches!(o, Output::Contact(_))));
    assert!(
        sim.car().x < 2.9 - 0.3 + 0.01,
        "its front stops at the wall: {:?}",
        sim.car()
    );
}

#[test]
fn its_tf_tree_starts_at_its_root_and_its_wheels_are_named() {
    let robot = rover();
    assert_eq!(robot.root, "base_link");
    assert!(
        (robot.root_height - 0.1).abs() < 1e-9,
        "{}",
        robot.root_height
    );
    assert_eq!(
        robot.wheel_joints,
        Some([
            "left_wheel_joint".to_string(),
            "right_wheel_joint".to_string()
        ])
    );
}
