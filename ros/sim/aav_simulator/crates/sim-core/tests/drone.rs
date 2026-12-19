//! The sample drone (`aav_sim_models/robots/quad`) in Ravensim's loop (RavenBody step 8,
//! CUJ 5): read from its URDF, it flies its mission (take off, hold its height, fly to a
//! point, land), its truth carries its height, and its IMU feels its rotors (g, hovering).

use std::path::Path;

use sim_core::car::Command;
use sim_core::drone::{Airframe, Drone, Leg, Mission};
use sim_core::lidar::LidarSpec;
use sim_core::math::{Pose, Vec3};
use sim_core::scene::Mesh;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{Body, Geometry, Mounts, Output, Rates, SensorNoise, Settings, Simulator};
use sim_core::urdf::{Robot, Urdf};
use sim_core::vehicle::{Physics, Vehicle};
use sim_core::world::{World, GRAVITY};

fn quad() -> Robot {
    let file =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../aav_sim_models/robots/quad/quad.urdf");
    let text = std::fs::read_to_string(&file).expect("the sample drone's URDF");
    Robot::from_urdf(&Urdf::parse(&text).expect("a URDF")).expect("a robot")
}

/// The node's defaults, as for our car: what the drone's own settings replace.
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

fn simulator(world: World, mission: &str) -> Simulator {
    let robot = quad();
    let mut settings = robot.settings(&node_defaults(), 21);
    // The IMU without noise: the test reads what it feels.
    settings.profile = NoiseProfile::Plain;
    settings.noise = SensorNoise {
        gyro: 0.0,
        accel: 0.0,
        ..SensorNoise::default()
    };
    let drone = Drone::new(Airframe::quad(robot.mass))
        .with_mission(mission.parse::<Mission>().expect("a mission"));
    Simulator::with_vehicle(settings, world, Vehicle::Drone(drone), (0.0, 0.0, 0.0))
}

const STILL: Command = Command::Twist {
    speed: 0.0,
    yaw_rate: 0.0,
};

#[test]
fn the_quad_reads_as_a_drone_with_no_lidar() {
    let robot = quad();
    assert_eq!(robot.name, "quad");
    assert!((robot.mass - 1.5).abs() < 1e-9, "{}", robot.mass);
    assert!(robot.wheels.is_none());
    let settings = robot.settings(&node_defaults(), 21);
    assert!(settings.lidar.is_none() && settings.radar.is_none());
}

#[test]
fn it_flies_its_mission_and_lands_where_it_was_sent() {
    let mut sim = simulator(World::flat(200.0), "takeoff 3; hold 2; goto 10 5; land");
    assert_eq!(sim.vehicle().physics(), Physics::Drone);
    let mut heights = Vec::new();
    let mut hover_imu = Vec::new();
    for _ in 0..60_000 {
        let leg = sim
            .vehicle()
            .drone()
            .and_then(|d| d.mission())
            .and_then(Mission::leg);
        for out in sim.step(&STILL) {
            match out {
                Output::Truth(t) => heights.push(t.z),
                Output::Imu(r) if leg == Some(Leg::Hold(2.0)) => {
                    hover_imu.push(r.linear_acceleration)
                }
                _ => {}
            }
        }
        if leg.is_none() {
            break;
        }
    }
    let drone = sim.vehicle().drone().expect("a drone");
    let s = drone.drone_state();
    assert!(s.landed, "{s:?}");
    assert!((s.position.x - 10.0).abs() < 0.2 && (s.position.y - 5.0).abs() < 0.2);
    let top = heights.iter().copied().fold(0.0_f64, f64::max);
    assert!((2.9..3.3).contains(&top), "the truth's highest: {top}");
    assert!(
        heights.last().is_some_and(|z| *z < 0.05),
        "{:?}",
        heights.last()
    );
    // Hovering, its IMU reads its rotors holding it up: g along its own up.
    assert!(!hover_imu.is_empty());
    // (Settling into the hold it still slows a little: each reading within 1 m/s², the
    // mean within 0.1.)
    let n = hover_imu.len() as f64;
    let mean = hover_imu.iter().fold(Vec3::default(), |m, a| m + *a) * (1.0 / n);
    assert!((mean.z - GRAVITY).abs() < 0.1, "{mean:?}");
    for a in &hover_imu {
        assert!((a.z - GRAVITY).abs() < 1.0, "{a:?}");
        assert!(a.x.abs() < 0.5 && a.y.abs() < 0.5, "{a:?}");
    }
}

#[test]
fn a_wall_in_its_way_stops_it() {
    let mut world = World::flat(200.0);
    // A wall 10 m high across its path, 5 m ahead.
    world.scene.place(
        "wall",
        &Mesh::cuboid(Vec3::new(0.4, 20.0, 10.0)),
        &Pose::new(Vec3::new(5.0, 0.0, 5.0), sim_core::math::Rot3::IDENTITY),
    );
    let mut sim = simulator(world, "takeoff 2; goto 10 0");
    let mut hit = false;
    for _ in 0..20_000 {
        hit |= sim
            .step(&STILL)
            .iter()
            .any(|o| matches!(o, Output::Contact(_)));
    }
    assert!(hit);
    let x = sim
        .vehicle()
        .drone()
        .expect("a drone")
        .drone_state()
        .position
        .x;
    assert!(x < 5.0, "went through the wall to {x}");
}
