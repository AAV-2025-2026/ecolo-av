//! The lidar's, the radar's and the wheels' components in the loop (RavenBody step 4;
//! physics and sensor parts, step 3): `plain` ignores them; `measured` takes each from its
//! slot, on its own seed.

use sim_core::car::{Command, TwistFollower};
use sim_core::lidar::{Dropout, LidarSpec, Scan};
use sim_core::math::Pose;
use sim_core::sensors::wheels::{WheelModel, WheelsComponent};
use sim_core::sensors::{Components, NoiseProfile, RayComponent};
use sim_core::sim::{
    Body, Geometry, Mounts, Odometry, Output, Rates, SensorNoise, Settings, Simulator,
};
use sim_core::world::World;

fn settings(profile: NoiseProfile, components: Components) -> Settings {
    let at = |xyz| Pose::from_xyz_rpy(xyz, [0.0; 3]);
    Settings {
        step_ns: 1_000_000,
        geometry: Geometry {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
        },
        mounts: Mounts {
            imu: at([0.49, 0.0, 1.44]),
            gps: at([0.0, 0.0, 1.4]),
            lidar: at([0.49, 0.0, 1.52]),
            radar: at([1.8, 0.0, 0.45]),
        },
        rates: Rates::default(),
        noise: SensorNoise::default(),
        profile,
        components,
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

fn noisy_lidar() -> RayComponent {
    RayComponent {
        range_white: 0.06,
        dropout: Some(Dropout {
            base: 0.2,
            range_k: 0.0,
            glancing: 0.0,
            glancing_angle: 1.5,
        }),
        rate: 5.0,
        seed: 12,
        mount_error: Pose::IDENTITY,
    }
}

fn components() -> Components {
    Components {
        lidar: Some(noisy_lidar()),
        radar: Some(RayComponent {
            range_white: 0.2,
            dropout: None,
            rate: 20.0,
            seed: 13,
            mount_error: Pose::IDENTITY,
        }),
        wheels: Some(WheelsComponent {
            model: WheelModel {
                counts_per_rev: 8,
                wheel_radius: 0.18,
                window: 0.5,
                ..WheelModel::default()
            },
            seed: 14,
        }),
        ..Components::default()
    }
}

/// Every output of `secs` s under `command`.
fn run(settings: Settings, command: Command, secs: f64) -> Vec<Output> {
    let mut sim = Simulator::new(
        settings,
        World::flat(200.0),
        Box::new(TwistFollower::new(1.561, 0.5)),
        (0.0, 0.0, 0.0),
    );
    let mut out = sim.start();
    for _ in 0..(secs * 1000.0).round() as usize {
        out.extend(sim.step(&command));
    }
    out
}

fn scans(out: &[Output]) -> (Vec<&Scan>, Vec<&Scan>) {
    let lidar = out
        .iter()
        .filter_map(|o| match o {
            Output::Lidar(s) => Some(s),
            _ => None,
        })
        .collect();
    let radar = out
        .iter()
        .filter_map(|o| match o {
            Output::Radar(s) => Some(s),
            _ => None,
        })
        .collect();
    (lidar, radar)
}

const STILL: Command = Command::Twist {
    speed: 0.0,
    yaw_rate: 0.0,
};

#[test]
fn plain_ignores_the_components() {
    let today = run(
        settings(NoiseProfile::Plain, Components::default()),
        STILL,
        0.5,
    );
    let with = run(settings(NoiseProfile::Plain, components()), STILL, 0.5);
    assert_eq!(today, with);
}

#[test]
fn measured_takes_each_from_its_slot() {
    let out = run(settings(NoiseProfile::Measured, components()), STILL, 1.0);
    let (lidar, radar) = scans(&out);
    // The slot's rates over 1 s, time 0 too: the lidar at 5 Hz (plain's 10), the radar at 20.
    assert_eq!((lidar.len(), radar.len()), (6, 21));
    assert_eq!(lidar[0].spec.noise, 0.06);
    assert_eq!(radar[0].spec.noise, 0.2, "the radar's noise from its slot");
    // A fifth of the ground's hits are lost: the lowest ring (all ground) has holes.
    let lowest = &lidar[0].ranges[..1800];
    let lost = lowest.iter().filter(|r| r.is_infinite()).count() as f64 / 1800.0;
    assert!((lost - 0.2).abs() < 0.04, "{lost}");
}

#[test]
fn a_lidar_component_leaves_the_imus_stream_alone() {
    let imu = |c: Components| -> Vec<Output> {
        run(settings(NoiseProfile::Measured, c), STILL, 0.3)
            .into_iter()
            .filter(|o| matches!(o, Output::Imu(_)))
            .collect()
    };
    assert_eq!(imu(Components::default()), imu(components()));
}

#[test]
fn measured_wheels_read_whole_edges() {
    let slow = Command::Twist {
        speed: 0.1,
        yaw_rate: 0.0,
    };
    let out = run(settings(NoiseProfile::Measured, components()), slow, 10.0);
    let odom: Vec<Odometry> = out
        .iter()
        .filter_map(|o| match o {
            Output::Odom(v) => Some(*v),
            _ => None,
        })
        .collect();
    let step = std::f64::consts::TAU * 0.18 / 8.0 / 0.5;
    for o in &odom {
        let edges = o.speed / step;
        assert!((edges - edges.round()).abs() < 1e-9, "{}", o.speed);
    }
    assert!(odom.iter().any(|o| o.speed == 0.0) && odom.iter().any(|o| o.speed > 0.0));
    // The distance still adds up, to within one edge.
    let last = odom.last().map_or(0.0, |o| o.x);
    assert!((last - 1.0).abs() < 0.15, "{last}");
}
