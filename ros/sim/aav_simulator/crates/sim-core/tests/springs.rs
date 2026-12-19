//! The body on springs in the loop (`body_springs:=true`; `car-model`'s `springs.rs`):
//! braking pitches the sensors nose down and settles; a steady turn rolls the body out
//! by the expected angle; rigid springs give today's streams exactly.
#![cfg(feature = "shared")]

use car_model::springs::{BodySprings, BodySpringsConfig, Mode, MountSpring};
use sim_core::car::{Command, TwistFollower};
use sim_core::lidar::LidarSpec;
use sim_core::math::Pose;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{
    Body, Geometry, Mounts, Odometry, Output, Rates, SensorNoise, Settings, Simulator,
};
use sim_core::springs::CarSprings;
use sim_core::world::World;

fn settings(lidar: bool) -> Settings {
    let at = |xyz, rpy| Pose::from_xyz_rpy(xyz, rpy);
    Settings {
        step_ns: 1_000_000,
        geometry: Geometry {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
        },
        mounts: Mounts {
            imu: at([0.49, 0.0, 1.44], [0.0; 3]),
            gps: at([0.0, 0.0, 1.4], [0.0; 3]),
            lidar: at([0.49, 0.0, 1.52], [0.0; 3]),
            radar: at([1.8, 0.0, 0.45], [0.0; 3]),
        },
        rates: Rates::default(),
        noise: SensorNoise {
            gyro: 0.0,
            accel: 0.0,
            ..SensorNoise::default()
        },
        profile: NoiseProfile::Plain,
        components: Components::default(),
        lidar: lidar.then_some(LidarSpec::ROOF),
        radar: None,
        seed: 7,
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

fn springy() -> BodySpringsConfig {
    BodySpringsConfig {
        pitch: Mode {
            frequency: 1.8,
            damping: 0.4,
            gyration: 0.6,
        },
        roll: Mode {
            frequency: 2.2,
            damping: 0.3,
            gyration: 0.4,
        },
        heave: Mode {
            frequency: 2.0,
            damping: 0.4,
            gyration: 0.0,
        },
        cg_height: 0.55,
        cg_x: 0.7,
        mounts: vec![MountSpring {
            link: "imu_link".into(),
            frequency: 8.0,
            damping: 0.08,
            length: 0.22,
        }],
        ..BodySpringsConfig::default()
    }
}

fn sim(springs: Option<BodySpringsConfig>, lidar: bool) -> Simulator {
    let car = Box::new(TwistFollower::new(1.561, 0.5));
    let mut sim = Simulator::new(settings(lidar), World::flat(400.0), car, (0.0, 0.0, 0.0));
    if let Some(cfg) = springs {
        sim.set_springs(Box::new(CarSprings(BodySprings::new(cfg))));
    }
    sim.start();
    sim
}

/// Speed up to 3 m/s, hold, then slow at 3 m/s² to a stop at 4 s, and wait.
fn braking(t: f64) -> Command {
    let speed = match t {
        t if t < 1.0 => 3.0 * t,
        t if t < 3.0 => 3.0,
        t if t < 4.0 => 3.0 - 3.0 * (t - 3.0),
        _ => 0.0,
    };
    Command::Twist {
        speed,
        yaw_rate: 0.0,
    }
}

/// The body's pitch (rad) and the IMU's pitch each time they speak.
fn drive(
    sim: &mut Simulator,
    seconds: f64,
    command: impl Fn(f64) -> Command,
) -> Vec<(f64, Odometry, f64)> {
    let mut seen = Vec::new();
    let mut imu_pitch = 0.0;
    for i in 0..(seconds * 1000.0) as usize {
        let t = i as f64 * 1e-3;
        for o in sim.step(&command(t)) {
            match o {
                Output::Imu(r) => {
                    let [x, y, z, w] = r.orientation;
                    imu_pitch = pitch_of(x, y, z, w);
                }
                Output::Body(b) => seen.push((t, b, imu_pitch)),
                _ => {}
            }
        }
    }
    seen
}

fn pitch_of(x: f64, y: f64, z: f64, w: f64) -> f64 {
    (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin()
}

#[test]
fn braking_pitches_the_sensors_nose_down_and_settles() {
    let cfg = springy();
    let want = cfg.steady_pitch(-3.0);
    let mut sim = sim(Some(cfg), false);
    let seen = drive(&mut sim, 8.0, braking);
    let during: Vec<_> = seen
        .iter()
        .filter(|(t, _, _)| (3.6..4.0).contains(t))
        .collect();
    // Braking at 3 m/s² for a second: the nose is down near its steady pitch.
    for (t, body, imu) in &during {
        assert!(
            body.pitch > 0.5 * want,
            "{t}: pitch {} want {want}",
            body.pitch
        );
        assert!(*imu > 0.3 * want, "{t}: the IMU's pitch {imu}");
    }
    // Stopped for 4 s at ζ 0.4: flat again.
    let (_, last, _) = *seen.last().expect("the body spoke");
    assert!(
        last.pitch.abs() < 1e-3 * want.max(1e-3) + 1e-5,
        "{}",
        last.pitch
    );
    // The truth (base_link, on the ground) never pitched.
    let flat = sim.base_link().rotation.rpy().1;
    assert!(flat.abs() < 1e-12);
}

#[test]
fn a_steady_turn_rolls_out_by_the_expected_angle() {
    let cfg = springy();
    let (speed, yaw_rate) = (3.0, 0.5);
    let want = cfg.steady_roll(speed * yaw_rate);
    let mut sim = sim(Some(cfg), false);
    let seen = drive(&mut sim, 8.0, |t| Command::Twist {
        speed: (3.0 * t).min(speed),
        yaw_rate: if t < 1.0 { 0.0 } else { yaw_rate },
    });
    let (_, last, _) = *seen.last().expect("the body spoke");
    // A left turn leans the body out, to the right: + roll, left side up.
    assert!(want > 0.0);
    assert!(
        (last.roll - want).abs() < 0.02 * want,
        "roll {} want {want}",
        last.roll
    );
}

#[test]
fn rigid_springs_give_todays_streams_exactly() {
    let rigid = BodySpringsConfig {
        cg_height: 0.55,
        cg_x: 0.7,
        ..BodySpringsConfig::default()
    };
    let mut plain = sim(None, true);
    let mut sprung = sim(Some(rigid), true);
    let turns = |t: f64| Command::Twist {
        speed: (1.5 * t).min(2.5),
        yaw_rate: if t > 2.0 { 0.3 } else { 0.0 },
    };
    let mut bodies = 0;
    for i in 0..3000_u32 {
        let t = f64::from(i) * 1e-3;
        let a = plain.step(&turns(t));
        let b: Vec<Output> = sprung
            .step(&turns(t))
            .into_iter()
            .filter(|o| {
                let body = matches!(o, Output::Body(_));
                bodies += usize::from(body);
                !body
            })
            .collect();
        assert_eq!(a, b, "at {t} s");
    }
    assert!(bodies > 0);
}

/// The IMU's forward reading against the plane's acceleration and gravity's tilt alone:
/// what is left is the body's own turn and the mast, felt at the IMU (level body, D16).
fn lever_residuals(springs: Option<BodySpringsConfig>) -> Vec<(f64, f64)> {
    let mut sim = sim(springs, false);
    let mut out = Vec::new();
    let mut speed = (0.0, 0.0); // (t, v) of the newest truth
    let mut accel = 0.0;
    for i in 0..6000usize {
        let t = i as f64 * 1e-3;
        for o in sim.step(&braking(t)) {
            match o {
                Output::Truth(odom) => {
                    if t > speed.0 {
                        accel = (odom.speed - speed.1) / (t - speed.0);
                    }
                    speed = (t, odom.speed);
                }
                Output::Imu(r) => {
                    let [x, y, z, w] = r.orientation;
                    let pitch = pitch_of(x, y, z, w);
                    let felt = r.linear_acceleration.x;
                    let plane_and_gravity = accel * pitch.cos() - 9.80665 * pitch.sin();
                    out.push((t, felt - plane_and_gravity));
                }
                _ => {}
            }
        }
    }
    out
}

#[test]
fn the_imu_feels_the_body_turning_on_its_springs() {
    let worst = |r: &[(f64, f64)], from: f64, to: f64| {
        r.iter()
            .filter(|(t, _)| (from..to).contains(t))
            .map(|(_, v)| v.abs())
            .fold(0.0, f64::max)
    };
    let flat = lever_residuals(None);
    let sprung = lever_residuals(Some(springy()));
    // A flat body: the plane and gravity explain the reading (the 50 Hz differences aside).
    assert!(worst(&flat, 3.05, 3.5) < 0.2, "{}", worst(&flat, 3.05, 3.5));
    // On springs, as the stop starts the body turns nose down fast: the IMU, high above
    // its pivot, feels that too.
    assert!(
        worst(&sprung, 3.0, 3.5) > 0.5,
        "{}",
        worst(&sprung, 3.0, 3.5)
    );
}
