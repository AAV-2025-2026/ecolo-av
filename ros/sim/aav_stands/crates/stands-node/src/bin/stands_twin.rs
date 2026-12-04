//! stands_twin: the real car on its stands, driven on the campus (the digital twin, step 7).
//!
//! The rear wheels spin in the air and the steering turns; this node moves a twin of the
//! car on the campus world by them, and gives the IMU and GPS stand-ins what the car would
//! feel there. Ravensim's own loop (sim-core) does the IMU, the GPS and the ground; the
//! twin's body is `stands-core`'s `TwinCar`, moved at the wheels' speed and the steering
//! that `car-model` gives for the command. Its clock is the node's: the wall on the car,
//! `/clock` with `use_sim_time` (the virtual check).
//!
//! Subscribes  /vehicle/odom          nav_msgs/Odometry: the wheels' speed (twist.linear.x);
//!                                    silent for wheel_timeout, the twin stands still
//!             /ego/actuator_cmd      ackermann_msgs/AckermannDriveStamped: the steering
//!                                    command (drive.steering_angle, rad, + left)
//! Publishes   /vehicle/sim/truth     nav_msgs/Odometry, 50 Hz, map: where the twin is
//!             /vehicle/sim/imu       sensor_msgs/Imu, 50 Hz, imu_link (sim_imu reads it)
//!             /vehicle/sim/navsat    sensor_msgs/NavSatFix, 5 Hz, gps_link (sim_gps reads it)
//!             /system/source         aav_interfaces/DataSource, latched, once: the IMU and
//!                                    the GPS (/sensors/imu/data_raw, /sensors/gps/fix) are
//!                                    STANDS
//!
//! Parameters  world (the campus's SDF file), models (folders for model://, ':'-separated),
//!             vehicle_yaml (the car model's numbers), start_x, start_y, start_yaw (m, rad:
//!             where the twin starts on the campus), wheelbase, track, wheel_radius,
//!             imu_xyz, imu_rpy, gps_xyz (vehicle.yaml's), wheel_timeout (0.5 s),
//!             ground_step (1.0 m: the twin rides the ground and rolls over kerbs, as the
//!             real wheels never stop for one), seed (11)
//!
//! No services, no calls. stands.launch.py (aav_stands) sets the parameters.

use std::{
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::Duration,
};

use anyhow::{anyhow, Context as _, Result};
use car_model::ActuatorConfig;
use rclrs::*;
use ros_env::ackermann_msgs::msg::AckermannDriveStamped;
use ros_env::geometry_msgs::msg::{
    Point, Pose as PoseMsg, PoseWithCovariance, Quaternion, Twist, TwistWithCovariance, Vector3,
};
use ros_env::nav_msgs::msg::Odometry as OdometryMsg;
use ros_env::sensor_msgs::msg::{Imu, NavSatFix, NavSatStatus};
use sim_core::math::{Pose, Rot3};
use sim_core::sim::{
    Geometry, ImuReading, Mounts, Odometry, Output, Rates, SensorNoise, Settings, Simulator,
};
use sim_core::world::{Surfaces, World};
use stands_core::twin::{Twin, TwinCar, Wheels};
use stands_node::{announce_stands, header, now_ns, three};

/// The twin's step, s: Ravensim's own.
const STEP: f64 = 0.001;
/// How often the loop wakes to catch up with the clock.
const TICK: Duration = Duration::from_millis(5);
/// The most steps one wake takes (1 s): a stalled clock never floods the topics.
const MOST_STEPS: u32 = 1000;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("stands_twin")?;
    let p = Params::declare(&node)?;

    let world_file = PathBuf::from(p.world.get().as_ref());
    let models: Vec<PathBuf> = p
        .models
        .get()
        .split(':')
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .collect();
    let world = World::load(&world_file, &models, Surfaces::Visual).with_context(|| {
        format!(
            "world:={} (pixi run campus --to-orin)",
            world_file.display()
        )
    })?;
    let vehicle = p.vehicle_yaml.get();
    let config = if vehicle.is_empty() {
        ActuatorConfig::default()
    } else {
        ActuatorConfig::from_vehicle_yaml(vehicle.as_ref())
            .with_context(|| format!("vehicle_yaml:={vehicle}"))?
    };
    let twin = Twin::new(config, STEP)?;
    let mount = |xyz: [f64; 3], rpy: [f64; 3]| Pose::from_xyz_rpy(xyz, rpy);
    let settings = Settings {
        step_ns: (STEP * 1e9) as u64,
        geometry: Geometry {
            wheelbase: p.wheelbase.get(),
            track: p.track.get(),
            wheel_radius: p.wheel_radius.get(),
        },
        mounts: Mounts {
            imu: mount(
                three("imu_xyz", p.imu_xyz.get())?,
                three("imu_rpy", p.imu_rpy.get())?,
            ),
            gps: mount(three("gps_xyz", p.gps_xyz.get())?, [0.0; 3]),
            lidar: Pose::IDENTITY,
            radar: Pose::IDENTITY,
        },
        // Only what the twin gives: the truth, the IMU and the GPS (no clock, no joints).
        rates: Rates {
            clock: 0.0,
            odom: 0.0,
            joints: 0.0,
            ..Rates::default()
        },
        noise: SensorNoise::default(),
        lidar: None,
        radar: None,
        seed: p.seed.get() as u64,
        threads: 1,
        world_file: Some(world_file.clone()),
        body: None,
        ground_step: (p.ground_step.get() > 0.0).then(|| p.ground_step.get()),
    };
    let start = (p.start_x.get(), p.start_y.get(), p.start_yaw.get());
    let sim = Simulator::new(
        settings,
        world,
        Box::new(TwinCar::new(twin.wheelbase())),
        start,
    );
    log_info!(
        node.logger(),
        "stands_twin: the car on its stands drives the campus ({}) from ({:.1}, {:.1}, {:.2} rad); \
         its IMU and GPS are STANDS",
        world_file.display(),
        start.0,
        start.1,
        start.2
    );

    let clock = node.get_clock();
    let inputs = Arc::new(Mutex::new(Inputs::default()));
    let heard = Arc::clone(&inputs);
    let odom_clock = clock.clone();
    let _odom = node.create_subscription("/vehicle/odom", move |msg: OdometryMsg| {
        if let Ok(mut i) = heard.lock() {
            i.wheels
                .heard(msg.twist.twist.linear.x, now_ns(&odom_clock));
        }
    })?;
    let steered = Arc::clone(&inputs);
    let _cmd =
        node.create_subscription("/ego/actuator_cmd", move |msg: AckermannDriveStamped| {
            let angle = f64::from(msg.drive.steering_angle);
            if let (true, Ok(mut i)) = (angle.is_finite(), steered.lock()) {
                i.steer = angle;
            }
        })?;
    let out = Outputs {
        truth: node.create_publisher("/vehicle/sim/truth")?,
        imu: node.create_publisher("/vehicle/sim/imu")?,
        navsat: node.create_publisher("/vehicle/sim/navsat")?,
    };
    let _announced = announce_stands(
        &node,
        now_ns(&clock),
        &[
            ("imu", "/sensors/imu/data_raw"),
            ("gps", "/sensors/gps/fix"),
        ],
    )?;

    let stop = Arc::new(AtomicBool::new(false));
    let running = Arc::clone(&stop);
    let timeout_ns = (p.wheel_timeout.get().max(0.0) * 1e9) as u64;
    let logger = node.logger().clone();
    let looping = std::thread::Builder::new()
        .name("stands_twin".into())
        .spawn(move || {
            run(Loop {
                sim,
                twin,
                inputs,
                out,
                clock,
                timeout_ns,
                stop: running,
                logger,
            })
        })?;

    let commands = Arc::clone(executor.commands());
    let halting = Arc::clone(&stop);
    ctrlc::set_handler(move || {
        halting.store(true, Ordering::Relaxed);
        commands.halt_spinning();
    })?;
    executor.spin(SpinOptions::default()).first_error()?;
    stop.store(true, Ordering::Relaxed);
    looping
        .join()
        .map_err(|_| anyhow!("the twin's loop panicked"))?
}

/// The wheels and the steering command, as last heard.
#[derive(Default)]
struct Inputs {
    wheels: Wheels,
    steer: f64,
}

struct Outputs {
    truth: Publisher<OdometryMsg>,
    imu: Publisher<Imu>,
    navsat: Publisher<NavSatFix>,
}

struct Loop {
    sim: Simulator,
    twin: Twin,
    inputs: Arc<Mutex<Inputs>>,
    out: Outputs,
    clock: Clock,
    timeout_ns: u64,
    stop: Arc<AtomicBool>,
    logger: Logger,
}

/// Step the twin with the node's clock: each wake, as many 1 ms steps as the clock moved.
fn run(mut l: Loop) -> Result<()> {
    // A simulated clock starts at 0 until /clock ticks: wait for it.
    let mut t0 = 0;
    while t0 == 0 && !l.stop.load(Ordering::Relaxed) {
        std::thread::sleep(TICK);
        t0 = now_ns(&l.clock);
    }
    while !l.stop.load(Ordering::Relaxed) {
        std::thread::sleep(TICK);
        let now = now_ns(&l.clock);
        if now < t0 + l.sim.time_ns() {
            continue;
        }
        let (speed, steer) = {
            let i = l
                .inputs
                .lock()
                .map_err(|_| anyhow!("the inputs' lock is poisoned"))?;
            (i.wheels.speed(now, l.timeout_ns), i.steer)
        };
        let mut steps = 0;
        while t0 + l.sim.time_ns() < now && steps < MOST_STEPS {
            let command = l.twin.command(speed, steer)?;
            let outputs = l.sim.step(&command);
            publish(&l.out, t0 + l.sim.time_ns(), outputs, &l.logger);
            steps += 1;
        }
    }
    Ok(())
}

fn publish(out: &Outputs, ns: u64, outputs: Vec<Output>, logger: &Logger) {
    for o in outputs {
        let sent = match o {
            Output::Truth(truth) => out.truth.publish(odometry(ns, &truth)),
            Output::Imu(reading) => out.imu.publish(imu(ns, &reading)),
            Output::NavSat(fix) => out.navsat.publish(NavSatFix {
                header: header(ns, "gps_link"),
                status: NavSatStatus {
                    status: NavSatStatus::STATUS_FIX,
                    service: NavSatStatus::SERVICE_GPS,
                },
                latitude: fix.latitude,
                longitude: fix.longitude,
                altitude: fix.altitude,
                ..Default::default()
            }),
            _ => Ok(()),
        };
        if let Err(e) = sent {
            log_warn!(logger.throttle(Duration::from_secs(2)), "publish: {e}");
        }
    }
}

fn quaternion([x, y, z, w]: [f64; 4]) -> Quaternion {
    Quaternion { x, y, z, w }
}

fn odometry(ns: u64, o: &Odometry) -> OdometryMsg {
    OdometryMsg {
        header: header(ns, "map"),
        child_frame_id: "base_link".into(),
        pose: PoseWithCovariance {
            pose: PoseMsg {
                position: Point {
                    x: o.x,
                    y: o.y,
                    z: o.z,
                },
                orientation: quaternion(Rot3::from_rpy(o.roll, o.pitch, o.yaw).quaternion()),
            },
            ..Default::default()
        },
        twist: TwistWithCovariance {
            twist: Twist {
                linear: Vector3 {
                    x: o.speed,
                    y: 0.0,
                    z: 0.0,
                },
                angular: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: o.yaw_rate,
                },
            },
            ..Default::default()
        },
    }
}

fn imu(ns: u64, r: &ImuReading) -> Imu {
    let v = |p: sim_core::math::Vec3| Vector3 {
        x: p.x,
        y: p.y,
        z: p.z,
    };
    Imu {
        header: header(ns, "imu_link"),
        orientation: quaternion(r.orientation),
        angular_velocity: v(r.angular_velocity),
        linear_acceleration: v(r.linear_acceleration),
        ..Default::default()
    }
}

/// The node's parameters (read once). Keep alive as long as the node: rclrs undeclares a
/// parameter when its handle is dropped.
struct Params {
    world: ReadOnlyParameter<Arc<str>>,
    models: ReadOnlyParameter<Arc<str>>,
    vehicle_yaml: ReadOnlyParameter<Arc<str>>,
    start_x: ReadOnlyParameter<f64>,
    start_y: ReadOnlyParameter<f64>,
    start_yaw: ReadOnlyParameter<f64>,
    wheelbase: ReadOnlyParameter<f64>,
    track: ReadOnlyParameter<f64>,
    wheel_radius: ReadOnlyParameter<f64>,
    imu_xyz: ReadOnlyParameter<Arc<[f64]>>,
    imu_rpy: ReadOnlyParameter<Arc<[f64]>>,
    gps_xyz: ReadOnlyParameter<Arc<[f64]>>,
    wheel_timeout: ReadOnlyParameter<f64>,
    ground_step: ReadOnlyParameter<f64>,
    seed: ReadOnlyParameter<i64>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        let number = |name: &str, default: f64| -> Result<ReadOnlyParameter<f64>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        };
        let xyz = |name: &str| -> Result<ReadOnlyParameter<Arc<[f64]>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from([0.0; 3].as_slice()))
                .read_only()?)
        };
        let text = |name: &str| -> Result<ReadOnlyParameter<Arc<str>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from(""))
                .read_only()?)
        };
        Ok(Self {
            world: text("world")?,
            models: text("models")?,
            vehicle_yaml: text("vehicle_yaml")?,
            start_x: number("start_x", 0.0)?,
            start_y: number("start_y", 0.0)?,
            start_yaw: number("start_yaw", 0.0)?,
            wheelbase: number("wheelbase", 1.561)?,
            track: number("track", 0.75)?,
            wheel_radius: number("wheel_radius", 0.18)?,
            imu_xyz: xyz("imu_xyz")?,
            imu_rpy: xyz("imu_rpy")?,
            gps_xyz: xyz("gps_xyz")?,
            wheel_timeout: number("wheel_timeout", 0.5)?,
            ground_step: number("ground_step", 1.0)?,
            seed: node.declare_parameter("seed").default(11).read_only()?,
        })
    }
}
