//! sim_imu: Ravensim's IMU, made to read like the car's.
//!
//! The Python node's port (`aav_sim_models` sim_imu.py, until 17 Dec).
//!
//! Subscribes  vehicle/sim/imu        sensor_msgs/Imu: Ravensim's IMU, turn rates and
//!                                    acceleration as a real one feels them
//!             vehicle/sim/odom       nav_msgs/Odometry: the speed, and from it the car's
//!                                    acceleration (only with accel_from odometry)
//! Publishes   sensors/imu/data_raw   sensor_msgs/Imu, imu_link, with covariances and no
//!                                    orientation, like the car's IMU (imu_node)
//!             system/source          aav_interfaces/DataSource, latched, once: this IMU
//!                                    (/sensors/imu/data_raw) is SIM, or STANDS
//! Parameters  gyro_stddev (0.02 rad/s), accel_stddev (0.2 m/s²): the covariances
//!             (Ravensim adds the noise); model_file (empty; a sensor model file, or its
//!             name: its covariances at model_rate Hz, 200, with model_noise's overrides,
//!             YAML text), imu_x (m ahead of base_link), gyro_bias (0 rad/s added to the
//!             turn rate; live), accel_from (simulator, or odometry: forward and sideways
//!             worked out from the odometry, with seed's noise), seed (3), fault.imu (ok;
//!             stop, freeze, nan: live), source (sim or stands)
//! No services, no calls. One process of its own, so the IMU is never late behind another
//! sensor.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/sim_imu/health (DiagnosticArray, 1 Hz).

use anyhow::{Context as _, Result};
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::Imu;
use sim_node::{announce, seconds, shared, spin, FaultParam, Source};
use sim_parts::fault::{Change, Sensor};
use sim_parts::imu::{body_acceleration, covariances, AccelFrom, Speedometer};
use sim_parts::Noise;
use watch_rclrs::Watch;

struct State {
    fault: FaultParam<Imu>,
    speedometer: Speedometer,
    noise: Noise,
}

fn nan(msg: &mut Imu, _: Change) {
    for v in [&mut msg.angular_velocity, &mut msg.linear_acceleration] {
        v.x = f64::NAN;
        v.y = f64::NAN;
        v.z = f64::NAN;
    }
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("sim_imu")?;
    let watch = Watch::new(&node)?;
    let number = |name: &str, default: f64| -> Result<ReadOnlyParameter<f64>> {
        Ok(node.declare_parameter(name).default(default).read_only()?)
    };
    let text = |name: &str, default: &str| -> Result<ReadOnlyParameter<std::sync::Arc<str>>> {
        Ok(node
            .declare_parameter(name)
            .default(default.into())
            .read_only()?)
    };
    let gyro_std = number("gyro_stddev", 0.02)?;
    let accel_std_p = number("accel_stddev", 0.2)?;
    let model_file = text("model_file", "")?;
    let model_rate = number("model_rate", 200.0)?;
    let model_noise = text("model_noise", "")?;
    let accel_std = accel_std_p.get();
    let (gyro_var, accel_var) = covariances(
        gyro_std.get(),
        accel_std,
        &model_file.get(),
        model_rate.get(),
        &model_noise.get(),
    )
    .context("sim_imu's covariances")?;
    let seed: ReadOnlyParameter<i64> = node.declare_parameter("seed").default(3).read_only()?;
    let imu_x_p = number("imu_x", 0.0)?;
    let imu_x = imu_x_p.get();
    let gyro_bias: MandatoryParameter<f64> = node
        .declare_parameter("gyro_bias")
        .default(0.0)
        .mandatory()?;
    let accel_from_p = text("accel_from", "simulator")?;
    let from_odometry = accel_from_p
        .get()
        .parse::<AccelFrom>()
        .map_err(anyhow::Error::msg)?
        == AccelFrom::Odometry;
    let state = shared(State {
        fault: FaultParam::declare(&node, Sensor::Imu)?,
        speedometer: Speedometer::default(),
        noise: Noise::new(seed.get() as u64),
    });

    let publisher = node.create_publisher::<Imu>("sensors/imu/data_raw")?;
    let odometry = state.clone();
    let _odom = node.create_subscription(
        "vehicle/sim/odom",
        watch.sub("vehicle/sim/odom", move |msg: Odometry| {
            if let Ok(mut s) = odometry.lock() {
                s.speedometer
                    .update(msg.twist.twist.linear.x, seconds(&msg.header.stamp));
            }
        }),
    )?;
    let logger = node.logger().clone();
    let _imu = node.create_subscription(
        "vehicle/sim/imu",
        watch.sub("vehicle/sim/imu", move |mut msg: Imu| {
            let Ok(mut s) = state.lock() else { return };
            msg.header.frame_id = "imu_link".into();
            let meter = s.speedometer;
            if from_odometry && meter.ready() {
                // The old way: the car's acceleration from the odometry, plus noise.
                let (fwd, left) =
                    body_acceleration(meter.accel, meter.speed, msg.angular_velocity.z, 0.0, imu_x);
                msg.linear_acceleration.x = fwd + s.noise.gauss(accel_std);
                msg.linear_acceleration.y = left + s.noise.gauss(accel_std);
            }
            msg.angular_velocity.z += gyro_bias.get();
            // Like the real IMU (imu_node): no orientation, and -1 says so.
            msg.orientation.x = 0.0;
            msg.orientation.y = 0.0;
            msg.orientation.z = 0.0;
            msg.orientation.w = 1.0;
            msg.orientation_covariance = [0.0; 9];
            msg.orientation_covariance[0] = -1.0;
            for i in [0, 4, 8] {
                msg.angular_velocity_covariance[i] = gyro_var;
                msg.linear_acceleration_covariance[i] = accel_var;
            }
            let stamp = msg.header.stamp.clone();
            if let Some(mut out) = s.fault.apply(msg, seconds(&stamp), nan) {
                out.header.stamp = stamp; // a frozen sensor still looks alive
                if let Err(e) = publisher.publish(out) {
                    log_warn!(&logger, "the IMU: {e}");
                }
            }
        }),
    )?;
    let (source, _source_p) = Source::declare(
        &node,
        "sim",
        &[("sim", Source::Sim), ("stands", Source::Stands)],
    )?;
    let _announced = announce(
        &node,
        "system/source",
        source,
        &[("imu", "/sensors/imu/data_raw")],
    )?;
    spin(executor)
}
