//! sim_gps: Ravensim's NavSat sensor, made to read like the car's GPS.
//!
//! The Python node's port (`aav_sim_models` sim_gps.py, until 17 Dec).
//!
//! Subscribes  vehicle/sim/navsat         sensor_msgs/NavSatFix: Ravensim's fix
//!             /vehicle/sim/truth         nav_msgs/Odometry: the car's true heading, speed
//!                                        and turn, for the receiver's velocity
//! Publishes   sensors/gps/fix            sensor_msgs/NavSatFix, gps_link: a FIX with its
//!                                        own covariance (gps_stddev), or with
//!                                        sensor_noise:=measured Ravensim's status and
//!                                        covariance, passed on as they came
//!             sensors/gps/fix_velocity   geometry_msgs/TwistWithCovarianceStamped,
//!                                        gps_link: the antenna's velocity east, north,
//!                                        up (m/s) with the receiver's noise, as ublox_gps;
//!                                        with each fix, only while the GPS has no fault
//!                                        (or drifts) and has a fix
//!             system/source              aav_interfaces/DataSource, latched, once: the
//!                                        GPS (/sensors/gps/fix) is SIM, or STANDS with
//!                                        source stands; after announce_delay s of wall
//!                                        time, if set
//! Parameters  gps_stddev (0.5 m), gps_speed_stddev (0.05 m/s), antenna_x, antenna_y (m
//!             from base_link), every (1: every fix; live), fault.gps (ok; stop, freeze,
//!             nan, jump, drift: live), seed (5: the velocity's noise), source (sim or
//!             stands), announce_delay (0 s)
//! No services, no calls. One process of its own.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/sim_gps/health (DiagnosticArray, 1 Hz).

use std::sync::Mutex;
use std::time::Duration;

use anyhow::Result;
use rclrs::*;
use ros_env::aav_interfaces::msg::DataSource;
use ros_env::geometry_msgs::msg::TwistWithCovarianceStamped;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::{NavSatFix, NavSatStatus};
use sim_node::{announce, seconds, shared, spin, FaultParam, Source};
use sim_parts::fault::{jumped, Change, Mode, Sensor, JUMP_NORTH};
use sim_parts::gps::{antenna_velocity, has_fix, position_covariance, simulator_says, yaw_of};
use sim_parts::Noise;
use watch_rclrs::Watch;

struct Gps {
    fault: FaultParam<NavSatFix>,
    noise: Noise,
    count: u64,
    truth: Option<Odometry>,
}

fn change(msg: &mut NavSatFix, how: Change) {
    match how {
        Change::Nan => {
            msg.latitude = f64::NAN;
            msg.longitude = f64::NAN;
            msg.altitude = f64::NAN;
        }
        Change::Jump => msg.latitude = jumped(msg.latitude, JUMP_NORTH),
        Change::Drift(metres) => msg.latitude = jumped(msg.latitude, metres),
    }
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("sim_gps")?;
    let watch = Watch::new(&node)?;
    let gps_std: ReadOnlyParameter<f64> = node
        .declare_parameter("gps_stddev")
        .default(0.5)
        .read_only()?;
    let speed_std_p: ReadOnlyParameter<f64> = node
        .declare_parameter("gps_speed_stddev")
        .default(0.05)
        .read_only()?;
    let seed: ReadOnlyParameter<i64> = node.declare_parameter("seed").default(5).read_only()?;
    let ax: ReadOnlyParameter<f64> = node
        .declare_parameter("antenna_x")
        .default(0.0)
        .read_only()?;
    let ay: ReadOnlyParameter<f64> = node
        .declare_parameter("antenna_y")
        .default(0.0)
        .read_only()?;
    let every: MandatoryParameter<i64> = node.declare_parameter("every").default(1).mandatory()?;
    let (stddev, speed_std, antenna) = (gps_std.get(), speed_std_p.get(), (ax.get(), ay.get()));
    let state = shared(Gps {
        fault: FaultParam::declare(&node, Sensor::Gps)?,
        noise: Noise::new(seed.get() as u64),
        count: 0,
        truth: None,
    });

    let fix_pub = node.create_publisher::<NavSatFix>("sensors/gps/fix")?;
    let vel_pub =
        node.create_publisher::<TwistWithCovarianceStamped>("sensors/gps/fix_velocity")?;
    let truthful = state.clone();
    let _truth = node.create_subscription(
        "/vehicle/sim/truth",
        watch.sub("/vehicle/sim/truth", move |msg: Odometry| {
            if let Ok(mut s) = truthful.lock() {
                s.truth = Some(msg);
            }
        }),
    )?;
    let logger = node.logger().clone();
    let _navsat = node.create_subscription(
        "vehicle/sim/navsat",
        watch.sub("vehicle/sim/navsat", move |mut msg: NavSatFix| {
            let Ok(mut s) = state.lock() else { return };
            s.count += 1;
            if s.count % every.get().max(1).unsigned_abs() != 0 {
                return;
            }
            msg.header.frame_id = "gps_link".into();
            if !simulator_says(msg.position_covariance_type) {
                msg.status.status = NavSatStatus::STATUS_FIX;
                msg.position_covariance = position_covariance(stddev);
                msg.position_covariance_type = NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
            }
            let stamp = msg.header.stamp.clone();
            let Some(mut out) = s.fault.apply(msg, seconds(&stamp), change) else {
                return;
            };
            out.header.stamp = stamp.clone(); // a frozen sensor still looks alive
            let fixed = has_fix(out.status.status);
            if let Err(e) = fix_pub.publish(out) {
                log_warn!(&logger, "the GPS: {e}");
            }
            let healthy = matches!(s.fault.mode(), Mode::Ok | Mode::Drift);
            let Some(truth) = s.truth.clone().filter(|_| healthy && fixed) else {
                return;
            };
            let q = &truth.pose.pose.orientation;
            let t = &truth.twist.twist;
            let (east, north) =
                antenna_velocity(yaw_of(q.x, q.y, q.z, q.w), t.linear.x, t.angular.z, antenna);
            let mut vel = TwistWithCovarianceStamped::default();
            vel.header.stamp = stamp;
            vel.header.frame_id = "gps_link".into();
            // East, north and up, each with the receiver's noise (none at 0 m/s).
            vel.twist.twist.linear.x = east + s.noise.gauss(speed_std);
            vel.twist.twist.linear.y = north + s.noise.gauss(speed_std);
            vel.twist.twist.linear.z = s.noise.gauss(speed_std);
            for i in [0, 7, 14] {
                vel.twist.covariance[i] = speed_std * speed_std;
            }
            vel.twist.covariance[21] = -1.0; // no turn rate, as ublox_gps
            if let Err(e) = vel_pub.publish(vel) {
                log_warn!(&logger, "the GPS's velocity: {e}");
            }
        }),
    )?;

    let (source, _source_p) = Source::declare(
        &node,
        "sim",
        &[("sim", Source::Sim), ("stands", Source::Stands)],
    )?;
    let delay_p: ReadOnlyParameter<f64> = node
        .declare_parameter("announce_delay")
        .default(0.0)
        .read_only()?;
    let delay = delay_p.get();
    let announced: std::sync::Arc<Mutex<Option<Publisher<DataSource>>>> = shared(None);
    let _later;
    if delay > 0.0 {
        // Wall time: a late announcement is late whatever the simulator's clock does.
        let late = node.clone();
        let keep = announced.clone();
        _later = Some(node.create_timer_oneshot(
            Duration::from_secs_f64(delay).steady_time(),
            move || match announce(
                &late,
                "system/source",
                source,
                &[("gps", "/sensors/gps/fix")],
            ) {
                Ok(p) => {
                    if let Ok(mut k) = keep.lock() {
                        *k = Some(p);
                    }
                }
                Err(e) => log_error!(late.logger(), "announcing: {e:#}"),
            },
        )?);
    } else {
        _later = None;
        let p = announce(
            &node,
            "system/source",
            source,
            &[("gps", "/sensors/gps/fix")],
        )?;
        if let Ok(mut k) = announced.lock() {
            *k = Some(p);
        }
    }
    spin(executor)
}
