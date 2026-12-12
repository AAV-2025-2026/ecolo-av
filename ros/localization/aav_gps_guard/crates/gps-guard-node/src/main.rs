//! gps_guard: navsat_transform's GPS positions on to the global EKF, its placeholders
//! held back (gps-guard-core: navsat puts out the map's origin when it can't find the car
//! in TF, and the EKF, still unsure at start, took it whole).
//!
//! Subscribes  localization/navsat/odom   nav_msgs/Odometry: navsat_transform's position
//!                                        of base_link for each fix, map frame
//! Publishes   localization/gps/odom      nav_msgs/Odometry: the same messages, unchanged,
//!                                        but for navsat's placeholder (the identity),
//!                                        which is dropped and logged
//!
//! No parameters. Both topics reliable, depth 10, as navsat_transform's and the EKF's.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Result;
use gps_guard_core::{check, Verdict};
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("gps_guard")?;
    let out: Publisher<Odometry> = node.create_publisher("localization/gps/odom")?;
    let logger = node.logger().clone();
    let held = Arc::new(Mutex::new(0_u64));
    let _sub = node.create_subscription("localization/navsat/odom", move |msg: Odometry| {
        let p = &msg.pose.pose.position;
        let q = &msg.pose.pose.orientation;
        match check((p.x, p.y), (q.x, q.y, q.z, q.w)) {
            Verdict::Pass => {
                if let Err(e) = out.publish(msg) {
                    log_warn!(
                        logger.throttle(Duration::from_secs(2)),
                        "localization/gps/odom: {e}"
                    );
                }
            }
            Verdict::Placeholder => {
                let mut n = held
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                *n += 1;
                log_warn!(
                    logger.throttle(Duration::from_secs(5)),
                    "held back navsat_transform's placeholder (the map's origin: it had no \
                     map -> base_link yet), {} so far",
                    *n
                );
            }
        }
    })?;
    log_info!(
        node.logger(),
        "gps_guard: localization/navsat/odom -> localization/gps/odom, navsat's placeholders \
         held back"
    );
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
