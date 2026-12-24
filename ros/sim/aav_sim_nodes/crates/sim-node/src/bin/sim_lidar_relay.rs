//! sim_lidar_relay: Ravensim's roof lidar, through its fault on purpose (TODO 246).
//!
//! The Python node's port (`aav_sim_models` sim_lidar_relay.py, until 17 Dec).
//!
//! Subscribes  vehicle/sim/lidar/points  sensor_msgs/PointCloud2, reliable, 10 deep (the
//!                                       simulator's sensors/lidar/points, remapped here)
//! Publishes   sensors/lidar/points      sensor_msgs/PointCloud2, reliable, 10 deep: the
//!                                       cloud as it came
//! Parameters  fault.lidar (ok; stop, freeze: live)
//! No services, no calls. Only with faults:=true and the lidar (ravensim.launch.py), so
//! the watchdog and the stop zone can be tested with a lidar that stops or freezes.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/sim_lidar_relay/health (DiagnosticArray, 1 Hz).

use anyhow::Result;
use rclrs::*;
use ros_env::sensor_msgs::msg::PointCloud2;
use sim_node::{seconds, shared, spin, FaultParam};
use sim_parts::fault::Sensor;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("sim_lidar_relay")?;
    let watch = Watch::new(&node)?;
    let fault = shared(FaultParam::<PointCloud2>::declare(&node, Sensor::Lidar)?);
    // Reliable, 10 deep: the simulator's own publisher's QoS (rclrs's default).
    let publisher = node.create_publisher::<PointCloud2>("sensors/lidar/points")?;
    let logger = node.logger().clone();
    let _lidar = node.create_subscription(
        "vehicle/sim/lidar/points",
        watch.sub("vehicle/sim/lidar/points", move |msg: PointCloud2| {
            let stamp = msg.header.stamp.clone();
            let Ok(mut f) = fault.lock() else { return };
            if let Some(mut out) = f.apply(msg, seconds(&stamp), |_, _| {}) {
                out.header.stamp = stamp; // a frozen sensor still looks alive
                if let Err(e) = publisher.publish(out) {
                    log_warn!(&logger, "the lidar: {e}");
                }
            }
        }),
    )?;
    spin(executor)
}
