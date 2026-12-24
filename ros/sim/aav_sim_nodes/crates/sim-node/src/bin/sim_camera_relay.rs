//! sim_camera_relay: the front left camera's picture, through its fault on purpose.
//!
//! The Python node's port (`aav_sim_models` sim_camera_relay.py, until 17 Dec).
//!
//! Subscribes  vehicle/sim/camera/front_left/image_raw  sensor_msgs/Image, reliable, the
//!                                                     newest only
//! Publishes   sensors/camera/front_left/image_raw     sensor_msgs/Image, the same QoS
//! Parameters  fault.camera (ok; stop, freeze: live)
//! No services, no calls. Only with faults:=true (ravensim.launch.py), which draws the
//! picture here instead of straight on the car's topic. Reliable: best effort loses whole
//! pictures over UDP (docs/mac.md).
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/sim_camera_relay/health (DiagnosticArray, 1 Hz).

use anyhow::Result;
use rclrs::*;
use ros_env::sensor_msgs::msg::Image;
use sim_node::{seconds, shared, spin, FaultParam};
use sim_parts::fault::Sensor;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("sim_camera_relay")?;
    let watch = Watch::new(&node)?;
    let fault = shared(FaultParam::<Image>::declare(&node, Sensor::Camera)?);
    let publisher = node.create_publisher::<Image>(
        "sensors/camera/front_left/image_raw"
            .keep_last(1)
            .reliable(),
    )?;
    let logger = node.logger().clone();
    let _camera = node.create_subscription(
        "vehicle/sim/camera/front_left/image_raw"
            .keep_last(1)
            .reliable(),
        watch.sub(
            "vehicle/sim/camera/front_left/image_raw",
            move |msg: Image| {
                let stamp = msg.header.stamp.clone();
                let Ok(mut f) = fault.lock() else { return };
                if let Some(mut out) = f.apply(msg, seconds(&stamp), |_, _| {}) {
                    out.header.stamp = stamp; // a frozen camera still looks alive
                    if let Err(e) = publisher.publish(out) {
                        log_warn!(&logger, "the camera: {e}");
                    }
                }
            },
        ),
    )?;
    spin(executor)
}
