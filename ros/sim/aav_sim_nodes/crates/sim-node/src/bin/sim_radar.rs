//! sim_radar: Ravensim's radar stand-in (a lidar shaped like the radar), as the TI radar.
//!
//! The Python node's port (`aav_sim_models` sim_radar.py, until 17 Dec).
//!
//! Subscribes  vehicle/sim/radar/points  sensor_msgs/PointCloud2, best effort: a point a
//!                                       ray, Ravensim's `speed` field where it has one
//!             vehicle/sim/odom          nav_msgs/Odometry: the car's speed, for each
//!                                       point's radial speed
//! Publishes   sensors/radar/points      sensor_msgs/PointCloud2, best effort, radar_link,
//!                                       the input's stamp: only the rays that hit
//!                                       something within radar_range, with the TI
//!                                       driver's fields (x, y, z, intensity, velocity)
//! Parameters  radar_range (8.4 m), fault.radar (ok; stop, freeze: live)
//! No services, no calls. One process of its own: its cloud was the heaviest to convert.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/sim_radar/health (DiagnosticArray, 1 Hz).

use anyhow::Result;
use cloud_view::Datatype;
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::PointCloud2;
use sim_node::{float_cloud, seconds, shared, spin, view, FaultParam};
use sim_parts::fault::Sensor;
use sim_parts::radar::{hit, ti_point, FIELDS};
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("sim_radar")?;
    let watch = Watch::new(&node)?;
    let range_p: ReadOnlyParameter<f64> = node
        .declare_parameter("radar_range")
        .default(8.4)
        .read_only()?;
    let radar_range = range_p.get();
    let fault = shared(FaultParam::<PointCloud2>::declare(&node, Sensor::Radar)?);
    let speed = shared(0.0_f64);

    // Best effort both ways, as the TI driver publishes: its subscribers ask for it.
    let publisher =
        node.create_publisher::<PointCloud2>("sensors/radar/points".sensor_data_qos())?;
    let heard = speed.clone();
    let _odom = node.create_subscription(
        "vehicle/sim/odom",
        watch.sub("vehicle/sim/odom", move |msg: Odometry| {
            if let Ok(mut s) = heard.lock() {
                *s = msg.twist.twist.linear.x;
            }
        }),
    )?;
    let logger = node.logger().clone();
    let _radar = node.create_subscription(
        "vehicle/sim/radar/points".sensor_data_qos(),
        watch.sub("vehicle/sim/radar/points", move |msg: PointCloud2| {
            let car = speed.lock().map(|s| *s).unwrap_or(0.0);
            let cloud = view(&msg);
            let points = (|| {
                let floats = &Datatype::FLOATS;
                let (x, y, z) = (
                    cloud.column("x", floats)?,
                    cloud.column("y", floats)?,
                    cloud.column("z", floats)?,
                );
                let own = cloud.optional_column("speed", floats)?;
                Ok::<_, cloud_view::CloudError>(
                    cloud
                        .points()?
                        .filter_map(|p| {
                            // float32, as the Python read them
                            let xyz = [x.read(p) as f32, y.read(p) as f32, z.read(p) as f32];
                            hit(xyz, radar_range).then(|| {
                                let moving = own.as_ref().map_or(0.0, |c| c.read(p) as f32);
                                ti_point(xyz, car, 1.0, moving)
                            })
                        })
                        .collect::<Vec<_>>(),
                )
            })();
            let points = match points {
                Ok(p) => p,
                Err(e) => {
                    log_warn!(&logger, "the radar's cloud: {e}");
                    return;
                }
            };
            let mut header = msg.header.clone();
            header.frame_id = "radar_link".into();
            let stamp = header.stamp.clone();
            let out = float_cloud(header, FIELDS, &points);
            let Ok(mut f) = fault.lock() else { return };
            if let Some(mut out) = f.apply(out, seconds(&stamp), |_, _| {}) {
                out.header.stamp = stamp; // a frozen sensor still looks alive
                if let Err(e) = publisher.publish(out) {
                    log_warn!(&logger, "the radar: {e}");
                }
            }
        }),
    )?;
    spin(executor)
}
