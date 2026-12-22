//! radar_clusters: DBSCAN groups the radar's points into objects, with a box round each.
//!
//! Subscribes  /sensors/radar/points            sensor_msgs/PointCloud2, best effort, as
//!                                              the radar publishes it
//! Publishes   /perception/radar/clusters       sensor_msgs/PointCloud2: the clustered
//!             points, coloured by cluster, with its number in a `cluster` field; noise
//!             left out
//!             /perception/radar/cluster_boxes  visualization_msgs/MarkerArray: a box round
//!             each cluster, for RViz, after a DELETEALL that clears the last cloud's boxes
//! Parameters  eps (m): points this close are neighbours; minimum_points: the neighbours a
//!             point needs, itself included, to start or grow a cluster
//!
//! Both outputs keep the input's header, so they carry the radar's time and frame. The
//! maths is in the `radar-clustering` crate, with no ROS. Rewritten from the 2025-26 C++
//! node (`dbscan` in `aav_object_detection`, removed: PROVENANCE.md says where it is);
//! where it differs, on purpose:
//! - eps is a distance. The C++ compared it with the squared distance, so its 0.8 was
//!   0.89 m;
//! - noise points are left out. The C++ sent one point at (0, 0, 0) for each;
//! - an empty cloud clears the clusters and boxes. The C++ sent the last ones again;
//! - the boxes are cleared each time, so a box goes when its object does;
//! - intensity comes through (the C++ lost it to a typo), and the clusters are published
//!   reliable, as the contract says (the C++: best effort);
//! - it stops cleanly on Ctrl-C.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/radar_clusters/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use clusters_node::{radar_options, RadarClusters};
use rclrs::*;
use ros_env::sensor_msgs::msg::PointCloud2;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("radar_clusters")?;
    let watch = Watch::new(&node)?;
    let clusters = RadarClusters::new(&node)?;
    let _subscription = node.create_subscription(
        radar_options(),
        watch.sub("/sensors/radar/points", move |radar: PointCloud2| {
            clusters.on_radar(&radar);
        }),
    )?;

    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
