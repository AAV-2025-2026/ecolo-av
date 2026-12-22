//! costmap: our own local and global costmaps (Nav2's layers ported; the only ones since 17 Nov).
//!
//! Subscribes  /map                        nav_msgs/OccupancyGrid, transient local: the
//!                                         static layer (not when every costmap is made
//!                                         of chunks)
//!             localization/odom/local     nav_msgs/Odometry (odom_topic): the car in odom,
//!                                         kept 2 s to place each scan at its own stamp.
//!                                         Older than transform_tolerance (or map -> odom,
//!                                         for the global one): no update, no grid
//!             /tf                         tf2_msgs/TFMessage: map -> odom
//!             /tf_static                  tf2_msgs/TFMessage: each sensor's mount
//!             /plan                       nav_msgs/Path (route_topic), only with a lanes
//!                                         block: the newest route, so the lanes layer
//!                                         knows which way each road is driven
//!             /perception/lane/geometry   aav_lane_geometry/LaneGeometry (the lanes
//!                                         block's camera.topic), only with a lanes
//!                                         block whose source is camera or both: the
//!                                         camera's lines, drawn as lane costs where the
//!                                         lane map has no road (TODO 264)
//!             drivers/nav/planner/route   nav_msgs/Path (ahead_topic), only with a
//!                                         chunks block: the route level's whole way to
//!                                         the goal; its chunks ahead are held too
//!             drivers/nav/costmap/painted nav2_msgs/Costmap, reliable, transient local
//!                                         (painted_topic): costs a person drew in the map
//!                                         frame (rung 5; costmap::painted). Lethal cells
//!                                         go to both costmaps, soft ones to the global
//!                                         one only; an empty grid takes it away. Nobody
//!                                         publishes it unless a test paints
//!             each source's topic         sensor_msgs/LaserScan or PointCloud2, best
//!                                         effort, as nav2.yaml's layers name them (the
//!                                         lidar scan; the radar, the cubes, the cameras'
//!                                         points where they run)
//! Publishes   drivers/nav/costmap/local   nav_msgs/OccupancyGrid, odom, at the local
//!                                         block's publish_frequency (Nav2's 0-100 table)
//!             drivers/nav/costmap/local_raw  nav2_msgs/Costmap: the same, Nav2's raw
//!                                         costs (0-255), Nav2's format
//!                                         (costmap_topic)
//!             drivers/nav/costmap/global, .../global_raw  the same for the global one,
//!                                         map frame, the map's size
//!             drivers/nav/costmap/status  diagnostic_msgs/DiagnosticStatus, at each
//!                                         publish: the update times (ms), the lethal
//!                                         cells, what it is waiting for, the routes
//!                                         that redrew the lanes
//! Serves      drivers/nav/costmap/clear_entirely_local, .../clear_entirely_global
//!                                         nav2_msgs/srv/ClearEntireCostmap: forget every
//!                                         mark, as Nav2's clear_entirely_* do. With
//!                                         costmap:=own the launch
//!                                         file points bt_navigator's local clear here
//! Calls       nothing.
//! Parameters  local, global: each a JSON block (aav_description's
//!             vehicle.costmap_params, from nav2.yaml); empty: that costmap doesn't run.
//!             A global block with "lanes" (navigation.launch.py lane_costs:=) adds the
//!             lanes layer: the roads as a soft cost (costmap::lanes, TODO 148). Its
//!             "source" (lane_source:=): "map" (the default: its "roads"), "camera"
//!             (the lane finder's lines, costmap::camera_lanes, TODO 264; "camera":
//!             {topic, min_confidence, max_age, behind, ahead, edge_inset}) or "both"
//!             (the map wins where it has a road).
//!             A global block with "chunks" ({dir, ahead, margin}; navigation.launch.py
//!             costmap_chunks:=) builds it from the map's 64 m chunks round the car and
//!             along the route ahead, not from /map (costmap::chunked, TODO 175).
//!             A local block with "chunks" (navigation.launch.py local_chunks:=true): its
//!             static layer from the 3 x 3 chunks round the car, not /map. Every costmap
//!             made of chunks: no /map subscription at all.
//!             odom_topic, map_topic, base_frame, and the topic names above.
//!
//! navigation.launch.py costmap:=own starts it. Nav2's own costmaps keep running. The
//! maths is the `costmap` crate; this file only moves messages.
//!
//! Threads, as Nav2's (each Costmap2DROS has its own map update thread): one rclrs worker
//! takes every message and, on each costmap's timer, gathers its inputs and hands them to
//! that costmap's own thread, which updates and publishes it. So the global costmap's
//! slow work (a new map on the campus: half a second) never holds up the local one. A
//! thread still busy when its next inputs come skips to the newest (`skipped` on the
//! status). A clear is handed over the same way and done before the next update.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/costmap/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use rclrs::{Context, CreateBasicExecutor};

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    costmap_node::run(&mut executor)
}
