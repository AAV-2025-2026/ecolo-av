//! voxel_map: the one voxel map, live in odom (TODO 22, a challenger;
//! docs/designs/2026-12-14_one-voxel-map.md). The costmap's lidar layer reads its cubes
//! instead of voxels' with navigation.launch.py voxel_map:=true. No safety lock reads it.
//!
//! Subscribes  /sensors/lidar/points          sensor_msgs/PointCloud2, reliable, keep last 1
//!             /localization/odom/local       nav_msgs/Odometry: base_link in odom, kept
//!                                            2 s: each cloud placed where the car was at
//!                                            its stamp (until it comes, taken as still)
//!             /localization/odom/global      nav_msgs/Odometry: base_link in map, the
//!                                            newest: a place baked in map placed round it
//!             /tf                            tf2_msgs/TFMessage, with level_body only:
//!                                            base_link -> body, body -> body_lidar (the
//!                                            level body's, aav_level_body), kept 1 s: the
//!                                            lidar's mount rides them at each cloud's stamp
//! Publishes   /perception/voxel_map/cubes    sensor_msgs/PointCloud2, base_link, x y z
//!                                            float32, reliable, depth 1: the mean of every
//!                                            occupied 0.25 m voxel (level 1) between
//!                                            min_height and max_height above the cloud's
//!                                            fitted road, out to range_max; the cloud's stamp
//!             /perception/voxel_map/ground   sensor_msgs/PointCloud2, the same QoS: the
//!                                            road this cloud saw (as /perception/voxels/ground)
//!             /perception/voxel_map/lod      sensor_msgs/PointCloud2, base_link, the same
//!                                            QoS, every lod_every clouds (5: 2 Hz): the map
//!                                            to look at, fine near and coarse far: each
//!                                            occupied voxel's centre, x y z size level
//!                                            ground float32 (z above the road; ground 1
//!                                            for the road itself; 0.25 m to 8 m, 0.5 m to
//!                                            16 m, 1 m to 32 m, 2 m to 64 m)
//!             /perception/voxel_map/far      sensor_msgs/PointCloud2, the same QoS, with
//!                                            far_to set: the planner's view, coarse far:
//!                                            each occupied 0.5 m voxel (level 2) in the band,
//!                                            far_from to far_to m (fine near: the cubes)
//!             /perception/voxel_map/new      sensor_msgs/PointCloud2, the same QoS, with a
//!                                            background: the cubes not on the baked place
//!                                            (map subtraction: what came since the bake)
//!             /perception/voxel_map/status   diagnostic_msgs/DiagnosticStatus, every cloud:
//!                                            ms, cubes, points, rays, blocks, blocks_dropped,
//!                                            voxels_level_1, odometry, clouds_dropped,
//!                                            background_voxels, new_cubes, level_body
//!                                            (off, waiting, on), lidar_roll, lidar_pitch
//!                                            (rad off its rest), deskew (off, no time
//!                                            field, on), and
//!                                            each part's ms: ms_in, ms_insert, ms_rays,
//!                                            ms_upkeep, ms_band
//! Parameters  min_height, max_height (m above the road), range_max (m): as voxels';
//!             ray_reach (m, 15), fine_rays (m, 7.5: within it a ray to every 0.25 m
//!             voxel, past it one to each 0.5 m voxel), half_life (s, 2), forget (s, 10):
//!             the live map's rules; lod_every (clouds, 5); far_from, far_to (m, 12
//!             and 0: off; within range_max, as far as the map holds points); background (a baked
//!             voxels/ folder: the Lab's, a hall's, the campus's; empty: none),
//!             background_frame (map, or base_link for the Lab's room);
//!             lidar_xyz (m), lidar_rpy (rad), body ([x from, x to, half width], m):
//!             mandatory, from vehicle.yaml through navigation.launch.py;
//!             level_body (false): the mount on the level body's frames (TODO 5c);
//!             deskew (false): each point moved to the cloud's stamp by its time field
//!             (time, float s, or t, integer ns, after the stamp) and the odometry.
//!
//! No serving, no calls, never TF. The maths is voxel-map-core, with no ROS.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/voxel_map/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::PointCloud2;
use ros_env::tf2_msgs::msg::TFMessage;
use voxel_map_node::{cloud_options, global_options, odom_options, tf_options, VoxelMapNode};
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("voxel_map")?;
    let watch = Watch::new(&node)?;
    let map = VoxelMapNode::new(&node)?;
    let level_body = map.level_body();
    let worker = node.create_worker(map);
    let _cloud = worker.create_subscription(
        cloud_options(),
        watch.worker_sub(
            "/sensors/lidar/points",
            |s: &mut VoxelMapNode, msg: PointCloud2| s.on_cloud(&msg),
        ),
    )?;
    let _odom = worker.create_subscription(
        odom_options(),
        watch.worker_sub(
            "/localization/odom/local",
            |s: &mut VoxelMapNode, msg: Odometry| s.on_odom(&msg),
        ),
    )?;
    let _global = worker.create_subscription(
        global_options(),
        watch.worker_sub(
            "/localization/odom/global",
            |s: &mut VoxelMapNode, msg: Odometry| s.on_global(&msg),
        ),
    )?;
    // The level body's frames, only when asked: /tf is busy.
    let _tf = level_body
        .then(|| {
            worker.create_subscription(
                tf_options(),
                watch.worker_sub("/tf", |s: &mut VoxelMapNode, msg: TFMessage| s.on_tf(&msg)),
            )
        })
        .transpose()?;
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
