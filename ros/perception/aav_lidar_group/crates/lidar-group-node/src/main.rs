//! lidar_group: lidar_scan, voxels, things and radar_clusters in one process
//! (docs/designs/2026-12-13_lidar-merge.md). The same four node names, parameters,
//! topics and QoS as their own programs, each node built by its own package's node
//! library, so nothing downstream can tell; what changes is inside:
//!
//! - one subscription to `/sensors/lidar/points` (on `voxels`, or on `lidar_scan`
//!   without it) feeds both the scan and the cubes, from the same message;
//! - `things` takes the cubes, and the radar's clusters, in memory (they are still
//!   published, for the costmap, the stop zone and the screens);
//! - `things` runs on a thread of its own, handed only the newest cubes and clusters (a
//!   depth-1 slot, `lidar_group_core::Newest`), so the scan and the cubes never wait for
//!   it.
//!
//! usage: lidar_group [--nodes lidar_scan,voxels,things,radar_clusters] --ros-args
//!        --params-file <one file, a block per node name>
//!
//! `--nodes` picks the nodes (all four without it): navigation.launch.py passes the ones
//! its switches turn on (lidar, voxels, screen_cubes, kerbs, things; radar_clusters from
//! the profile). Parameters go in one file, by node name: a `-p` would reach all four.
//!
//! Node `lidar_scan` (aav_lidar's `lidar_scan`)
//! Publishes   /sensors/lidar/scan              sensor_msgs/LaserScan, best effort
//! Parameters  min_height, max_height, angle_min, angle_max, angle_increment, range_min,
//!             range_max, scan_time; lidar_xyz, lidar_rpy, body (no defaults)
//!
//! Node `voxels` (aav_voxels' `voxels`)
//! Subscribes  /sensors/lidar/points            sensor_msgs/PointCloud2, reliable, keep
//!                                              last 1: the one subscription, for the scan
//!                                              too
//!             /localization/odom/local         nav_msgs/Odometry, only with steps:=true
//! Publishes   /perception/voxels/cubes, ground, steps (steps:=true): PointCloud2,
//!             reliable, depth 1; /perception/voxels/status: DiagnosticStatus
//! Parameters  size, min_height, max_height, range_max; lidar_xyz, lidar_rpy, body (no
//!             defaults); steps, step_min, step_radius, step_range, step_keep
//!
//! Node `things` (aav_things' `things`)
//! Subscribes  /localization/odom/local, /tf, /tf_static; /map (background); the cameras'
//!             CameraInfo and /perception/detections (names); /perception/voxels/cubes
//!             only without voxels here, /perception/radar/clusters only with radar:=true
//!             and without radar_clusters here
//! Publishes   /world/things (aav_interfaces/Things), /world/things/markers
//! Parameters  things.yaml's, and radar, background*, names*
//!
//! Node `radar_clusters` (aav_radar_clusters' `radar_clusters`)
//! Subscribes  /sensors/radar/points            sensor_msgs/PointCloud2, best effort
//! Publishes   /perception/radar/clusters (PointCloud2), /perception/radar/cluster_boxes
//!             (visualization_msgs/MarkerArray)
//! Parameters  eps (m), minimum_points
//!
//! Serves nothing; calls nothing. Stops cleanly on SIGINT, SIGTERM or SIGHUP; if either
//! thread stops, both do.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/lidar_scan/health, system/voxels/health, system/radar_clusters/health, system/things/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::{Context as _, Result};
use clusters_node::{radar_options, RadarClusters};
use lidar_group_core::{Newest, Part, Parts, Put};
use lidar_scan_node::LidarScan;
use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::PointCloud2;
use things_node::{Source, Sources, ThingsNode};
use voxels_node::{cloud_options, odom_options, Voxels};
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let parts = Parts::from_args(std::env::args().skip(1))?;
    let plan = parts.plan();
    let context = Context::default_from_env()?;
    // Two executors, two threads: the cloud's (scan, cubes, radar) and things'.
    let mut cloud_executor = context.create_basic_executor();
    let mut things_executor = context.create_basic_executor();

    // things first: the others hand it their clouds.
    let mut things = None;
    if parts.contains(Part::Things) {
        let node = things_executor.create_node(Part::Things.node_name())?;
        let from = |in_memory: bool| {
            if in_memory {
                Source::InMemory
            } else {
                Source::Topic
            }
        };
        let running = things_node::build(
            &node,
            Sources {
                cubes: from(plan.cubes_in_memory),
                radar: from(plan.radar_in_memory),
            },
        )?;
        things = Some((node, running));
    }
    let hand_over = |add: fn(&mut ThingsNode, PointCloud2)| {
        things.as_ref().map(|(_, running)| HandOver {
            newest: Newest::new(),
            worker: Arc::clone(&running.worker),
            add,
        })
    };
    // things with cubes_from:=voxel_map reads /perception/voxel_map/new itself.
    let things_takes_cubes = things
        .as_ref()
        .is_some_and(|(_, running)| running.cubes_in_memory);
    let cubes_to_things = if plan.cubes_in_memory && things_takes_cubes {
        hand_over(ThingsNode::add_cubes)
    } else {
        None
    };
    // As the things program: the radar's clusters only with radar:=true.
    let radar_on = things.as_ref().is_some_and(|(_, running)| running.radar);
    let radar_to_things = if plan.radar_in_memory && radar_on {
        hand_over(ThingsNode::add_radar)
    } else {
        None
    };

    // The cloud: one subscription, both nodes' work on it.
    let scan_node = if parts.contains(Part::LidarScan) {
        Some(cloud_executor.create_node(Part::LidarScan.node_name())?)
    } else {
        None
    };
    let voxels_node = if parts.contains(Part::Voxels) {
        Some(cloud_executor.create_node(Part::Voxels.node_name())?)
    } else {
        None
    };
    let cloud = Cloud {
        scan: scan_node.as_ref().map(LidarScan::new).transpose()?,
        voxels: voxels_node.as_ref().map(Voxels::new).transpose()?,
        things: cubes_to_things,
    };
    let kerbs = cloud.voxels.as_ref().is_some_and(Voxels::has_kerbs);
    // The worker, and so the subscription, belongs to the plan's cloud reader.
    // Each node of this program watches itself (aav_watch); things' is in things_node.
    let scan_watch = scan_node.as_ref().map(Watch::new).transpose()?;
    let voxels_watch = voxels_node.as_ref().map(Watch::new).transpose()?;
    let reader = match plan.cloud_reader {
        Some(Part::Voxels) => voxels_node.as_ref().zip(voxels_watch.as_ref()),
        Some(Part::LidarScan) => scan_node.as_ref().zip(scan_watch.as_ref()),
        _ => None,
    };
    let mut keep: Vec<Box<dyn std::any::Any>> = Vec::new();
    if let Some((node, watch)) = reader {
        let worker = node.create_worker(cloud);
        keep.push(Box::new(worker.create_subscription(
            cloud_options(),
            watch.worker_sub(
                "/sensors/lidar/points",
                |c: &mut Cloud, msg: PointCloud2| c.on_cloud(&msg),
            ),
        )?));
        if kerbs {
            // Where the car is in odom, to keep the kerbs where they are as it drives.
            keep.push(Box::new(worker.create_subscription(
                odom_options(),
                watch.worker_sub(
                    "/localization/odom/local",
                    |c: &mut Cloud, msg: Odometry| {
                        if let Some(v) = c.voxels.as_mut() {
                            v.on_odom(&msg);
                        }
                    },
                ),
            )?));
        }
        keep.push(Box::new(worker));
    }

    // The radar: its own subscription, on the cloud's thread (a few hundred points).
    let radar_node = if parts.contains(Part::RadarClusters) {
        let node = cloud_executor.create_node(Part::RadarClusters.node_name())?;
        let clusters = RadarClusters::new(&node)?;
        let watch = Watch::new(&node)?;
        keep.push(Box::new(node.create_subscription(
            radar_options(),
            watch.sub("/sensors/radar/points", move |radar: PointCloud2| {
                if let (Some(cloud), Some(to)) = (clusters.on_radar(&radar), &radar_to_things) {
                    to.send(cloud);
                }
            }),
        )?));
        keep.push(Box::new(watch));
        Some(node)
    } else {
        None
    };

    // Ctrl-C, or launch stopping us: stop both threads, and exit cleanly.
    let cloud_commands = Arc::clone(cloud_executor.commands());
    let things_commands = Arc::clone(things_executor.commands());
    {
        let (cloud_commands, things_commands) =
            (Arc::clone(&cloud_commands), Arc::clone(&things_commands));
        ctrlc::set_handler(move || {
            cloud_commands.halt_spinning();
            things_commands.halt_spinning();
        })?;
    }
    let cloud_side = reader.is_some() || radar_node.is_some();
    match (cloud_side, things.is_some()) {
        (true, true) => {
            // things on its own thread; when either stops, so does the other.
            let things_thread = std::thread::Builder::new()
                .name("things".into())
                .spawn(move || {
                    let result = things_executor.spin(SpinOptions::default()).first_error();
                    cloud_commands.halt_spinning();
                    result
                })
                .context("starting things' thread")?;
            let cloud_result = cloud_executor.spin(SpinOptions::default()).first_error();
            things_commands.halt_spinning();
            let things_result = things_thread
                .join()
                .map_err(|_| anyhow::anyhow!("things' thread panicked"))?;
            cloud_result?;
            things_result?;
        }
        (true, false) => cloud_executor.spin(SpinOptions::default()).first_error()?,
        (false, true) => things_executor.spin(SpinOptions::default()).first_error()?,
        (false, false) => unreachable!("Parts always names a node"),
    }
    drop(keep);
    drop(things);
    Ok(())
}

/// The cloud worker's payload: the scan and the cubes from the same cloud, and the
/// hand-over of the cubes to things.
struct Cloud {
    scan: Option<LidarScan>,
    voxels: Option<Voxels>,
    things: Option<HandOver>,
}

impl Cloud {
    fn on_cloud(&mut self, msg: &PointCloud2) {
        if let Some(scan) = self.scan.as_mut() {
            scan.on_cloud(msg);
        }
        if let Some(voxels) = self.voxels.as_mut() {
            if let (Some(cubes), Some(things)) = (voxels.on_cloud(msg), &self.things) {
                things.send(cubes);
            }
        }
    }
}

/// A cloud handed to things in memory: a depth-1 slot, and a task on things' worker to
/// take the newest from it, as its subscription would.
struct HandOver {
    newest: Newest<PointCloud2>,
    worker: Worker<ThingsNode>,
    add: fn(&mut ThingsNode, PointCloud2),
}

impl HandOver {
    fn send(&self, cloud: PointCloud2) {
        if self.newest.put(cloud) == Put::Wake {
            let (newest, add) = (self.newest.clone(), self.add);
            // The promise only says when it ran: nothing waits for it.
            drop(self.worker.run(move |n: &mut ThingsNode| {
                if let Some(cloud) = newest.take() {
                    add(n, cloud);
                }
            }));
        }
    }
}
