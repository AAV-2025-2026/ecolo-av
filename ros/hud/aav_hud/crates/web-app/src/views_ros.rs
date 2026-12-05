//! The views' ROS (`--views`, the digital twin, step 8): a node of its own, `web_views`, on a
//! thread of its own, that only listens. Each message goes to [`crate::views::Views`],
//! which makes the `/ws/views` frames. panel-feed's node stays as it is.
//!
//! | Direction | Topic | Type |
//! |---|---|---|
//! | sub | `/localization/odom/global` (map: the pose) | nav_msgs/Odometry |
//! | sub | `/localization/odom/local` (odom: to move the things onto the map) | nav_msgs/Odometry |
//! | sub | `/plan` (map) | nav_msgs/Path |
//! | sub | `/world/things` (odom) | aav_interfaces/Things |
//! | sub | `/perception/voxels/cubes` (base_link; reliable, depth 1) | sensor_msgs/PointCloud2 |
//! | sub | `/vehicle/sim/entities` (reliable, transient local: the models' names, in order) | visualization_msgs/MarkerArray |
//! | sub | `/vehicle/sim/entity_poses` (map; reliable, transient local: where each stands) | geometry_msgs/PoseArray |
//!
//! The last two are Ravensim's, so a virtual car only: the other virtual cars' bodies the
//! world sim placed there (each a `model://car`); on the real car nobody publishes them.
//!
//! It publishes nothing and calls nothing (a test reads this file to check).

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::Result;
use cloud_view::{CloudView, Field};
use rclrs::*;
use ros_env::{
    aav_interfaces::msg::Things,
    geometry_msgs::msg::PoseArray,
    nav_msgs::msg::{Odometry, Path},
    sensor_msgs::msg::PointCloud2,
    visualization_msgs::msg::{Marker, MarkerArray},
};

use crate::views::{Heard, HeardThing, Planar, Views};

/// How long one spin waits before looking at the stop flag.
const SPIN: Duration = Duration::from_millis(100);

fn yaw(q: &ros_env::geometry_msgs::msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

/// The car model the world sim places (`model://car`): its file's folder in a marker.
const CAR_MODEL: &str = "/models/car/";

/// Each placed model's name, in the list's order; `None` for one that isn't a car.
fn car_names(m: &MarkerArray) -> Vec<Option<String>> {
    m.markers
        .iter()
        .filter(|k| k.action == Marker::ADD && k.type_ == Marker::MESH_RESOURCE)
        .map(|k| k.mesh_resource.contains(CAR_MODEL).then(|| k.ns.clone()))
        .collect()
}

fn planar(m: &Odometry) -> Planar {
    let p = &m.pose.pose;
    Planar {
        x: p.position.x,
        y: p.position.y,
        yaw: yaw(&p.orientation),
    }
}

/// A cloud's x, y and z, finite or not (the frames drop what isn't).
fn xyz(m: &PointCloud2) -> Vec<[f32; 3]> {
    let view = CloudView {
        fields: m
            .fields
            .iter()
            .map(|f| Field {
                name: &f.name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: m.width,
        height: m.height,
        point_step: m.point_step,
        row_step: m.row_step,
        is_bigendian: m.is_bigendian,
        data: &m.data,
    };
    cloud_view::xyz(&view)
        .map(|points| {
            points
                .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
                .collect()
        })
        .unwrap_or_default()
}

/// Starts the node and its thread; it stops with `stop`.
pub fn start(views: Arc<Mutex<Views>>, stop: Arc<AtomicBool>) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("web_views")?;
    let hear = move |views: &Arc<Mutex<Views>>, heard: Heard| {
        views
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .hear(heard, Instant::now());
    };
    let v = Arc::clone(&views);
    let global = node.create_subscription(
        "/localization/odom/global".keep_last(1),
        move |m: Odometry| {
            let stamp = f64::from(m.header.stamp.sec) + f64::from(m.header.stamp.nanosec) * 1e-9;
            let heard = Heard::Global {
                pose: planar(&m),
                v: m.twist.twist.linear.x,
                stamp,
            };
            hear(&v, heard);
        },
    )?;
    let v = Arc::clone(&views);
    let local = node.create_subscription(
        "/localization/odom/local".keep_last(1),
        move |m: Odometry| hear(&v, Heard::Local(planar(&m))),
    )?;
    let v = Arc::clone(&views);
    let plan = node.create_subscription("/plan".keep_last(1), move |m: Path| {
        let xy = m
            .poses
            .iter()
            .map(|p| [p.pose.position.x, p.pose.position.y])
            .collect();
        hear(&v, Heard::Plan(xy));
    })?;
    let v = Arc::clone(&views);
    let things = node.create_subscription("/world/things".keep_last(1), move |m: Things| {
        let list = m
            .things
            .into_iter()
            .map(|t| HeardThing {
                id: t.id,
                kind: t.kind,
                x: f64::from(t.x),
                y: f64::from(t.y),
                vx: f64::from(t.vx),
                vy: f64::from(t.vy),
                length: f64::from(t.length),
                width: f64::from(t.width),
            })
            .collect();
        hear(&v, Heard::Things(list));
    })?;
    let v = Arc::clone(&views);
    let cubes = node.create_subscription(
        "/perception/voxels/cubes".keep_last(1).reliable(),
        move |m: PointCloud2| hear(&v, Heard::Voxels(xyz(&m))),
    )?;
    let names = Arc::new(Mutex::new(Vec::<Option<String>>::new()));
    let n = Arc::clone(&names);
    let entities = node.create_subscription(
        "/vehicle/sim/entities"
            .keep_last(1)
            .reliable()
            .transient_local(),
        move |m: MarkerArray| *n.lock().unwrap_or_else(PoisonError::into_inner) = car_names(&m),
    )?;
    let v = Arc::clone(&views);
    let poses = node.create_subscription(
        "/vehicle/sim/entity_poses"
            .keep_last(1)
            .reliable()
            .transient_local(),
        move |m: PoseArray| {
            let names = names.lock().unwrap_or_else(PoisonError::into_inner);
            let cars = names
                .iter()
                .zip(&m.poses)
                .filter_map(|(name, p)| {
                    let pose = Planar {
                        x: p.position.x,
                        y: p.position.y,
                        yaw: yaw(&p.orientation),
                    };
                    name.clone().map(|name| (name, pose))
                })
                .collect();
            drop(names);
            hear(&v, Heard::Others(cars));
        },
    )?;
    Ok(thread::Builder::new().name("views".into()).spawn(move || {
        let _keep = (global, local, plan, things, cubes, entities, poses);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
        }
    })?)
}
