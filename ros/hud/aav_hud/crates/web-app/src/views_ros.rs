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
//! It publishes nothing and calls nothing (a test reads this file to check). The same
//! subscriptions ([`subscribe`]) feed another car's views on a watch-only domain
//! (`cars_ros`, `aav_web --domains`), with that domain's plan's QoS.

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

/// The subscriptions a hub is fed by; dropped, they go.
pub struct Kept(#[allow(dead_code)] Vec<Box<dyn std::any::Any + Send + Sync>>);

/// Which QoS each topic gets: today's (the page's own car), or a watch-only plan's.
pub type Qos<'a> = &'a dyn Fn(&'static str) -> QoSProfile;

/// The views' QoS on the page's own car, as before step 2: depth 1, the cubes and
/// Ravensim's two latched topics reliable.
pub fn own_qos(topic: &'static str) -> QoSProfile {
    let depth1 = QoSProfile::topics_default().keep_last(1);
    match topic {
        "/vehicle/sim/entities" | "/vehicle/sim/entity_poses" => {
            depth1.reliable().transient_local()
        }
        _ => depth1,
    }
}

/// The views' subscriptions on `node`, each message into `views`. `global`: the pose too
/// (a watch-only domain hears it on its listed car's own subscription instead); `entities`:
/// Ravensim's two (a virtual car's).
pub fn subscribe(
    node: &Node,
    qos: Qos<'_>,
    views: &Arc<Mutex<Views>>,
    global: bool,
    entities: bool,
) -> Result<Kept> {
    let mut kept: Vec<Box<dyn std::any::Any + Send + Sync>> = Vec::new();
    let hear = move |views: &Arc<Mutex<Views>>, heard: Heard| {
        views
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .hear(heard, Instant::now());
    };
    if global {
        let v = Arc::clone(views);
        kept.push(Box::new(node.create_subscription(
            "/localization/odom/global".qos(qos("/localization/odom/global")),
            move |m: Odometry| hear(&v, global_pose(&m)),
        )?));
    }
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/localization/odom/local".qos(qos("/localization/odom/local")),
        move |m: Odometry| hear(&v, Heard::Local(planar(&m))),
    )?));
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/plan".qos(qos("/plan")),
        move |m: Path| {
            let xy = m
                .poses
                .iter()
                .map(|p| [p.pose.position.x, p.pose.position.y])
                .collect();
            hear(&v, Heard::Plan(xy));
        },
    )?));
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/world/things".qos(qos("/world/things")),
        move |m: Things| {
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
        },
    )?));
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/perception/voxels/cubes".qos(qos("/perception/voxels/cubes")),
        move |m: PointCloud2| hear(&v, Heard::Voxels(xyz(&m))),
    )?));
    if entities {
        let names = Arc::new(Mutex::new(Vec::<Option<String>>::new()));
        let n = Arc::clone(&names);
        kept.push(Box::new(node.create_subscription(
            "/vehicle/sim/entities".qos(qos("/vehicle/sim/entities")),
            move |m: MarkerArray| *n.lock().unwrap_or_else(PoisonError::into_inner) = car_names(&m),
        )?));
        let v = Arc::clone(views);
        kept.push(Box::new(node.create_subscription(
            "/vehicle/sim/entity_poses".qos(qos("/vehicle/sim/entity_poses")),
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
        )?));
    }
    Ok(Kept(kept))
}

/// `/localization/odom/global` as the views hear it: the pose, the speed, the stamp.
pub fn global_pose(m: &Odometry) -> Heard {
    let stamp = f64::from(m.header.stamp.sec) + f64::from(m.header.stamp.nanosec) * 1e-9;
    Heard::Global {
        pose: planar(m),
        v: m.twist.twist.linear.x,
        stamp,
    }
}

/// Starts the page's own node `web_views` and its thread; it stops with `stop`. `heard`:
/// told each time the pose comes (the car picker's `heard_s`).
pub fn start(
    views: Arc<Mutex<Views>>,
    stop: Arc<AtomicBool>,
    heard: impl Fn() + Send + Sync + 'static,
) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("web_views")?;
    let kept = subscribe(&node, &own_qos, &views, false, true)?;
    let v = Arc::clone(&views);
    let global = node.create_subscription(
        "/localization/odom/global".qos(own_qos("/localization/odom/global")),
        move |m: Odometry| {
            heard();
            v.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .hear(global_pose(&m), Instant::now());
        },
    )?;
    Ok(thread::Builder::new().name("views".into()).spawn(move || {
        let _keep = (global, kept);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
        }
    })?)
}
