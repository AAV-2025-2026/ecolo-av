//! The Lab page's ROS (`--lab DIR`): a node of its own, `web_lab`, on a thread of its own.
//! It only listens: the lidar's cubes (to record the room), the things and the car's pose
//! (the Monitor), and the behaviour's state (the "doing" line). It publishes nothing: the
//! Lab's writes (the pedals, the steering calibration) go out through panel-feed's node
//! `web`, under its heartbeat.
//!
//! | Direction | Topic | Type |
//! |---|---|---|
//! | sub | `/perception/voxels/cubes` (reliable, depth 1, base_link) | sensor_msgs/PointCloud2 |
//! | sub | `/world/things` (odom) | aav_interfaces/Things |
//! | sub | `/localization/odom/local` | nav_msgs/Odometry |
//! | sub | `/world/road_ahead` (its state and reason only) | aav_interfaces/RoadAhead |

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::SyncSender,
        Arc, Mutex, PoisonError,
    },
    thread::{self, JoinHandle},
    time::Duration,
};

use anyhow::Result;
use cloud_view::{CloudView, Field};
use rclrs::*;
use ros_env::{
    aav_interfaces::msg::{RoadAhead, Things},
    nav_msgs::msg::Odometry,
    sensor_msgs::msg::PointCloud2,
};

use crate::lab::{Monitor, MonitorThing};

/// How long one spin waits before looking at the stop flag.
const SPIN: Duration = Duration::from_millis(100);

/// One cloud of cubes: its frame and its points.
pub type Cloud = (String, Vec<[f64; 3]>);

fn yaw(q: &ros_env::geometry_msgs::msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

fn xyz(m: &PointCloud2) -> Vec<[f64; 3]> {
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
        .map(|points| points.filter(|p| p.iter().all(|v| v.is_finite())).collect())
        .unwrap_or_default()
}

/// Starts the thread: each cloud of cubes to `clouds` (dropped when the feed is behind),
/// the Monitor's news into `monitor`.
pub fn start(
    clouds: SyncSender<Cloud>,
    monitor: Arc<Mutex<Monitor>>,
    stop: Arc<AtomicBool>,
) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("web_lab")?;
    let cubes = node.create_subscription(
        "/perception/voxels/cubes".qos(QoSProfile::topics_default().reliable().keep_last(1)),
        move |m: PointCloud2| {
            let _ = clouds.try_send((m.header.frame_id.clone(), xyz(&m)));
        },
    )?;
    let m = Arc::clone(&monitor);
    let things = node.create_subscription(
        "/world/things".qos(QoSProfile::topics_default().keep_last(1)),
        move |msg: Things| {
            let list = msg
                .things
                .iter()
                .map(|t| MonitorThing {
                    id: t.id,
                    kind: t.kind.clone(),
                    x: f64::from(t.x),
                    y: f64::from(t.y),
                    vx: f64::from(t.vx),
                    vy: f64::from(t.vy),
                    length: f64::from(t.length),
                    width: f64::from(t.width),
                })
                .collect();
            m.lock().unwrap_or_else(PoisonError::into_inner).things = list;
        },
    )?;
    let m = Arc::clone(&monitor);
    let odom = node.create_subscription(
        "/localization/odom/local".qos(QoSProfile::topics_default().keep_last(1)),
        move |msg: Odometry| {
            let p = &msg.pose.pose;
            m.lock().unwrap_or_else(PoisonError::into_inner).car =
                Some((p.position.x, p.position.y, yaw(&p.orientation)));
        },
    )?;
    let m = Arc::clone(&monitor);
    let road = node.create_subscription(
        "/world/road_ahead".qos(QoSProfile::topics_default().keep_last(1)),
        move |msg: RoadAhead| {
            m.lock().unwrap_or_else(PoisonError::into_inner).behaviour =
                Some((msg.state.clone(), msg.reason.clone()));
        },
    )?;
    Ok(thread::Builder::new().name("lab".into()).spawn(move || {
        let _keep = (cubes, things, odom, road);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
        }
    })?)
}
