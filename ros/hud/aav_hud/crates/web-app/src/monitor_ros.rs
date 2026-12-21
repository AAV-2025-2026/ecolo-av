//! The Monitor's ROS (the Car tab; TODO 0.8 5j): subscriptions made only while a browser
//! has the Monitor open ([`crate::monitor::Monitor::wanted`]), dropped [`KEEP`] after the
//! last ask; each message handed to the car's [`Monitor`]. The page's own car: a node of its
//! own, `web_monitor` ([`start_own`]); another car's domain (`--domains`): on its node
//! `web_cars` ([`Keeper::follow`], from `cars_ros`).
//!
//! | When | Direction | Topic | Type |
//! |---|---|---|---|
//! | open | sub | `/vehicle/steering`, `/vehicle/throttle`, `/vehicle/brake` | aav_interfaces/ActuatorState |
//! | open | sub | `/ego/actuator_cmd` (the speed asked, within the car's limits); `/localization/odom/local` (the speed and turn rate) | AckermannDriveStamped, Odometry |
//! | open | sub | `/sensors/imu/data`, `/vehicle/wheels`, `/sensors/gps/fix`, `/vehicle/battery` | Imu, WheelSpeeds, NavSatFix, BatteryState |
//! | open | sub | `/localization/level_body/status` | diagnostic_msgs/DiagnosticStatus |
//! | open | sub | `/sensors/lidar/points`, `/sensors/radar/points` (keep last 1: only their sizes) | PointCloud2 |
//! | open | sub | `/sensors/camera/<c>/camera_info` (each camera's rate) | CameraInfo |
//! | open, pictures on | sub | a virtual car's `/sensors/camera/<c>/image_raw` (reliable, keep last 1; a 320 px JPEG once a second), the real car's `/perception/camera/<c>/preview/compressed` (passed through, once a second) | Image, CompressedImage |
//!
//! Every subscription best-effort (but a virtual car's pictures, as the views take them):
//! nothing here can hold the car back. It publishes nothing and calls nothing.
//!
//! [`KEEP`]: crate::monitor::KEEP

use std::{
    any::Any,
    sync::{
        atomic::{AtomicBool, Ordering},
        PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::Result;
use hud_core::{
    gps::{Fix, RawFix},
    state::Battery,
};
use panel_core::config::{PanelConfig, Topic};
use rclrs::*;
use ros_env::{
    aav_interfaces::msg::{ActuatorState, WheelSpeeds},
    ackermann_msgs::msg::AckermannDriveStamped,
    diagnostic_msgs::msg::DiagnosticStatus,
    nav_msgs::msg::Odometry,
    sensor_msgs::msg::{
        BatteryState, CameraInfo, CompressedImage, Image, Imu, NavSatFix, PointCloud2,
    },
};

use crate::{
    monitor::{Actuator, News, Shared, CAMERAS},
    views,
    views_ros::{self, Cameras},
    watch::BodyStatus,
};

/// The node of the page's own car's Monitor.
pub const NODE: &str = "web_monitor";
/// How often the keeper looks.
const EVERY: Duration = Duration::from_millis(200);
/// How long one spin waits before looking at the stop flag.
const SPIN: Duration = Duration::from_millis(100);

type Held = Vec<Box<dyn Any + Send + Sync>>;

fn tell(monitor: &Shared, news: News) {
    monitor
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .hear(news, Instant::now());
}

fn best_effort(depth: u32) -> QoSProfile {
    QoSProfile::topics_default().best_effort().keep_last(depth)
}

/// Makes and drops one car's Monitor subscriptions as browsers ask.
pub struct Keeper {
    cameras: Cameras,
    held: Option<Held>,
    pictures: Option<Held>,
}

impl Keeper {
    /// For a car whose cameras are `cameras` (the real car's previews, a virtual car's raw).
    #[must_use]
    pub fn new(cameras: Cameras) -> Self {
        Self {
            cameras,
            held: None,
            pictures: None,
        }
    }

    /// Follows `monitor`'s asks on `node`: subscribes while wanted, drops and empties it
    /// once not.
    ///
    /// # Errors
    ///
    /// rclrs refused a subscription.
    pub fn follow(&mut self, node: &Node, monitor: &Shared, now: Instant) -> Result<()> {
        let (wanted, pictures) = {
            let m = monitor.lock().unwrap_or_else(PoisonError::into_inner);
            (m.wanted(now), m.pictures_wanted(now))
        };
        if !wanted {
            if self.held.take().is_some() {
                self.pictures = None;
                monitor
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .reset(now);
            }
            return Ok(());
        }
        if self.held.is_none() {
            self.held = Some(subscribe(node, monitor)?);
        }
        if !pictures {
            self.pictures = None;
        } else if self.pictures.is_none() {
            self.pictures = Some(self.pictures(node, monitor)?);
        }
        Ok(())
    }

    /// Each camera's picture, at most one a second made or kept.
    fn pictures(&self, node: &Node, monitor: &Shared) -> Result<Held> {
        let mut held: Held = Vec::new();
        for name in CAMERAS {
            let m = monitor.clone();
            match self.cameras {
                Cameras::Preview => held.push(Box::new(
                    node.create_subscription(
                        format!("/perception/camera/{name}/preview/compressed")
                            .as_str()
                            .qos(best_effort(1)),
                        move |msg: CompressedImage| {
                            let now = Instant::now();
                            let mut m = m.lock().unwrap_or_else(PoisonError::into_inner);
                            if m.picture_due(name, now) {
                                m.hear(News::Camera(name.to_owned(), Some(msg.data)), now);
                            }
                        },
                    )?,
                )),
                Cameras::Raw => held.push(Box::new(
                    node.create_subscription(
                        format!("/sensors/camera/{name}/image_raw")
                            .as_str()
                            .qos(QoSProfile::topics_default().reliable().keep_last(1)),
                        move |msg: Box<Image>| {
                            let now = Instant::now();
                            if !m
                                .lock()
                                .unwrap_or_else(PoisonError::into_inner)
                                .picture_due(name, now)
                            {
                                return;
                            }
                            // Made outside the lock: about 2 ms a picture.
                            if let Ok((jpeg, _, _)) = views::preview(
                                &msg.encoding,
                                msg.width,
                                msg.height,
                                msg.step,
                                &msg.data,
                            ) {
                                tell(&m, News::Camera(name.to_owned(), Some(jpeg)));
                            }
                        },
                    )?,
                )),
            }
        }
        Ok(held)
    }
}

fn wheels(m: &WheelSpeeds) -> [f64; 4] {
    [m.front_left, m.front_right, m.rear_left, m.rear_right].map(f64::from)
}

fn fix(m: &NavSatFix) -> Fix {
    Fix::from(RawFix {
        status: m.status.status,
        latitude: m.latitude,
        longitude: m.longitude,
        altitude: m.altitude,
        position_covariance: m.position_covariance,
        position_covariance_type: m.position_covariance_type,
    })
}

/// Every subscription but the pictures.
fn subscribe(node: &Node, monitor: &Shared) -> Result<Held> {
    let config = PanelConfig::default();
    let topic = |t: Topic| config.topic(t).to_owned();
    let mut held: Held = Vec::new();
    for (t, which) in [
        (Topic::Steering, Actuator::Steering),
        (Topic::Throttle, Actuator::Throttle),
        (Topic::Brake, Actuator::Brake),
    ] {
        let m = monitor.clone();
        held.push(Box::new(node.create_subscription(
            topic(t).as_str().qos(best_effort(5)),
            move |s: ActuatorState| {
                tell(
                    &m,
                    News::Actuator(which, f64::from(s.command), f64::from(s.measured)),
                );
            },
        )?));
    }
    // The speed asked: ego's, within the car's limits (twist_mux's may ask more).
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        topic(Topic::EgoCommand).as_str().qos(best_effort(5)),
        move |s: AckermannDriveStamped| tell(&m, News::SpeedAsked(f64::from(s.drive.speed))),
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        "/localization/odom/local".qos(best_effort(5)),
        move |s: Odometry| {
            tell(
                &m,
                News::Odom {
                    speed: s.twist.twist.linear.x,
                    yaw_rate: s.twist.twist.angular.z,
                },
            );
        },
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        topic(Topic::Imu).as_str().qos(best_effort(10)),
        move |s: Imu| {
            let a = &s.linear_acceleration;
            let g = &s.angular_velocity;
            tell(
                &m,
                News::Imu {
                    accel: [a.x, a.y, a.z],
                    gyro: [g.x, g.y, g.z],
                },
            );
        },
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        topic(Topic::Wheels).as_str().qos(best_effort(5)),
        move |s: WheelSpeeds| tell(&m, News::Wheels(wheels(&s))),
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        topic(Topic::Gps).as_str().qos(best_effort(5)),
        move |s: NavSatFix| tell(&m, News::Gps(fix(&s))),
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        topic(Topic::Battery).as_str().qos(best_effort(5)),
        move |s: BatteryState| {
            tell(
                &m,
                News::Battery(Battery::from_message(s.voltage, s.percentage, s.current)),
            );
        },
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        "/localization/level_body/status".qos(best_effort(5)),
        move |s: DiagnosticStatus| {
            tell(
                &m,
                News::Body(BodyStatus {
                    level: s.level,
                    message: s.message.clone(),
                    values: s
                        .values
                        .iter()
                        .map(|kv| (kv.key.clone(), kv.value.clone()))
                        .collect(),
                }),
            );
        },
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        topic(Topic::Lidar).as_str().qos(best_effort(1)),
        move |s: PointCloud2| {
            let n = usize::try_from(u64::from(s.width) * u64::from(s.height)).unwrap_or(0);
            tell(&m, News::Lidar(n));
        },
    )?));
    let m = monitor.clone();
    held.push(Box::new(node.create_subscription(
        topic(Topic::Radar).as_str().qos(best_effort(1)),
        move |s: PointCloud2| {
            let n = usize::try_from(u64::from(s.width) * u64::from(s.height)).unwrap_or(0);
            tell(&m, News::Radar(n));
        },
    )?));
    for name in CAMERAS {
        let m = monitor.clone();
        held.push(Box::new(
            node.create_subscription(
                format!("/sensors/camera/{name}/camera_info")
                    .as_str()
                    .qos(best_effort(1)),
                move |_: CameraInfo| tell(&m, News::Camera(name.to_owned(), None)),
            )?,
        ));
    }
    Ok(held)
}

/// The page's own car's Monitor: its own context and node [`NODE`], spun on a thread; a
/// second thread makes and drops the subscriptions as browsers ask. Stops with `stop`.
///
/// # Errors
///
/// rclrs couldn't make the context or the node.
pub fn start_own(
    monitor: Shared,
    stop: &std::sync::Arc<AtomicBool>,
    domain: u8,
) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE)?;
    let mut keeper = Keeper::new(views_ros::own_cameras(domain));
    let keeper_stop = std::sync::Arc::clone(stop);
    let keeper_node = node.clone();
    thread::Builder::new()
        .name("monitor".into())
        .spawn(move || {
            while !keeper_stop.load(Ordering::SeqCst) {
                if let Err(e) = keeper.follow(&keeper_node, &monitor, Instant::now()) {
                    eprintln!("aav_web: the Monitor's subscriptions: {e:#}");
                }
                thread::sleep(EVERY);
            }
        })?;
    let stop = std::sync::Arc::clone(stop);
    Ok(thread::Builder::new()
        .name("monitor-ros".into())
        .spawn(move || {
            let _keep = node;
            while !stop.load(Ordering::SeqCst) {
                let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            }
        })?)
}
