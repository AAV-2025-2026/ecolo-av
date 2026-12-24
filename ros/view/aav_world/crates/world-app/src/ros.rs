//! The world sim's ROS side: one rclrs context per watched domain, each made from its
//! [`Plan`] (world-core's guard) and nothing else, each spinning on its own thread.
//!
//! Per domain (node `aav_world`, rosout and parameter services off, no global arguments):
//!
//! Subscribes  /system/car                  aav_interfaces/CarInfo, transient local: who's who
//!             /system/parts                aav_interfaces/Parts, transient local: each slot's part
//!             /localization/odom/global    nav_msgs/Odometry: the car on the map
//!             and the attached car's only, while attached:
//!             /sensors/lidar/points        sensor_msgs/PointCloud2: its lidar
//!             /perception/voxels/cubes     sensor_msgs/PointCloud2 (base_link): its voxels
//! Publishes   nothing. Serves nothing. Calls nothing: each virtual car's own sim_bodies
//!             places the others in its Ravensim now (aav_peer; the peer-to-peer world).
//!
//! On the world domain (101, `docs/designs/2026-12-14_p2p-world.md` section 7):
//!
//! Subscribes  /world/bodies   aav_interfaces/WorldBodies: every peer's bodies
//!             /world/peers    aav_interfaces/PeerInfo: who is there
//! Publishes   /world/peers    its own note every 2 s: kind WATCHER, no bodies
//!
//! On the real car's domain (42) every subscription is best-effort; on a virtual car's the
//! two latched ones are reliable. Discovery: 42 SUBNET, 61-80 LOCALHOST, set per context
//! (world-ros: rcl reads `ROS_AUTOMATIC_DISCOVERY_RANGE` at each context's start, and
//! Cyclone DDS makes one DDS domain per domain id, with that range: DQ5, measured 3 Dec).

use std::{
    sync::{
        mpsc::{self, Receiver, SyncSender},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};

use debug_core::{
    cloud::{self, CloudView, Field},
    cubes::{CubeScan, Metres},
    frames::{Stamp, StaticFrames},
    poses::PoseBuffer,
    scan::ScanError,
    voxels::{self, VoxelSettings},
};
use map_core::geom::{Pose as MapPose, Quaternion};
use rclrs::*;
use ros_env::aav_interfaces::msg::{CarInfo, Parts, PeerInfo, WorldBodies};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::PointCloud2;
use world_core::{
    cars::{Announcement, Kind, Part},
    guard::{self, Plan},
    pose::{Heard, Pose},
    world::{BodyKind, Seen},
};
use world_view::feed::{self, Update};

use crate::link::{clock, News, Watch};

/// The node's name in every domain.
pub const NODE_NAME: &str = "aav_world";
/// How many messages may wait for the window. More are dropped: the window is stuck.
const QUEUE: usize = 4096;
/// The frame the voxels are made in.
const BASE: &str = "base_link";
/// One voxel's edge, metres: `aav_voxels_py`' size.
const CUBE_SIZE: f64 = 0.25;
/// The most voxels kept from one cloud: the nearest stay.
const MAX_CUBES: usize = 100_000;
/// The most a lidar scan is passed on a second: the window draws at most a few thousand.
const LIDAR_GAP: Duration = Duration::from_millis(200);
/// A topic's QoS, from the plan (world-ros). `None`: the plan has no such subscription.
pub use world_ros::qos;

/// A subscription the plan has, or an error naming the topic.
fn planned(plan: &Plan, topic: &str) -> Result<QoSProfile, String> {
    qos(plan, topic).ok_or_else(|| format!("the plan for domain {} has no {topic}", plan.domain))
}

fn send(tx: &SyncSender<(u8, News)>, domain: u8, news: News) {
    // Full or closed: the window is stuck or gone, and newer news will follow.
    let _ = tx.try_send((domain, news));
}

fn seconds(stamp: &ros_env::builtin_interfaces::msg::Time) -> f64 {
    f64::from(stamp.sec) + f64::from(stamp.nanosec) * 1e-9
}

fn map_pose(m: &Odometry) -> MapPose {
    let q = &m.pose.pose.orientation;
    MapPose::from_ros(
        m.pose.pose.position.x,
        m.pose.pose.position.y,
        Quaternion {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        },
    )
}

fn view(m: &PointCloud2) -> CloudView<'_> {
    CloudView {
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
    }
}

/// The voxels placed on the map with the car's pose at their stamp.
fn place(m: &PointCloud2, poses: &PoseBuffer) -> Result<CubeScan, ScanError> {
    voxels::place(
        &view(m),
        &m.header.frame_id,
        Stamp::new(m.header.stamp.sec, m.header.stamp.nanosec),
        BASE,
        &StaticFrames::default(),
        poses,
        VoxelSettings {
            size: Metres(CUBE_SIZE),
            max_cubes: MAX_CUBES,
        },
    )
}

/// What one domain's callbacks share.
struct Shared {
    domain: u8,
    tx: SyncSender<(u8, News)>,
    /// The car's poses on the map, for placing its voxels.
    poses: Mutex<PoseBuffer>,
    /// The newest pose, for its lidar.
    newest: Mutex<Option<MapPose>>,
    /// A voxel cloud newer than the newest pose: placed when the pose comes.
    waiting: Mutex<Option<PointCloud2>>,
    /// Where the lidar sits on the car, base_link (`vehicle.yaml`).
    mount: [f32; 3],
    /// When the last lidar scan was passed on.
    last_lidar: Mutex<Option<Instant>>,
}

impl Shared {
    fn voxels(&self, cloud: PointCloud2) {
        let poses = self.poses.lock().unwrap_or_else(PoisonError::into_inner);
        let left = match place(&cloud, &poses) {
            Ok(scan) => {
                send(&self.tx, self.domain, News::View(Update::Cubes(scan)));
                None
            }
            Err(e) if e.is_too_new() => Some(cloud),
            Err(e) => {
                send(
                    &self.tx,
                    self.domain,
                    News::Note(format!("voxels not placed: {e}")),
                );
                None
            }
        };
        *self.waiting.lock().unwrap_or_else(PoisonError::into_inner) = left;
    }

    fn lidar(&self, cloud: &PointCloud2) {
        {
            let mut last = self
                .last_lidar
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            let now = Instant::now();
            if last.is_some_and(|t| now.saturating_duration_since(t) < LIDAR_GAP) {
                return;
            }
            *last = Some(now);
        }
        let Some(car) = *self.newest.lock().unwrap_or_else(PoisonError::into_inner) else {
            return;
        };
        let points = match cloud::positions(&view(cloud)) {
            Ok(points) => points,
            Err(e) => {
                send(&self.tx, self.domain, News::Note(format!("the lidar: {e}")));
                return;
            }
        };
        let (sin, cos) = (car.yaw.sin() as f32, car.yaw.cos() as f32);
        let (cx, cy) = (car.position.x as f32, car.position.y as f32);
        let [mx, my, mz] = self.mount;
        let on_map = points
            .into_iter()
            .filter(|p| p.iter().all(|v| v.is_finite()))
            .map(|[x, y, z]| {
                let (bx, by) = (x + mx, y + my);
                [cx + bx * cos - by * sin, cy + bx * sin + by * cos, z + mz]
            })
            .collect();
        send(&self.tx, self.domain, News::Lidar(on_map));
    }
}

/// The attached car's two subscriptions.
type Attached = (Subscription<PointCloud2>, Subscription<PointCloud2>);

/// One watched domain.
struct Link {
    plan: Plan,
    node: Node,
    shared: Arc<Shared>,
    _car: Subscription<CarInfo>,
    _parts: Subscription<Parts>,
    _pose: Subscription<Odometry>,
    attached: Option<Attached>,
}

impl Link {
    fn start(plan: Plan, tx: SyncSender<(u8, News)>, mount: [f32; 3]) -> Result<Self, String> {
        let words = |e: RclrsError| format!("domain {}: {e}", plan.domain);
        let context = world_ros::open_context(&plan).map_err(words)?;
        let mut executor = context.create_basic_executor();
        let node = world_ros::plan_node(&executor, &plan, NODE_NAME).map_err(words)?;
        let domain = plan.domain;
        let shared = Arc::new(Shared {
            domain,
            tx,
            poses: Mutex::new(PoseBuffer::new(Duration::from_secs(5))),
            newest: Mutex::new(None),
            waiting: Mutex::new(None),
            mount,
            last_lidar: Mutex::new(None),
        });
        let car = node
            .create_subscription(guard::CAR.qos(planned(&plan, guard::CAR)?), {
                let shared = Arc::clone(&shared);
                move |m: CarInfo| {
                    let said = Announcement {
                        name: m.name,
                        colour: m.colour,
                        kind: m.kind,
                        domain: m.domain,
                        car_file: m.car_file,
                    };
                    send(&shared.tx, shared.domain, News::Car(said));
                }
            })
            .map_err(words)?;
        let parts = node
            .create_subscription(guard::PARTS.qos(planned(&plan, guard::PARTS)?), {
                let shared = Arc::clone(&shared);
                move |m: Parts| {
                    let parts = m
                        .slots
                        .into_iter()
                        .map(|s| Part {
                            slot: s.slot,
                            part: s.part,
                            source: s.source_kind,
                        })
                        .collect();
                    send(&shared.tx, shared.domain, News::Parts(parts));
                }
            })
            .map_err(words)?;
        let pose = node
            .create_subscription(guard::POSE.qos(planned(&plan, guard::POSE)?), {
                let shared = Arc::clone(&shared);
                move |m: Odometry| {
                    let p = map_pose(&m);
                    let heard = Heard {
                        pose: Pose {
                            x: p.position.x,
                            y: p.position.y,
                            yaw: p.yaw,
                        },
                        stamp: seconds(&m.header.stamp),
                        arrived: clock(),
                    };
                    send(&shared.tx, shared.domain, News::Pose(heard));
                    shared
                        .poses
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .push(Stamp::new(m.header.stamp.sec, m.header.stamp.nanosec), p);
                    *shared.newest.lock().unwrap_or_else(PoisonError::into_inner) = Some(p);
                    let waiting = shared
                        .waiting
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .take();
                    if let Some(cloud) = waiting {
                        shared.voxels(cloud);
                    }
                }
            })
            .map_err(words)?;
        thread::Builder::new()
            .name(format!("ros-{domain}"))
            .spawn(move || {
                // Keeps the context alive with the executor.
                let _context = context;
                for e in executor.spin(SpinOptions::default()) {
                    eprintln!("aav_world: domain {domain}: {e}");
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self {
            plan,
            node,
            shared,
            _car: car,
            _parts: parts,
            _pose: pose,
            attached: None,
        })
    }

    /// Starts the attached car's lidar and voxels.
    fn attach(&mut self) -> Result<(), String> {
        let words = |e: RclrsError| format!("domain {}: {e}", self.plan.domain);
        let lidar = self
            .node
            .create_subscription(guard::LIDAR.qos(planned(&self.plan, guard::LIDAR)?), {
                let shared = Arc::clone(&self.shared);
                move |m: PointCloud2| shared.lidar(&m)
            })
            .map_err(words)?;
        let voxels = self
            .node
            .create_subscription(guard::VOXELS.qos(planned(&self.plan, guard::VOXELS)?), {
                let shared = Arc::clone(&self.shared);
                move |m: PointCloud2| shared.voxels(m)
            })
            .map_err(words)?;
        self.attached = Some((lidar, voxels));
        Ok(())
    }
}

/// Every watched domain, as a [`Watch`].
pub struct RosWatch {
    links: Vec<Link>,
    /// The world domain, when watched (kept alive with the watch).
    _world: Option<WorldLink>,
    rx: Mutex<Receiver<(u8, News)>>,
}

/// The world domain (101): every peer's bodies and notes; our own note, WATCHER.
struct WorldLink {
    _bodies: Subscription<WorldBodies>,
    _peers: Subscription<PeerInfo>,
}

fn wall() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn stamp(t: f64) -> Time {
    Time {
        sec: t.floor() as i32,
        nanosec: ((t - t.floor()) * 1e9) as u32,
    }
}

fn yaw(q: &ros_env::geometry_msgs::msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

impl WorldLink {
    fn start(plan: &Plan, tx: SyncSender<(u8, News)>) -> Result<Self, String> {
        let domain = plan.domain;
        let words = |e: RclrsError| format!("world domain {domain}: {e}");
        let context = world_ros::open_context(plan).map_err(words)?;
        let mut executor = context.create_basic_executor();
        let node = world_ros::plan_node(&executor, plan, NODE_NAME).map_err(words)?;
        let bodies = node
            .create_subscription(
                guard::WORLD_BODIES.qos(planned(plan, guard::WORLD_BODIES)?),
                {
                    let tx = tx.clone();
                    move |m: WorldBodies| {
                        let bodies = m
                            .bodies
                            .iter()
                            .map(|b| Seen {
                                id: b.id.clone(),
                                kind: BodyKind::from_code(b.kind),
                                size: [b.size.x, b.size.y, b.size.z],
                                x: b.pose.position.x,
                                y: b.pose.position.y,
                                z: b.pose.position.z,
                                yaw: yaw(&b.pose.orientation),
                                vx: b.twist.linear.x,
                                vy: b.twist.linear.y,
                                wz: b.twist.angular.z,
                                colour: b.colour.clone(),
                            })
                            .collect();
                        send(
                            &tx,
                            domain,
                            News::Bodies {
                                peer: m.peer,
                                bodies,
                            },
                        );
                    }
                },
            )
            .map_err(words)?;
        let peers = node
            .create_subscription(
                guard::WORLD_PEERS.qos(planned(plan, guard::WORLD_PEERS)?),
                {
                    let tx = tx.clone();
                    move |m: PeerInfo| {
                        let news = News::Peer {
                            peer: m.peer,
                            kind: m.kind,
                            slow: m.slow,
                            leaving: m.leaving,
                        };
                        send(&tx, domain, news);
                    }
                },
            )
            .map_err(words)?;
        let note = node
            .create_publisher::<PeerInfo>(
                guard::WORLD_PEERS.keep_last(1).reliable().transient_local(),
            )
            .map_err(words)?;
        let me = format!(
            "{}/world",
            std::env::var("HOST")
                .ok()
                .or_else(|| std::env::var("HOSTNAME").ok())
                .unwrap_or_else(|| "laptop".into())
                .split('.')
                .next()
                .unwrap_or("laptop")
        );
        let boot = std::process::id();
        thread::Builder::new()
            .name(format!("ros-{domain}"))
            .spawn(move || {
                let _context = context;
                let _node = node;
                let commands = Arc::clone(executor.commands());
                let _ = thread::Builder::new()
                    .name("world-note".into())
                    .spawn(move || loop {
                        let sent = note.publish(PeerInfo {
                            stamp: stamp(wall()),
                            peer: me.clone(),
                            boot,
                            kind: PeerInfo::WATCHER,
                            contract: 1,
                            physics: "none".into(),
                            ..Default::default()
                        });
                        if sent.is_err() {
                            commands.halt_spinning();
                            return;
                        }
                        thread::sleep(Duration::from_secs(2));
                    });
                for e in executor.spin(SpinOptions::default()) {
                    eprintln!("aav_world: world domain {domain}: {e}");
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self {
            _bodies: bodies,
            _peers: peers,
        })
    }
}

impl RosWatch {
    /// Joins each domain, by its plan (42 the real car's, 61-80 virtual cars').
    pub fn start(domains: &[u8]) -> Result<Self, String> {
        let plans = domains
            .iter()
            .map(|&d| guard::plan(d).map_err(|e| e.to_string()))
            .collect::<Result<Vec<_>, _>>()?;
        Self::start_plans(plans)
    }

    /// Joins each plan's domain. [`RosWatch::start`] is the one to use; this is for the DQ5
    /// measurement and tests, which use test domains.
    pub fn start_plans(plans: Vec<Plan>) -> Result<Self, String> {
        for plan in &plans {
            plan.check().map_err(|e| e.to_string())?;
        }
        let mount = feed::lidar_mount().unwrap_or([0.0, 0.0, 0.0]);
        let (tx, rx) = mpsc::sync_channel(QUEUE);
        let (world, cars): (Vec<_>, Vec<_>) =
            plans.into_iter().partition(|p| p.kind == Kind::World);
        let world = world
            .first()
            .map(|plan| WorldLink::start(plan, tx.clone()))
            .transpose()?;
        let links = cars
            .into_iter()
            .map(|plan| Link::start(plan, tx.clone(), mount))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self {
            links,
            _world: world,
            rx: Mutex::new(rx),
        })
    }

    /// Each domain's node, for counting what it made (tests).
    pub fn nodes(&self) -> impl Iterator<Item = (u8, &Node)> {
        self.links.iter().map(|l| (l.plan.domain, &l.node))
    }
}

impl Watch for RosWatch {
    fn label(&self) -> &'static str {
        "ROS, WATCH ONLY"
    }

    fn drain(&mut self) -> Vec<(u8, News)> {
        self.rx
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .try_iter()
            .collect()
    }

    fn attach(&mut self, domain: Option<u8>) -> Result<(), String> {
        for link in &mut self.links {
            if Some(link.plan.domain) != domain {
                link.attached = None;
            }
        }
        let Some(domain) = domain else {
            return Ok(());
        };
        let link = self
            .links
            .iter_mut()
            .find(|l| l.plan.domain == domain)
            .ok_or(format!("domain {domain} isn't watched"))?;
        link.attach()
    }
}
