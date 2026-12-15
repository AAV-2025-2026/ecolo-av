//! voxel_map's node, as a library: the `voxel_map` program (`main.rs`) builds it from
//! here, and later the lidar group (the design's step 8). The program's own docstring
//! (`main.rs`) says what the node subscribes, publishes and declares.

use std::{
    collections::VecDeque,
    sync::Arc,
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
use ros_env::std_msgs::msg::Header;
use voxel_map_core::{Band, Level, LiveMap, LiveRules, Vec3};
use voxels::{
    cloud::{self, CloudView, Field},
    cubes, usable, Body, CubeShape, Mount, Point, Pose2,
};

/// The lidar's cloud: reliable, depth 1, as voxels reads it.
#[must_use]
pub fn cloud_options() -> PrimitiveOptions<'static> {
    "/sensors/lidar/points".keep_last(1).reliable()
}

/// The local odometry: base_link in odom.
#[must_use]
pub fn odom_options() -> PrimitiveOptions<'static> {
    "/localization/odom/local".keep_last(1)
}

/// The lidar's period (10 Hz): to count the clouds that came while one was cut.
const PERIOD: f64 = 0.1;
/// How often a repeated warning may be logged.
const WARN_EVERY: Duration = Duration::from_secs(2);
/// s of odometry kept, to place each cloud where the car was when it was taken.
const POSE_KEPT: f64 = 2.0;

/// The node's state.
pub struct VoxelMapNode {
    shape: CubeShape,
    mount: Mount,
    live: LiveMap,
    /// The odometry of the last 2 s, oldest first: the car where each cloud was taken.
    poses: VecDeque<(f64, Pose2)>,
    last_stamp: Option<f64>,
    dropped: u64,
    logger: Logger,
    cubes: Publisher<PointCloud2>,
    ground: Publisher<PointCloud2>,
    status: Publisher<DiagnosticStatus>,
    _params: Params,
}

impl VoxelMapNode {
    /// Declares the parameters, says the settings in the log, makes the publishers.
    ///
    /// # Errors
    ///
    /// A missing or bad parameter, or a publisher that can't be made.
    pub fn new(node: &Node) -> Result<Self> {
        let params = Params::declare(node)?;
        let (shape, mount) = params.read()?;
        let rules = LiveRules {
            ray_reach: params.ray_reach.get(),
            half_life: params.half_life.get(),
            forget: params.forget.get(),
        };
        log_info!(
            node.logger(),
            "voxel_map (Rust): the live map in odom; 0.25 m cubes from {:.2} to {:.2} m above \
             the fitted road out to {:.0} m; rays to {:.0} m, counts halve every {:.1} s, fine \
             voxels forgotten after {:.0} s",
            shape.min_height,
            shape.max_height,
            shape.range_max,
            rules.ray_reach,
            rules.half_life,
            rules.forget
        );
        Ok(Self {
            shape,
            mount,
            live: LiveMap::new(rules),
            poses: VecDeque::new(),
            last_stamp: None,
            dropped: 0,
            logger: node.logger().clone(),
            cubes: node.create_publisher("/perception/voxel_map/cubes".keep_last(1).reliable())?,
            ground: node
                .create_publisher("/perception/voxel_map/ground".keep_last(1).reliable())?,
            status: node
                .create_publisher("/perception/voxel_map/status".keep_last(10).reliable())?,
            _params: params,
        })
    }

    /// Where the car is in odom, kept 2 s.
    pub fn on_odom(&mut self, msg: &Odometry) {
        let p = &msg.pose.pose;
        let q = &p.orientation;
        let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        let stamp = f64::from(msg.header.stamp.sec) + f64::from(msg.header.stamp.nanosec) * 1e-9;
        if self.poses.back().is_some_and(|(t, _)| stamp < *t) {
            // Time went back (a simulator restarted): start again.
            self.poses.clear();
        }
        self.poses.push_back((
            stamp,
            Pose2 {
                x: p.position.x,
                y: p.position.y,
                yaw,
            },
        ));
        while self
            .poses
            .front()
            .is_some_and(|(t, _)| stamp - t > POSE_KEPT)
        {
            self.poses.pop_front();
        }
    }

    /// The car at `stamp`: between the two odometry poses round it, or the nearest end.
    fn pose_at(&self, stamp: f64) -> Option<Pose2> {
        let after = self.poses.iter().position(|(t, _)| *t >= stamp);
        match after {
            None => self.poses.back().map(|(_, p)| *p),
            Some(0) => self.poses.front().map(|(_, p)| *p),
            Some(i) => {
                let ((t0, a), (t1, b)) = (self.poses[i - 1], self.poses[i]);
                let k = if t1 > t0 {
                    (stamp - t0) / (t1 - t0)
                } else {
                    1.0
                };
                let turn = (b.yaw - a.yaw + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                    - std::f64::consts::PI;
                Some(Pose2 {
                    x: a.x + k * (b.x - a.x),
                    y: a.y + k * (b.y - a.y),
                    yaw: a.yaw + k * turn,
                })
            }
        }
    }

    /// One cloud into the map; the map's cubes, the road seen and the status out.
    pub fn on_cloud(&mut self, msg: &PointCloud2) {
        let start = Instant::now();
        let stamp = f64::from(msg.header.stamp.sec) + f64::from(msg.header.stamp.nanosec) * 1e-9;
        if let Some(last) = self.last_stamp {
            let gap = ((stamp - last) / PERIOD).round_ties_even();
            #[expect(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "a small count of lidar periods, clamped at 0"
            )]
            let gap = gap.max(0.0) as u64;
            self.dropped += gap.saturating_sub(1);
        }
        self.last_stamp = Some(stamp);
        let points = match read(msg) {
            Ok(points) => points,
            Err(e) => {
                log_warn!(
                    self.logger.throttle(WARN_EVERY),
                    "/sensors/lidar/points: {e}"
                );
                return;
            }
        };
        let base: Vec<Point> = points.iter().map(|p| self.mount.to_base(p)).collect();
        // Today's road fit and ground squares: the band stands on the same road.
        let found = cubes(&base, &self.shape);
        let pose = self.pose_at(stamp).unwrap_or(Pose2 {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        });
        let in_odom: Vec<Vec3> = usable(&base, &self.shape)
            .iter()
            .map(|p| xyz(pose.to_odom(p)))
            .collect();
        let lidar = xyz(pose.to_odom(&self.mount.to_base(&Point::new(0.0, 0.0, 0.0))));
        let added = self.live.add(&in_odom, [pose.x, pose.y, 0.0], lidar, stamp);
        let band = Band {
            min_height: self.shape.min_height,
            max_height: self.shape.max_height,
            range: self.shape.range_max,
        };
        let road = found.road;
        let cubes: Vec<Point> = self
            .live
            .cubes(
                |p| xyz(pose.to_base(&Point::new(p[0], p[1], p[2]))),
                |x, y| road.height(x, y),
                band,
            )
            .into_iter()
            .map(|p| Point::new(p[0], p[1], p[2]))
            .collect();
        let header = Header {
            stamp: msg.header.stamp.clone(),
            frame_id: "base_link".into(),
        };
        self.publish(&self.cubes, xyz32(&header, &cubes), "cubes");
        self.publish(&self.ground, xyz32(&header, &found.ground), "ground");
        let ms = start.elapsed().as_secs_f64() * 1e3;
        let values = [
            ("ms", format!("{ms:.2}")),
            ("cubes", cubes.len().to_string()),
            ("points", added.points.to_string()),
            ("rays", added.rays.to_string()),
            ("blocks", self.live.map.block_count().to_string()),
            ("blocks_dropped", added.dropped.to_string()),
            ("voxels_level_1", self.voxels_at(1).to_string()),
            ("odometry", (!self.poses.is_empty()).to_string()),
            ("clouds_dropped", self.dropped.to_string()),
        ];
        let (level, message) = if !self.poses.is_empty() {
            (DiagnosticStatus::OK, "live map in odom")
        } else {
            (
                DiagnosticStatus::WARN,
                "no odometry yet: the car taken as still",
            )
        };
        let status = DiagnosticStatus {
            level,
            name: "voxel_map".into(),
            message: message.into(),
            hardware_id: String::new(),
            values: values
                .into_iter()
                .map(|(key, value)| KeyValue {
                    key: key.into(),
                    value,
                })
                .collect(),
        };
        self.publish(&self.status, status, "status");
    }

    fn voxels_at(&self, level: u8) -> usize {
        Level::new(level).map_or(0, |l| self.live.map.voxels(l).len())
    }

    fn publish<T: rosidl_runtime_rs::Message>(&self, to: &Publisher<T>, msg: T, what: &str) {
        if let Err(e) = to.publish(msg) {
            log_warn!(
                self.logger.throttle(WARN_EVERY),
                "/perception/voxel_map/{what}: {e}"
            );
        }
    }
}

fn xyz(p: Point) -> Vec3 {
    [p.x, p.y, p.z]
}

/// The cloud's x, y, z, in the lidar's frame.
fn read(msg: &PointCloud2) -> Result<Vec<Point>, cloud::CloudError> {
    let view = CloudView {
        fields: msg
            .fields
            .iter()
            .map(|f| Field {
                name: &f.name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: msg.width,
        height: msg.height,
        point_step: msg.point_step,
        row_step: msg.row_step,
        is_bigendian: msg.is_bigendian,
        data: &msg.data,
    };
    cloud::read_xyz(&view)
}

/// The points as an x y z float32 cloud, one row.
fn xyz32(header: &Header, points: &[Point]) -> PointCloud2 {
    let width = u32::try_from(points.len()).unwrap_or(u32::MAX);
    PointCloud2 {
        header: header.clone(),
        height: 1,
        width,
        fields: cloud::XYZ32_FIELDS
            .iter()
            .map(|f| PointField {
                name: f.name.to_string(),
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        is_bigendian: false,
        point_step: cloud::XYZ32_STEP,
        row_step: cloud::XYZ32_STEP.saturating_mul(width),
        data: cloud::write_xyz32(points),
        is_dense: false,
    }
}

/// The node's parameters; kept alive with the node (rclrs undeclares a dropped one).
struct Params {
    min_height: ReadOnlyParameter<f64>,
    max_height: ReadOnlyParameter<f64>,
    range_max: ReadOnlyParameter<f64>,
    ray_reach: ReadOnlyParameter<f64>,
    half_life: ReadOnlyParameter<f64>,
    forget: ReadOnlyParameter<f64>,
    lidar_xyz: MandatoryParameter<Arc<[f64]>>,
    lidar_rpy: MandatoryParameter<Arc<[f64]>>,
    body: MandatoryParameter<Arc<[f64]>>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        let d = CubeShape::default();
        let r = LiveRules::default();
        let number = |name: &str, default: f64| {
            node.declare_parameter(name)
                .default(default)
                .read_only()
                .with_context(|| format!("parameter {name}"))
        };
        let list = |name: &str| {
            node.declare_parameter::<Arc<[f64]>>(name)
                .mandatory()
                .with_context(|| {
                    format!("parameter {name}: a list of 3 numbers (navigation.launch.py sets it)")
                })
        };
        Ok(Self {
            min_height: number("min_height", d.min_height)?,
            max_height: number("max_height", d.max_height)?,
            range_max: number("range_max", d.range_max)?,
            ray_reach: number("ray_reach", r.ray_reach)?,
            half_life: number("half_life", r.half_life)?,
            forget: number("forget", r.forget)?,
            lidar_xyz: list("lidar_xyz")?,
            lidar_rpy: list("lidar_rpy")?,
            body: list("body")?,
        })
    }

    /// The band's shape (0.25 m, the map's level 1) and the lidar's mount.
    fn read(&self) -> Result<(CubeShape, Mount)> {
        let [back, front, half_width] = three("body", self.body.get())?;
        let shape = CubeShape {
            min_height: self.min_height.get(),
            max_height: self.max_height.get(),
            range_max: self.range_max.get(),
            body: Body {
                back,
                front,
                half_width,
            },
            ..CubeShape::default()
        }
        .checked()?;
        let xyz = three("lidar_xyz", self.lidar_xyz.get())?;
        let rpy = three("lidar_rpy", self.lidar_rpy.get())?;
        Ok((shape, Mount::new(xyz, rpy)))
    }
}

fn three(name: &str, value: Arc<[f64]>) -> Result<[f64; 3]> {
    match *value {
        [a, b, c] if [a, b, c].iter().all(|v| v.is_finite()) => Ok([a, b, c]),
        _ => bail!("{name}:={value:?}: needs 3 numbers"),
    }
}
