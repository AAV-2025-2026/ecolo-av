//! voxel_map's node, as a library: the `voxel_map` program (`main.rs`) builds it from
//! here, and later the lidar group (the design's step 8). The program's own docstring
//! (`main.rs`) says what the node subscribes, publishes and declares.

use std::{
    collections::VecDeque,
    sync::Arc,
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use cloud_view::Datatype;
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;
use voxel_map_core::{
    level::{self, Lean, Leans, Motion, Rigid},
    screen_rings, Far, Feed, Grid, LiveRules, LodRing, LodVoxel, Still, Times, Vec3, COSTMAP_LEVEL,
};
use voxels::{
    cloud::{self, CloudView, Field},
    Body, CubeShape, Mount, Point, Pose2,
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

/// The level body's frames (`level_body:=true`): `base_link → body`, `body → body_lidar`.
#[must_use]
pub fn tf_options() -> PrimitiveOptions<'static> {
    "/tf".keep_last(100).reliable()
}

/// The car in the map frame, for a place baked in `map` (`background_frame`).
#[must_use]
pub fn global_options() -> PrimitiveOptions<'static> {
    "/localization/odom/global".keep_last(1)
}

/// Voxels round a baked voxel whose cubes are the place's too (the lidar wobbles).
const BACKGROUND_GROW: i32 = 1;

/// The lidar's period (10 Hz): to count the clouds that came while one was cut.
const PERIOD: f64 = 0.1;
/// How often a repeated warning may be logged.
const WARN_EVERY: Duration = Duration::from_secs(2);
/// s of odometry kept, to place each cloud where the car was when it was taken.
const POSE_KEPT: f64 = 2.0;

/// The node's state.
pub struct VoxelMapNode {
    /// The live map and its buffers, kept from cloud to cloud (voxel-map-core, no ROS).
    feed: Feed,
    /// The odometry of the last 2 s, oldest first: the car where each cloud was taken.
    poses: VecDeque<(f64, Pose2)>,
    last_stamp: Option<f64>,
    dropped: u64,
    logger: Logger,
    cubes: Publisher<PointCloud2>,
    ground: Publisher<PointCloud2>,
    status: Publisher<DiagnosticStatus>,
    /// The map to look at: fine near, coarse far (every `lod_every` clouds).
    lod: Publisher<PointCloud2>,
    rings: Vec<LodRing>,
    lod_every: u64,
    clouds: u64,
    /// The baked place (`background`: a `voxels/` folder): its 0.25 m voxels, and the frame
    /// it was baked in (`base_link`: the Lab's room; `map`: a hall, the campus).
    background: Option<(Still, Frame)>,
    /// The car in `map` (x, y, z, yaw), from `/localization/odom/global`.
    global: Option<[f64; 4]>,
    /// The cubes not on the baked place.
    new: Publisher<PointCloud2>,
    /// The planner's coarse far cubes (`far_from` to `far_to`).
    far: Publisher<PointCloud2>,
    /// The lidar's mount at rest, in `base_link`.
    rest: Rigid,
    /// `level_body`: the mount rides `body_lidar` at each cloud's stamp.
    level_body: bool,
    /// `base_link → body` and `body → body_lidar`, the last second.
    body: Leans,
    mast: Leans,
    /// `deskew`: each point moved to the cloud's stamp by its own time.
    deskew: bool,
    _params: Params,
}

/// What the level body and the deskew did to a cloud, for the status.
struct Moved {
    /// off, waiting (no frame for this stamp), on.
    level: &'static str,
    /// The lidar's roll and pitch off its rest (rad).
    lean: [f64; 2],
    /// off, no time field, on.
    deskew: &'static str,
}

/// The frame a place was baked in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Frame {
    /// The car's own: a room baked with the car still (the Lab).
    BaseLink,
    /// The map's: a hall or the campus, the car placed by the global EKF.
    Map,
}

impl VoxelMapNode {
    /// Declares the parameters, says the settings in the log, makes the publishers.
    ///
    /// # Errors
    ///
    /// A missing or bad parameter, or a publisher that can't be made.
    pub fn new(node: &Node) -> Result<Self> {
        let params = Params::declare(node)?;
        let (shape, xyz, rpy) = params.read()?;
        let mount = Mount::new(xyz, rpy);
        let (level_body, deskew) = (params.level_body.get(), params.deskew.get());
        if level_body || deskew {
            log_info!(
                node.logger(),
                "level_body {level_body}: the lidar's mount on body_lidar at each cloud's stamp; \
                 deskew {deskew}: each point moved to the stamp by its time field (time, s; \
                 or t, ns) and the odometry"
            );
        }
        let rules = LiveRules {
            ray_reach: params.ray_reach.get(),
            fine_rays: params.fine_rays.get(),
            half_life: params.half_life.get(),
            forget: params.forget.get(),
        };
        log_info!(
            node.logger(),
            "voxel_map (Rust): the live map in odom; 0.25 m cubes from {:.2} to {:.2} m above \
             the fitted road out to {:.0} m; rays to {:.0} m (every voxel's to {:.1} m), counts \
             halve every {:.1} s, fine voxels forgotten after {:.0} s",
            shape.min_height,
            shape.max_height,
            shape.range_max,
            rules.ray_reach,
            rules.fine_rays,
            rules.half_life,
            rules.forget
        );
        let background = load_background(&params.background.get(), &params.background_frame.get())?;
        if let Some((still, frame)) = &background {
            log_info!(
                node.logger(),
                "background: {} baked voxels of {:.2} m in {frame:?}: their cubes go to /perception/voxel_map/cubes, the others also to /perception/voxel_map/new",
                still.len(),
                still.side()
            );
        }
        Ok(Self {
            background,
            global: None,
            new: node.create_publisher("/perception/voxel_map/new".keep_last(1).reliable())?,
            far: node.create_publisher("/perception/voxel_map/far".keep_last(1).reliable())?,
            feed: {
                let mut feed = Feed::new(shape, mount, rules);
                feed.far = far_band(params.far_from.get(), params.far_to.get());
                feed
            },
            poses: VecDeque::new(),
            last_stamp: None,
            dropped: 0,
            logger: node.logger().clone(),
            cubes: node.create_publisher("/perception/voxel_map/cubes".keep_last(1).reliable())?,
            ground: node
                .create_publisher("/perception/voxel_map/ground".keep_last(1).reliable())?,
            status: node
                .create_publisher("/perception/voxel_map/status".keep_last(10).reliable())?,
            lod: node.create_publisher("/perception/voxel_map/lod".keep_last(1).reliable())?,
            rest: Rigid::from_xyz_rpy(xyz, rpy),
            level_body,
            body: Leans::new(),
            mast: Leans::new(),
            deskew,
            rings: screen_rings(),
            lod_every: u64::try_from(params.lod_every.get()).unwrap_or(5).max(1),
            clouds: 0,
            _params: params,
        })
    }

    /// Whether the mount rides the level body's frames (`level_body`).
    #[must_use]
    pub fn level_body(&self) -> bool {
        self.level_body
    }

    /// Where the car is in the map (for a place baked in `map`).
    pub fn on_global(&mut self, msg: &Odometry) {
        let p = &msg.pose.pose;
        let q = &p.orientation;
        let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        self.global = Some([p.position.x, p.position.y, p.position.z, yaw]);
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

    /// The level body's frames, from `/tf`: the others there are not ours to read.
    pub fn on_tf(&mut self, msg: &TFMessage) {
        for t in &msg.transforms {
            let leans = match (
                t.header.frame_id.trim_start_matches('/'),
                t.child_frame_id.trim_start_matches('/'),
            ) {
                ("base_link", "body") => &mut self.body,
                ("body", "body_lidar") => &mut self.mast,
                _ => continue,
            };
            let (r, v) = (&t.transform.rotation, &t.transform.translation);
            leans.push(
                f64::from(t.header.stamp.sec) + f64::from(t.header.stamp.nanosec) * 1e-9,
                Lean {
                    q: [r.x, r.y, r.z, r.w],
                    t: [v.x, v.y, v.z],
                },
            );
        }
    }

    /// The lidar's mount for a cloud at `stamp` (on `body_lidar` with `level_body`), and
    /// its points moved to the stamp (with `deskew` and a time field).
    fn level_and_deskew(&mut self, msg: &PointCloud2, points: &mut [Point], stamp: f64) -> Moved {
        let (mount, level) = if self.level_body {
            match (self.body.at(stamp), self.mast.at(stamp)) {
                (Some(body), Some(mast)) => (
                    self.rest
                        .mount(&Rigid::from_lean(&body), &Rigid::from_lean(&mast)),
                    "on",
                ),
                _ => (self.rest, "waiting"),
            }
        } else {
            (self.rest, "off")
        };
        let [roll, pitch, _] = mount.rpy();
        let [rest_roll, rest_pitch, _] = self.rest.rpy();
        self.feed.mount = Mount::new(mount.translation, mount.rpy());
        let deskew = if self.deskew {
            match offsets(msg) {
                Some(offsets) => {
                    level::deskew(points, &offsets, &mount, &self.motion_at(stamp));
                    "on"
                }
                None => {
                    log_warn!(
                        self.logger.throttle(Duration::from_secs(60)),
                        "deskew: the cloud has no per-point time field (time or t): as it is"
                    );
                    "no time field"
                }
            }
        } else {
            "off"
        };
        Moved {
            level,
            lean: [roll - rest_roll, pitch - rest_pitch],
            deskew,
        }
    }

    /// The car's motion round `stamp`: from the odometry 0.05 s each side (the sweep's
    /// half), or still without it.
    fn motion_at(&self, stamp: f64) -> Motion {
        const HALF: f64 = 0.05;
        match (self.pose_at(stamp - HALF), self.pose_at(stamp + HALF)) {
            (Some(a), Some(b)) => Motion::between([a.x, a.y, a.yaw], [b.x, b.y, b.yaw], 2.0 * HALF),
            _ => Motion::default(),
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
        let mut points = match read(msg) {
            Ok(points) => points,
            Err(e) => {
                log_warn!(
                    self.logger.throttle(WARN_EVERY),
                    "/sensors/lidar/points: {e}"
                );
                return;
            }
        };
        let moved = self.level_and_deskew(msg, &mut points, stamp);
        let pose = self.pose_at(stamp).unwrap_or(Pose2 {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        });
        let added = self.feed.add(&points, pose, stamp);
        drop(points);
        let header = Header {
            stamp: msg.header.stamp.clone(),
            frame_id: "base_link".into(),
        };
        let cubes = self.feed.cubes().len();
        self.publish(&self.cubes, xyz32(&header, self.feed.cubes()), "cubes");
        if self.feed.far.is_some() {
            self.publish(&self.far, xyz32(&header, self.feed.far_cubes()), "far");
        }
        // The cubes not on the baked place (map subtraction): what came since the bake.
        let car = match self.background.as_ref().map(|(_, f)| *f) {
            Some(Frame::BaseLink) => Some([0.0; 4]),
            Some(Frame::Map) => self.global,
            None => None,
        };
        let new = match (&self.background, car) {
            (Some((still, _)), Some(car)) => {
                let cubes: Vec<Vec3> = self.feed.cubes().iter().map(|p| [p.x, p.y, p.z]).collect();
                let new: Vec<Point> = still
                    .new_from_car(&cubes, car, BACKGROUND_GROW)
                    .into_iter()
                    .map(|[x, y, z]| Point { x, y, z })
                    .collect();
                let n = new.len();
                self.publish(&self.new, xyz32(&header, &new), "new");
                Some(n)
            }
            _ => None,
        };
        self.publish(&self.ground, xyz32(&header, self.feed.ground()), "ground");
        self.clouds += 1;
        if self.clouds.is_multiple_of(self.lod_every) {
            let shown: Vec<LodVoxel> = self.feed.lod(pose, &self.rings).collect();
            self.publish(&self.lod, lod_cloud(&header, &shown), "lod");
        }
        let ms = start.elapsed().as_secs_f64() * 1e3;
        let values = [
            ("ms", format!("{ms:.2}")),
            ("cubes", cubes.to_string()),
            ("points", added.points.to_string()),
            ("rays", added.rays.to_string()),
            ("blocks", self.feed.live.map.block_count().to_string()),
            ("blocks_dropped", added.dropped.to_string()),
            (
                "voxels_level_1",
                self.feed.live.map.each(COSTMAP_LEVEL).count().to_string(),
            ),
            ("odometry", (!self.poses.is_empty()).to_string()),
            ("clouds_dropped", self.dropped.to_string()),
            (
                "background_voxels",
                self.background
                    .as_ref()
                    .map_or(0, |(s, _)| s.len())
                    .to_string(),
            ),
            (
                "new_cubes",
                new.map_or_else(|| "-".into(), |n| n.to_string()),
            ),
            ("level_body", moved.level.to_string()),
            ("lidar_roll", format!("{:.5}", moved.lean[0])),
            ("lidar_pitch", format!("{:.5}", moved.lean[1])),
            ("deskew", moved.deskew.to_string()),
        ]
        .into_iter()
        .chain(parts(added.times));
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
                .map(|(key, value)| KeyValue {
                    key: key.into(),
                    value,
                })
                .collect(),
        };
        self.publish(&self.status, status, "status");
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

/// The cloud's parts' ms, for the status: in, insert, rays, upkeep, band.
fn parts(t: Times) -> impl Iterator<Item = (&'static str, String)> {
    [
        ("ms_in", t.cloud_in),
        ("ms_insert", t.insert),
        ("ms_rays", t.rays),
        ("ms_upkeep", t.upkeep),
        ("ms_band", t.band),
    ]
    .into_iter()
    .map(|(key, took)| (key, format!("{:.2}", took.as_secs_f64() * 1e3)))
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

/// Each point's time after the cloud's stamp (s): its `time` field (s, a float), or its
/// `t` field (ns, an integer). None without either, or with too few bytes.
fn offsets(msg: &PointCloud2) -> Option<Vec<f64>> {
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
    let (column, scale) = if let Ok(Some(c)) = view.optional_column("time", &Datatype::FLOATS) {
        (c, 1.0)
    } else if let Ok(Some(c)) = view.optional_column("t", &[Datatype::Uint32, Datatype::Int32]) {
        (c, 1e-9)
    } else {
        return None;
    };
    Some(
        view.points()
            .ok()?
            .map(|p| column.read(p) * scale)
            .collect(),
    )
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

/// The map to look at as a cloud: x y z (each voxel's centre, z above the road), size (its
/// edge, m), level (0 to 6) and ground (1 the road, 0 a thing), float32 each.
fn lod_cloud(header: &Header, shown: &[LodVoxel]) -> PointCloud2 {
    const FIELDS: [&str; 6] = ["x", "y", "z", "size", "level", "ground"];
    const STEP: u32 = 24;
    let width = u32::try_from(shown.len()).unwrap_or(u32::MAX);
    #[expect(
        clippy::cast_possible_truncation,
        reason = "a cloud's floats are float32"
    )]
    let data = shown
        .iter()
        .flat_map(|v| {
            let c = v.centre;
            [
                c[0],
                c[1],
                c[2],
                v.level.voxel(),
                f64::from(v.level.number()),
                f64::from(u8::from(v.ground)),
            ]
            .map(|x| x as f32)
        })
        .flat_map(f32::to_le_bytes)
        .collect();
    PointCloud2 {
        header: header.clone(),
        height: 1,
        width,
        fields: FIELDS
            .iter()
            .zip(0u32..)
            .map(|(name, i)| PointField {
                name: (*name).to_string(),
                offset: i * 4,
                datatype: PointField::FLOAT32,
                count: 1,
            })
            .collect(),
        is_bigendian: false,
        point_step: STEP,
        row_step: STEP.saturating_mul(width),
        data,
        is_dense: true,
    }
}

/// The planner's far band: 0.5 m cubes from `from` to `to` m; off with `to` 0 (or not
/// past `from`).
#[must_use]
pub fn far_band(from: f64, to: f64) -> Option<Far> {
    (from.is_finite() && to.is_finite() && from >= 0.0 && to > from).then_some(Far { from, to })
}

/// The baked place: `dir`'s `voxels/` files at their finest level (0.25 m for the Lab
/// and a hall, 1 m for the campus), in `frame`; `None`
/// for an empty `dir`.
///
/// # Errors
///
/// A frame other than `map` or `base_link`, or a folder that can't be read.
pub fn load_background(dir: &str, frame: &str) -> Result<Option<(Still, Frame)>> {
    if dir.trim().is_empty() {
        return Ok(None);
    }
    let frame = match frame.trim().trim_start_matches('/') {
        "map" => Frame::Map,
        "base_link" => Frame::BaseLink,
        other => bail!("background_frame {other}: map or base_link"),
    };
    let still = Still::load_finest(std::path::Path::new(dir.trim()), Grid::default())
        .with_context(|| format!("background {dir}"))?;
    Ok(Some((still, frame)))
}

/// The node's parameters; kept alive with the node (rclrs undeclares a dropped one).
struct Params {
    min_height: ReadOnlyParameter<f64>,
    max_height: ReadOnlyParameter<f64>,
    range_max: ReadOnlyParameter<f64>,
    ray_reach: ReadOnlyParameter<f64>,
    fine_rays: ReadOnlyParameter<f64>,
    half_life: ReadOnlyParameter<f64>,
    forget: ReadOnlyParameter<f64>,
    lod_every: ReadOnlyParameter<i64>,
    far_from: ReadOnlyParameter<f64>,
    far_to: ReadOnlyParameter<f64>,
    background: ReadOnlyParameter<Arc<str>>,
    background_frame: ReadOnlyParameter<Arc<str>>,
    lidar_xyz: MandatoryParameter<Arc<[f64]>>,
    lidar_rpy: MandatoryParameter<Arc<[f64]>>,
    body: MandatoryParameter<Arc<[f64]>>,
    level_body: ReadOnlyParameter<bool>,
    deskew: ReadOnlyParameter<bool>,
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
        let text = |name: &str, default: &str| {
            node.declare_parameter::<Arc<str>>(name)
                .default(default.into())
                .read_only()
                .with_context(|| format!("parameter {name}"))
        };
        Ok(Self {
            min_height: number("min_height", d.min_height)?,
            max_height: number("max_height", d.max_height)?,
            range_max: number("range_max", d.range_max)?,
            ray_reach: number("ray_reach", r.ray_reach)?,
            fine_rays: number("fine_rays", r.fine_rays)?,
            half_life: number("half_life", r.half_life)?,
            forget: number("forget", r.forget)?,
            lod_every: node
                .declare_parameter("lod_every")
                .default(5)
                .read_only()
                .context("parameter lod_every")?,
            far_from: number("far_from", 12.0)?,
            far_to: number("far_to", 0.0)?,
            background: text("background", "")?,
            background_frame: text("background_frame", "map")?,
            lidar_xyz: list("lidar_xyz")?,
            lidar_rpy: list("lidar_rpy")?,
            body: list("body")?,
            level_body: node
                .declare_parameter("level_body")
                .default(false)
                .read_only()
                .context("parameter level_body")?,
            deskew: node
                .declare_parameter("deskew")
                .default(false)
                .read_only()
                .context("parameter deskew")?,
        })
    }

    /// The band's shape (0.25 m, the map's level 1) and the lidar's mount: xyz (m), rpy
    /// (rad).
    fn read(&self) -> Result<(CubeShape, Vec3, Vec3)> {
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
        Ok((shape, xyz, rpy))
    }
}

fn three(name: &str, value: Arc<[f64]>) -> Result<[f64; 3]> {
    match *value {
        [a, b, c] if [a, b, c].iter().all(|v| v.is_finite()) => Ok([a, b, c]),
        _ => bail!("{name}:={value:?}: needs 3 numbers"),
    }
}
