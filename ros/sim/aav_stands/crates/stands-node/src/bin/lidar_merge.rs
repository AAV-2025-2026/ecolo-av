//! lidar_merge: the real lidar near the car, the campus far from it (the digital twin, step 7).
//!
//! On the stands the real lidar sees the garage. Within near_radius (4 m) its points are
//! kept, less the cut boxes (the garage's walls), so a person walking up to the car is
//! seen for real. From near_radius out, the points are the campus's, cast from where the
//! twin was at the real scan's stamp (stands_twin's /vehicle/sim/truth), with Ravensim's
//! own ray casting (sim-core lidar.rs, scene.rs). Far points missing, or their pose more
//! than max_gap (50 ms) from the scan: near points only, and a WARN.
//!
//! Subscribes  /sensors/lidar/points_raw  sensor_msgs/PointCloud2, reliable, keep last 1:
//!                                        the real lidar (car.launch.py stands_twin:=true
//!                                        moves its driver here); fields x, y, z, and
//!                                        intensity and ring when it has them
//!             /vehicle/sim/truth         nav_msgs/Odometry: the twin's pose (stands_twin)
//! Publishes   /sensors/lidar/points      sensor_msgs/PointCloud2, reliable, lidar_link, the
//!                                        real scan's stamp: the merged cloud, unorganised,
//!                                        Ravensim's layout (x, y, z, intensity, speed, ring)
//!             /system/lidar_merge        diagnostic_msgs/DiagnosticStatus, each scan: level
//!                                        OK or WARN (no far points); values near_radius,
//!                                        near, cut, far, gap_ms
//!             /system/source             aav_interfaces/DataSource, latched, once: the lidar
//!                                        (/sensors/lidar/points) is STANDS
//!
//! Parameters  world, models (the campus, as stands_twin's), lidar_xyz, lidar_rpy
//!             (vehicle.yaml's lidar_link), near_radius (4.0 m), max_gap (0.05 s),
//!             cut_boxes (six numbers a box in lidar_link: x, y, z low, x, y, z high; none
//!             by default), seed (13), threads (4: the cast's workers)
//!
//! No services, no calls. stands.launch.py (aav_stands) sets the parameters.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/lidar_merge/health (DiagnosticArray, 1 Hz).

use std::{path::PathBuf, sync::Arc, time::Duration};

use anyhow::{Context as _, Result};
use cloud_view::{CloudView, Datatype, Field};
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
use sim_core::lidar::{LidarSpec, FIELDS, POINT_STEP};
use sim_core::math::{Pose, Rot3, Vec3};
use sim_core::noise::Noise;
use sim_core::scene::Scene;
use sim_core::world::{Surfaces, World};
use stands_core::merge::{cast_far, merge, CutBox, Far, Merged, Point, Rules};
use stands_core::twin::PoseHistory;
use stands_node::{announce_stands, nanoseconds, three};
use watch_rclrs::Watch;

/// How often a repeated warning may be logged.
const WARN_EVERY: Duration = Duration::from_secs(2);

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("lidar_merge")?;
    let watch = Watch::new(&node)?;
    let p = Params::declare(&node)?;
    let world_file = PathBuf::from(p.world.get().as_ref());
    let models: Vec<PathBuf> = p
        .models
        .get()
        .split(':')
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .collect();
    let world = World::load(&world_file, &models, Surfaces::Visual).with_context(|| {
        format!(
            "world:={} (pixi run campus --to-orin)",
            world_file.display()
        )
    })?;
    let rules = Rules::new(
        p.near_radius.get(),
        p.max_gap.get(),
        CutBox::from_flat(&p.cut_boxes.get())?,
    )?;
    let mount = Pose::from_xyz_rpy(
        three("lidar_xyz", p.lidar_xyz.get())?,
        three("lidar_rpy", p.lidar_rpy.get())?,
    );
    log_info!(
        node.logger(),
        "lidar_merge: real points under {:.1} m ({} cut boxes), the campus's ({}) from there; \
         near only past {:.0} ms",
        rules.near_radius,
        rules.cut_boxes.len(),
        world_file.display(),
        rules.max_gap * 1e3
    );
    let state = State {
        scene: world.scene,
        rules,
        mount,
        history: PoseHistory::default(),
        noise: Noise::new(p.seed.get() as u64),
        threads: p.threads.get().max(1) as usize,
        points: node.create_publisher("/sensors/lidar/points".keep_last(1).reliable())?,
        health: node.create_publisher("/system/lidar_merge")?,
        logger: node.logger().clone(),
    };
    let _announced = announce_stands(
        &node,
        u64::try_from(node.get_clock().now().nsec).unwrap_or(0),
        &[("lidar", "/sensors/lidar/points")],
    )?;
    let worker = node.create_worker(state);
    let _truth = worker.create_subscription(
        "/vehicle/sim/truth",
        watch.worker_sub("/vehicle/sim/truth", |s: &mut State, msg: Odometry| {
            s.on_truth(&msg)
        }),
    )?;
    let _cloud = worker.create_subscription(
        "/sensors/lidar/points_raw".keep_last(1).reliable(),
        watch.worker_sub(
            "/sensors/lidar/points_raw",
            |s: &mut State, msg: PointCloud2| s.on_scan(&msg),
        ),
    )?;

    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

struct State {
    scene: Scene,
    rules: Rules,
    mount: Pose,
    history: PoseHistory,
    noise: Noise,
    threads: usize,
    points: Publisher<PointCloud2>,
    health: Publisher<DiagnosticStatus>,
    logger: Logger,
}

impl State {
    fn on_truth(&mut self, msg: &Odometry) {
        let p = &msg.pose.pose;
        let q = &p.orientation;
        let pose = Pose::new(
            Vec3::new(p.position.x, p.position.y, p.position.z),
            rotation([q.x, q.y, q.z, q.w]),
        );
        self.history.push(nanoseconds(&msg.header.stamp), pose);
    }

    fn on_scan(&mut self, msg: &PointCloud2) {
        let real = match read(msg) {
            Ok(points) => points,
            Err(e) => {
                log_warn!(
                    self.logger.throttle(WARN_EVERY),
                    "/sensors/lidar/points_raw: {e}"
                );
                return;
            }
        };
        let at = nanoseconds(&msg.header.stamp);
        let cast;
        let far = match self.history.nearest(at) {
            None => Far::Missing,
            Some((base, gap)) if gap <= self.rules.max_gap => {
                let lidar = base.then(&self.mount);
                cast = cast_far(
                    &LidarSpec::ROOF,
                    &self.scene,
                    &lidar,
                    &mut self.noise,
                    self.threads,
                );
                Far::Cast { gap, points: &cast }
            }
            // Too far apart: no cast at all, merge says why.
            Some((_, gap)) => Far::Cast { gap, points: &[] },
        };
        let merged = merge(&real, far, &self.rules);
        if let Some(problem) = merged.problem {
            log_warn!(self.logger.throttle(WARN_EVERY), "lidar_merge: {problem}");
        }
        let health = self.health(&merged);
        let cloud = cloud(msg, &merged.points);
        if let Err(e) = self.points.publish(cloud) {
            log_warn!(
                self.logger.throttle(WARN_EVERY),
                "/sensors/lidar/points: {e}"
            );
        }
        let _ = self.health.publish(health);
    }

    fn health(&self, m: &Merged) -> DiagnosticStatus {
        let value = |key: &str, value: String| KeyValue {
            key: key.into(),
            value,
        };
        DiagnosticStatus {
            level: if m.problem.is_some() {
                DiagnosticStatus::WARN
            } else {
                DiagnosticStatus::OK
            },
            name: "lidar_merge".into(),
            message: m
                .problem
                .map_or_else(|| "near and far merged".to_string(), |p| p.to_string()),
            hardware_id: "lidar".into(),
            values: vec![
                value("near_radius", format!("{:.2}", self.rules.near_radius)),
                value("near", m.near.to_string()),
                value("cut", m.cut.to_string()),
                value("far", m.far.to_string()),
                value(
                    "gap_ms",
                    m.gap
                        .map_or_else(|| "none".into(), |g| format!("{:.1}", g * 1e3)),
                ),
            ],
        }
    }
}

/// A unit quaternion (x, y, z, w) as a rotation.
fn rotation([x, y, z, w]: [f64; 4]) -> Rot3 {
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    Rot3::from_rpy(roll, pitch, yaw)
}

/// The real cloud's points: x, y, z, and intensity and ring where it has them. NaN and
/// infinite points (a ray that hit nothing) are left out.
fn read(msg: &PointCloud2) -> Result<Vec<Point>, cloud_view::CloudError> {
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
    let x = view.column("x", &Datatype::FLOATS)?;
    let y = view.column("y", &Datatype::FLOATS)?;
    let z = view.column("z", &Datatype::FLOATS)?;
    let intensity = view.optional_column("intensity", &Datatype::ALL)?;
    let ring = view.optional_column("ring", &Datatype::ALL)?;
    Ok(view
        .points()?
        .map(|b| Point {
            x: x.read(b) as f32,
            y: y.read(b) as f32,
            z: z.read(b) as f32,
            intensity: intensity.map_or(0.0, |c| c.read(b) as f32),
            ring: ring.map_or(0, |c| c.read(b) as u16),
        })
        .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        .collect())
}

/// The merged points as a cloud in Ravensim's layout, the real scan's stamp and frame.
fn cloud(real: &PointCloud2, points: &[Point]) -> PointCloud2 {
    let mut data = Vec::with_capacity(points.len() * POINT_STEP);
    for p in points {
        let mut b = [0u8; POINT_STEP];
        for (at, v) in [(0, p.x), (4, p.y), (8, p.z), (16, p.intensity), (20, 0.0)] {
            b[at..at + 4].copy_from_slice(&v.to_le_bytes());
        }
        b[24..26].copy_from_slice(&p.ring.to_le_bytes());
        data.extend_from_slice(&b);
    }
    let width = points.len() as u32;
    PointCloud2 {
        header: real.header.clone(),
        height: 1,
        width,
        fields: FIELDS
            .iter()
            .map(|&(name, offset, datatype)| PointField {
                name: name.into(),
                offset,
                datatype,
                count: 1,
            })
            .collect(),
        is_bigendian: false,
        point_step: POINT_STEP as u32,
        row_step: POINT_STEP as u32 * width,
        data,
        is_dense: true,
    }
}

/// The node's parameters (read once). Keep alive as long as the node.
struct Params {
    world: ReadOnlyParameter<Arc<str>>,
    models: ReadOnlyParameter<Arc<str>>,
    lidar_xyz: ReadOnlyParameter<Arc<[f64]>>,
    lidar_rpy: ReadOnlyParameter<Arc<[f64]>>,
    near_radius: ReadOnlyParameter<f64>,
    max_gap: ReadOnlyParameter<f64>,
    cut_boxes: ReadOnlyParameter<Arc<[f64]>>,
    seed: ReadOnlyParameter<i64>,
    threads: ReadOnlyParameter<i64>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        let number = |name: &str, default: f64| -> Result<ReadOnlyParameter<f64>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        };
        let list = |name: &str, default: &[f64]| -> Result<ReadOnlyParameter<Arc<[f64]>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from(default))
                .read_only()?)
        };
        let text = |name: &str| -> Result<ReadOnlyParameter<Arc<str>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from(""))
                .read_only()?)
        };
        Ok(Self {
            world: text("world")?,
            models: text("models")?,
            lidar_xyz: list("lidar_xyz", &[0.0; 3])?,
            lidar_rpy: list("lidar_rpy", &[0.0; 3])?,
            near_radius: number("near_radius", Rules::NEAR_RADIUS)?,
            max_gap: number("max_gap", Rules::MAX_GAP)?,
            cut_boxes: list("cut_boxes", &[])?,
            seed: node.declare_parameter("seed").default(13).read_only()?,
            threads: node.declare_parameter("threads").default(4).read_only()?,
        })
    }
}
