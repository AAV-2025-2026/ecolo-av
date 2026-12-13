//! radar_clusters' node, as a library: the `radar_clusters` program (`main.rs`) and the
//! lidar group (`aav_lidar_group`, the four lidar and radar nodes in one program) both
//! build it from here, so the two answer the same. The program's own docstring
//! (`main.rs`) says what the node subscribes, publishes and declares.

use std::time::Duration;

use anyhow::{Context as _, Result};
use radar_clustering::{
    cloud::{self, CloudView, Field, CLUSTER_FIELDS, CLUSTER_POINT_STEP},
    cluster, colour, Cluster, Metres, Point, Settings, BOX_MARGIN,
};
use rclrs::*;
use ros_env::geometry_msgs::msg::{Point as Position, Pose, Vector3};
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
use ros_env::std_msgs::msg::{ColorRGBA, Header};
use ros_env::visualization_msgs::msg::{Marker, MarkerArray};

/// The boxes' namespace in RViz: the node's name.
const NAMESPACE: &str = "radar_clusters";
/// How see-through the boxes are: 0.2, as the C++ drew them.
const BOX_ALPHA: f32 = 0.2;

/// The radar's points: the topic, best effort, as the radar publishes them.
#[must_use]
pub fn radar_options() -> PrimitiveOptions<'static> {
    "/sensors/radar/points".best_effort()
}

/// The node: its settings, publishers and parameters (kept alive with it).
pub struct RadarClusters {
    settings: Settings,
    out: Output,
    logger: Logger,
    _params: Params,
}

impl RadarClusters {
    /// Declares the node's parameters, says its settings in the log, and makes its
    /// publishers.
    ///
    /// # Errors
    ///
    /// A bad parameter, or a publisher that can't be made.
    pub fn new(node: &Node) -> Result<Self> {
        let params = Params::declare(node)?;
        let (eps, minimum_points) = (params.eps.get(), params.minimum_points.get());
        let min_points = usize::try_from(minimum_points)
            .with_context(|| format!("minimum_points {minimum_points} is not a count"))?;
        let settings = Settings::new(Metres(eps), min_points)
            .with_context(|| format!("eps {eps} m, minimum_points {minimum_points}"))?;
        log_info!(
            node.logger(),
            "Clustering /sensors/radar/points: eps {eps} m, minimum_points {minimum_points}"
        );
        Ok(Self {
            settings,
            out: Output {
                clusters: node.create_publisher("/perception/radar/clusters")?,
                boxes: node.create_publisher("/perception/radar/cluster_boxes")?,
            },
            logger: node.logger().clone(),
            _params: params,
        })
    }

    /// Clusters one radar cloud and publishes its clusters and their boxes. Returns the
    /// clusters cloud as published (the lidar group hands it to `things` in memory); none
    /// for a cloud that can't be read (logged at most every second).
    pub fn on_radar(&self, radar: &PointCloud2) -> Option<PointCloud2> {
        match self.out.publish(radar, &self.settings) {
            Ok(clusters) => Some(clusters),
            Err(e) => {
                log_warn!(self.logger.throttle(Duration::from_secs(1)), "{e:#}");
                None
            }
        }
    }
}

/// The node's parameters; car.launch.py and bench.launch.py set them through
/// radar_clusters.launch.py.
///
/// Keep this alive as long as the node: rclrs undeclares a parameter when its handle is
/// dropped, and then `ros2 param` can't see it. Read-only, because they are read once.
struct Params {
    eps: ReadOnlyParameter<f64>,
    minimum_points: ReadOnlyParameter<i64>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        Ok(Self {
            eps: node.declare_parameter("eps").default(0.8).read_only()?, // m
            minimum_points: node
                .declare_parameter("minimum_points")
                .default(15)
                .read_only()?,
        })
    }
}

/// The two publishers.
struct Output {
    clusters: Publisher<PointCloud2>,
    boxes: Publisher<MarkerArray>,
}

impl Output {
    /// Clusters one radar cloud, and publishes its clusters and their boxes; returns the
    /// clusters cloud.
    fn publish(&self, radar: &PointCloud2, settings: &Settings) -> Result<PointCloud2> {
        let view = CloudView {
            fields: radar.fields.iter().map(field).collect(),
            width: radar.width,
            height: radar.height,
            point_step: radar.point_step,
            row_step: radar.row_step,
            is_bigendian: radar.is_bigendian,
            data: &radar.data,
        };
        let points = cloud::read_points(&view).context("reading /sensors/radar/points")?;
        let clusters = cluster(&points, settings);
        let cloud = clusters_cloud(&radar.header, &points, &clusters);
        self.clusters.publish(&cloud)?;
        self.boxes.publish(boxes(&radar.header, &clusters))?;
        Ok(cloud)
    }
}

fn field(f: &PointField) -> Field<'_> {
    Field {
        name: &f.name,
        offset: f.offset,
        datatype: f.datatype,
        count: f.count,
    }
}

/// The clustered points, one row, in the radar's frame and time.
fn clusters_cloud(header: &Header, points: &[Point], clusters: &[Cluster]) -> PointCloud2 {
    let data = cloud::write_clusters(points, clusters);
    let width = u32::try_from(data.len()).unwrap_or(u32::MAX) / CLUSTER_POINT_STEP;
    PointCloud2 {
        header: header.clone(),
        height: 1,
        width,
        fields: CLUSTER_FIELDS
            .iter()
            .map(|f| PointField {
                name: f.name.to_string(),
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        is_bigendian: false,
        point_step: CLUSTER_POINT_STEP,
        row_step: CLUSTER_POINT_STEP.saturating_mul(width),
        data,
        is_dense: true,
    }
}

/// A DELETEALL for this node's boxes, then a box round each cluster: id 1 for the first,
/// as the clusters cloud numbers them.
fn boxes(header: &Header, clusters: &[Cluster]) -> MarkerArray {
    let clear = Marker {
        header: header.clone(),
        ns: NAMESPACE.into(),
        action: Marker::DELETEALL,
        ..Marker::default()
    };
    let cubes = clusters.iter().enumerate().map(|(index, c)| {
        let cube = c.bounds.padded(BOX_MARGIN);
        let ([x, y, z], [sx, sy, sz]) = (cube.centre, cube.size);
        let [r, g, b] = colour(index).unit();
        Marker {
            header: header.clone(),
            ns: NAMESPACE.into(),
            id: i32::try_from(index + 1).unwrap_or(i32::MAX),
            type_: Marker::CUBE,
            action: Marker::ADD,
            pose: Pose {
                position: Position { x, y, z },
                ..Pose::default()
            },
            scale: Vector3 {
                x: sx,
                y: sy,
                z: sz,
            },
            color: ColorRGBA {
                r,
                g,
                b,
                a: BOX_ALPHA,
            },
            ..Marker::default()
        }
    });
    MarkerArray {
        markers: std::iter::once(clear).chain(cubes).collect(),
    }
}
