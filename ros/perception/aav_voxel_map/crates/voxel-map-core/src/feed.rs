//! One lidar cloud through the live map, as the node does it (no ROS): the points to
//! `base_link` by the lidar's mount, the road fitted (today's `voxels`), the points to
//! `odom` by the car's pose, into the map, and the costmap's cubes and the road's squares
//! out. Its buffers are kept from cloud to cloud, so a steady drive allocates nothing
//! large (the node's memory, 15 Dec: freed clouds' buffers piled up in the allocator).

use std::time::Instant;

use voxels::{counts, fit_ground, ground_squares, CubeShape, Mount, Point, Pose2};

use crate::grid::Level;
use crate::live::{Added, LiveMap, LiveRules};
use crate::lod::LodRing;
use crate::project::Band;
use crate::Vec3;

/// The live map and what it is fed with.
#[derive(Debug, Clone)]
pub struct Feed {
    /// The band's shape: heights above the road, range, the car's outline.
    pub shape: CubeShape,
    /// Where the lidar sits on the car.
    pub mount: Mount,
    /// The map, in `odom`.
    pub live: LiveMap,
    base: Vec<Point>,
    in_odom: Vec<Vec3>,
    cubes: Vec<Point>,
    ground: Vec<Point>,
}

impl Feed {
    /// An empty map fed by a lidar at `mount`, its band cut by `shape`, kept by `rules`.
    #[must_use]
    pub fn new(shape: CubeShape, mount: Mount, rules: LiveRules) -> Self {
        Feed {
            shape,
            mount,
            live: LiveMap::new(rules),
            base: Vec::new(),
            in_odom: Vec::new(),
            cubes: Vec::new(),
            ground: Vec::new(),
        }
    }

    /// One cloud, `points` in the lidar's frame, taken at `stamp` s with the car at
    /// `pose` in `odom`. Afterwards [`Feed::cubes`] and [`Feed::ground`] hold its output.
    pub fn add(&mut self, points: &[Point], pose: Pose2, stamp: f64) -> Added {
        let start = Instant::now();
        let (shape, mount) = (&self.shape, &self.mount);
        self.base.clear();
        self.base.extend(
            points
                .iter()
                .map(|p| mount.to_base(p))
                .filter(|p| counts(p, shape)),
        );
        let road = fit_ground(&self.base, shape);
        self.ground = ground_squares(&self.base, shape, road);
        let turn = Turn::of(pose);
        self.in_odom.clear();
        self.in_odom
            .extend(self.base.iter().map(|p| turn.to_odom([p.x, p.y, p.z])));
        let lidar = xyz(pose.to_odom(&mount.to_base(&Point::new(0.0, 0.0, 0.0))));
        let cloud_in = start.elapsed();
        let mut added = self
            .live
            .add(&self.in_odom, [pose.x, pose.y, 0.0], lidar, stamp);
        added.times.cloud_in = cloud_in;
        let band_start = Instant::now();
        let band = Band {
            min_height: shape.min_height,
            max_height: shape.max_height,
            range: shape.range_max,
        };
        self.cubes.clear();
        self.cubes.extend(
            self.live
                .cubes(move |p| turn.to_base(p), |x, y| road.height(x, y), band)
                .map(|p| Point::new(p[0], p[1], p[2])),
        );
        added.times.band = band_start.elapsed();
        added
    }

    /// The map to look at, round the car at `pose`: each ring's occupied voxels
    /// ([`crate::screen_rings`]), their centres in `base_link`, and their level.
    pub fn lod<'a>(
        &'a self,
        pose: Pose2,
        rings: &'a [LodRing],
    ) -> impl Iterator<Item = (Vec3, Level)> + 'a {
        let turn = Turn::of(pose);
        self.live
            .map
            .lod([pose.x, pose.y, 0.0], rings)
            .map(move |(c, level)| (turn.to_base(c), level))
    }

    /// The last cloud's cubes: each occupied 0.25 m voxel in the band, in `base_link`.
    #[must_use]
    pub fn cubes(&self) -> &[Point] {
        &self.cubes
    }

    /// The road the last cloud saw: the centre of each flat square, in `base_link`.
    #[must_use]
    pub fn ground(&self) -> &[Point] {
        &self.ground
    }
}

/// The car's pose with its sine and cosine worked out once a cloud, not once a point.
#[derive(Debug, Clone, Copy)]
struct Turn {
    x: f64,
    y: f64,
    sin: f64,
    cos: f64,
}

impl Turn {
    fn of(pose: Pose2) -> Self {
        let (sin, cos) = pose.yaw.sin_cos();
        Turn {
            x: pose.x,
            y: pose.y,
            sin,
            cos,
        }
    }

    /// As [`Pose2::to_odom`].
    fn to_odom(self, p: Vec3) -> Vec3 {
        [
            self.x + self.cos * p[0] - self.sin * p[1],
            self.y + self.sin * p[0] + self.cos * p[1],
            p[2],
        ]
    }

    /// As [`Pose2::to_base`].
    fn to_base(self, p: Vec3) -> Vec3 {
        let (dx, dy) = (p[0] - self.x, p[1] - self.y);
        [
            self.cos * dx + self.sin * dy,
            -self.sin * dx + self.cos * dy,
            p[2],
        ]
    }
}

fn xyz(p: Point) -> Vec3 {
    [p.x, p.y, p.z]
}
