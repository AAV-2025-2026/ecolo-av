//! One lidar cloud through the live map, as the node does it (no ROS): the points to
//! `base_link` by the lidar's mount, the road fitted (today's `voxels`), the points to
//! `odom` by the car's pose as heights above that road, into the map, and the costmap's cubes and the road's squares
//! out. Its buffers are kept from cloud to cloud, so a steady drive allocates nothing
//! large (the node's memory, 15 Dec: freed clouds' buffers piled up in the allocator).

use std::time::Instant;

use voxels::{counts, fit_ground, ground_squares, CubeShape, Mount, Point, Pose2};

use crate::grid::Level;
use crate::live::{Added, LiveMap, LiveRules};
use crate::lod::{LodRing, LodVoxel};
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
    /// The planner's far cubes: 0.5 m voxels from `far.from` to `far.to` m (`None`: off).
    pub far: Option<Far>,
    far_cubes: Vec<Point>,
}

/// The planner's view past the costmap's cubes: coarse far (the map's level 2, 0.5 m),
/// as the 0.25 m cubes are fine near.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Far {
    /// m from `base_link`, flat: from here.
    pub from: f64,
    /// m: out to here.
    pub to: f64,
}

/// The far cubes' level: 0.5 m.
pub const FAR_LEVEL: Level = match Level::new(2) {
    Some(level) => level,
    None => Level::FINEST,
};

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
            far: None,
            far_cubes: Vec::new(),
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
        // Into the map as heights above this cloud's own road: the body's lean (braking,
        // a wheel up a kerb) is this cloud's alone, and a voxel holds points from many
        // clouds. Measured from today's road instead, the road laid down level stood
        // 0.3 m over a road tilted 1 degree at 18 m: a ring of cubes (the s-course's 208).
        let plane = road.plane();
        let level = move |p: &Point| [p.x, p.y, p.z - plane.height(p.x, p.y)];
        let turn = Turn::of(pose);
        self.in_odom.clear();
        self.in_odom
            .extend(self.base.iter().map(|p| turn.to_odom(level(p))));
        let lidar = turn.to_odom(level(&mount.to_base(&Point::new(0.0, 0.0, 0.0))));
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
        // The map's heights are above the road already; out, in base_link as the body
        // leans now.
        let on_road = |_: f64, _: f64| 0.0;
        let to_base = move |p: Vec3| Point::new(p[0], p[1], p[2] + plane.height(p[0], p[1]));
        self.cubes.clear();
        self.cubes.extend(
            self.live
                .cubes(move |p| turn.to_base(p), on_road, band)
                .map(to_base),
        );
        self.far_cubes.clear();
        if let Some(far) = self.far {
            let from_squared = far.from * far.from;
            let band = Band {
                range: far.to,
                ..band
            };
            self.far_cubes.extend(
                self.live
                    .map
                    .band(FAR_LEVEL, move |p| turn.to_base(p), on_road, band)
                    .filter(|p| p[0] * p[0] + p[1] * p[1] >= from_squared)
                    .map(to_base),
            );
        }
        added.times.band = band_start.elapsed();
        added
    }

    /// The last cloud's far cubes ([`Feed::far`]): each occupied 0.5 m voxel in the band
    /// between `from` and `to`, in `base_link`; none with `far` off.
    #[must_use]
    pub fn far_cubes(&self) -> &[Point] {
        &self.far_cubes
    }

    /// The map to look at, round the car at `pose`: each ring's occupied voxels
    /// ([`crate::screen_rings`]), their centres in `base_link` (z above the road), their
    /// level, and whether they are the road.
    pub fn lod<'a>(
        &'a self,
        pose: Pose2,
        rings: &'a [LodRing],
    ) -> impl Iterator<Item = LodVoxel> + 'a {
        let turn = Turn::of(pose);
        self.live
            .map
            .lod([pose.x, pose.y, 0.0], rings)
            .map(move |v| LodVoxel {
                centre: turn.to_base(v.centre),
                ..v
            })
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

#[cfg(test)]
mod far_tests {
    use super::*;

    /// A flat road out to 45 m, a post 8 m ahead and a wall 26 m ahead, in the lidar's
    /// frame (1.8 m up).
    fn scene() -> Vec<Point> {
        let mut out = Vec::new();
        for i in 0..450 {
            for j in -30..30 {
                out.push(Point::new(f64::from(i) * 0.1, f64::from(j) * 0.1, -1.8));
            }
        }
        for k in 0..20 {
            let z = f64::from(k) * 0.05 + 0.4 - 1.8;
            for j in -4..4 {
                out.push(Point::new(8.05, f64::from(j) * 0.05, z));
            }
            for j in -40..40 {
                out.push(Point::new(26.1, f64::from(j) * 0.05, z));
            }
        }
        out
    }

    #[test]
    fn the_far_cubes_are_coarse_and_start_where_asked() {
        let shape = CubeShape {
            range_max: 30.0,
            ..CubeShape::default()
        };
        let mut feed = Feed::new(
            shape,
            Mount::new([0.0, 0.0, 1.8], [0.0; 3]),
            LiveRules::default(),
        );
        feed.far = Some(Far {
            from: 12.0,
            to: 40.0,
        });
        let pose = Pose2 {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };
        for n in 0..5 {
            feed.add(&scene(), pose, f64::from(n) * 0.1);
        }
        let near: Vec<f64> = feed.cubes().iter().map(|p| p.x).collect();
        let far: Vec<f64> = feed.far_cubes().iter().map(|p| p.x).collect();
        assert!(
            near.iter().any(|x| (*x - 8.0).abs() < 0.5),
            "the post, fine"
        );
        // Fine near, coarse far: the wall's 0.5 m cubes fewer than its 0.25 m ones.
        let wall = |xs: &[f64]| xs.iter().filter(|x| (**x - 26.0).abs() < 0.6).count();
        assert!(
            wall(&far) > 0 && wall(&far) < wall(&near),
            "the wall, coarse"
        );
        assert!(
            far.iter().all(|x| *x > 11.5),
            "the far cubes start at 12 m: {far:?}"
        );
        feed.far = None;
        feed.add(&scene(), pose, 0.6);
        assert!(feed.far_cubes().is_empty());
    }

    /// A flat road all round the car out to 30 m, 1.8 m under the lidar, seen with the
    /// body pitched `pitch` rad (+ nose down): the lidar's frame turns with the body.
    fn road_pitched(pitch: f64) -> Vec<Point> {
        let (s, c) = pitch.sin_cos();
        let mut out = Vec::new();
        for i in -300..300 {
            for j in -300..300 {
                let (x, y) = (f64::from(i) * 0.1, f64::from(j) * 0.1);
                if x.hypot(y) > 30.0 {
                    continue;
                }
                // The road point in base_link of a body pitched by `pitch` (about y),
                // then in the lidar's frame 1.8 m up.
                out.push(Point::new(c * x, y, s * x - 1.8));
            }
        }
        out
    }

    /// The s-course's 208 (15 Dec): the car braked after gate 2 and its body pitched for
    /// a cloud or two; the road fitted to that cloud tilted with it, and the map's road
    /// voxels, laid down level, stood above that tilted road far out: a ring of "cubes"
    /// 15 to 30 m round the car, which the planner's costmap kept. Each cloud's points go
    /// into the map as heights above its own road, so a lean of the body is no obstacle.
    #[test]
    fn a_pitched_body_puts_no_cubes_on_the_road() {
        let shape = CubeShape {
            range_max: 30.0,
            ..CubeShape::default()
        };
        let mut feed = Feed::new(
            shape,
            Mount::new([0.0, 0.0, 1.8], [0.0; 3]),
            LiveRules::default(),
        );
        feed.far = Some(Far {
            from: 12.0,
            to: 30.0,
        });
        let pose = Pose2 {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };
        for n in 0..5 {
            feed.add(&road_pitched(0.0), pose, f64::from(n) * 0.1);
        }
        assert!(feed.cubes().is_empty() && feed.far_cubes().is_empty());
        for (n, pitch) in [2.0_f64, -2.0, 3.0, -3.0].into_iter().enumerate() {
            let added = feed.add(
                &road_pitched(pitch.to_radians()),
                pose,
                0.5 + 0.1 * n as f64,
            );
            assert!(added.points > 0);
            assert!(
                feed.cubes().is_empty(),
                "{pitch} degrees: {} road cubes, the nearest {:?}",
                feed.cubes().len(),
                feed.cubes()
                    .iter()
                    .map(|p| p.x.hypot(p.y))
                    .fold(f64::INFINITY, f64::min)
            );
            assert!(
                feed.far_cubes().is_empty(),
                "{pitch} degrees: {} far road cubes",
                feed.far_cubes().len()
            );
        }
    }
}
