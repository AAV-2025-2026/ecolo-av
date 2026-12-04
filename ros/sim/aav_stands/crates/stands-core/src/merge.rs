//! The lidar merge: real points near the car, the campus's points far from it.
//!
//! ```text
//!   real scan (lidar_link) ──> under near_radius, outside every cut box ──┐
//!                                                                         ├─> one cloud
//!   the campus, cast from the twin's pose at the scan's stamp ──> from ───┘
//!   near_radius out (only when that pose is at most max_gap from the stamp)
//! ```
//!
//! The radius is measured flat, in the lidar's x-y plane: "a person within 4 m" is 4 m
//! across the ground whatever their height. The cut boxes (`lidar_link`, m) remove real
//! points that belong to the garage, not the campus: its walls, the stands.
//! Missing or late far points: the real near points alone, and a [`FarProblem`] to warn.

use std::fmt;

use sim_core::lidar::{LidarSpec, Scan};
use sim_core::math::Pose;
use sim_core::noise::Noise;
use sim_core::scene::Scene;

/// One point in `lidar_link` (m), with what the merged cloud carries of it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Point {
    /// m, forward.
    pub x: f32,
    /// m, left.
    pub y: f32,
    /// m, up.
    pub z: f32,
    /// The lidar's intensity (0 for a cast point).
    pub intensity: f32,
    /// The beam, 0 = the lowest.
    pub ring: u16,
}

impl Point {
    /// m: the distance across the ground from the lidar.
    #[must_use]
    pub fn flat_range(&self) -> f32 {
        self.x.hypot(self.y)
    }
}

/// A box in `lidar_link` (m): its lowest and highest corners.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutBox {
    /// x, y, z at the low corner.
    pub min: [f32; 3],
    /// x, y, z at the high corner.
    pub max: [f32; 3],
}

impl CutBox {
    /// Boxes from a flat list, six numbers each (x, y, z low; x, y, z high), as the
    /// `cut_boxes` parameter holds them.
    ///
    /// # Errors
    ///
    /// [`RulesError::CutBoxes`] when the count isn't a multiple of 6, or a box's low
    /// corner isn't below its high one.
    pub fn from_flat(numbers: &[f64]) -> Result<Vec<CutBox>, RulesError> {
        if !numbers.len().is_multiple_of(6) {
            return Err(RulesError::CutBoxes(format!(
                "{} numbers: six a box (x, y, z low; x, y, z high)",
                numbers.len()
            )));
        }
        numbers
            .as_chunks::<6>()
            .0
            .iter()
            .enumerate()
            .map(|(i, n)| {
                let min = [n[0] as f32, n[1] as f32, n[2] as f32];
                let max = [n[3] as f32, n[4] as f32, n[5] as f32];
                if min.iter().zip(&max).all(|(lo, hi)| lo < hi) {
                    Ok(CutBox { min, max })
                } else {
                    Err(RulesError::CutBoxes(format!(
                        "box {i}: its low corner {min:?} must be below its high one {max:?}"
                    )))
                }
            })
            .collect()
    }

    /// Whether the point is inside.
    #[must_use]
    pub fn contains(&self, p: &Point) -> bool {
        let at = [p.x, p.y, p.z];
        at.iter()
            .zip(self.min.iter().zip(&self.max))
            .all(|(v, (lo, hi))| lo <= v && v <= hi)
    }
}

/// Why the rules can't be used.
#[derive(Debug, Clone, PartialEq)]
pub enum RulesError {
    /// `near_radius` must be above 0.
    NearRadius(f64),
    /// `max_gap` must be above 0.
    MaxGap(f64),
    /// The cut boxes don't read.
    CutBoxes(String),
}

impl fmt::Display for RulesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RulesError::NearRadius(r) => write!(f, "near_radius must be above 0 m, not {r}"),
            RulesError::MaxGap(g) => write!(f, "max_gap must be above 0 s, not {g}"),
            RulesError::CutBoxes(why) => write!(f, "cut_boxes: {why}"),
        }
    }
}

impl std::error::Error for RulesError {}

/// The merge's settings (`config/stands.yaml`).
#[derive(Debug, Clone, PartialEq)]
pub struct Rules {
    /// m, flat: real points inside, cast points from here out.
    pub near_radius: f32,
    /// s: the most a far cast's pose may be from the real scan's stamp.
    pub max_gap: f64,
    /// Real points inside one of these are dropped (the garage).
    pub cut_boxes: Vec<CutBox>,
}

impl Rules {
    /// The design's: 4 m, 50 ms, no cut boxes (the garage isn't measured yet).
    pub const NEAR_RADIUS: f64 = 4.0;
    /// s.
    pub const MAX_GAP: f64 = 0.05;

    /// Rules, checked.
    ///
    /// # Errors
    ///
    /// [`RulesError`] for a radius or gap not above 0.
    pub fn new(near_radius: f64, max_gap: f64, cut_boxes: Vec<CutBox>) -> Result<Self, RulesError> {
        if near_radius.is_nan() || near_radius <= 0.0 {
            return Err(RulesError::NearRadius(near_radius));
        }
        if max_gap.is_nan() || max_gap <= 0.0 {
            return Err(RulesError::MaxGap(max_gap));
        }
        Ok(Self {
            near_radius: near_radius as f32,
            max_gap,
            cut_boxes,
        })
    }
}

impl Default for Rules {
    fn default() -> Self {
        Self {
            near_radius: Self::NEAR_RADIUS as f32,
            max_gap: Self::MAX_GAP,
            cut_boxes: Vec::new(),
        }
    }
}

/// The far points for one real scan, as the node found them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Far<'a> {
    /// No pose of the twin yet (or no campus).
    Missing,
    /// Cast from the twin's pose `gap` seconds from the real scan's stamp.
    Cast {
        /// s between the pose's stamp and the scan's.
        gap: f64,
        /// The cast points, in `lidar_link`.
        points: &'a [Point],
    },
}

/// Why a scan went out with its near points only.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FarProblem {
    /// No far points at all.
    Missing,
    /// The far points' pose was `gap` s from the scan: over `max_gap`.
    Late {
        /// s.
        gap: f64,
    },
}

impl fmt::Display for FarProblem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FarProblem::Missing => {
                f.write_str("no far points (no twin pose yet): near points only")
            }
            FarProblem::Late { gap } => write!(
                f,
                "the far points are {:.0} ms from the real scan: near points only",
                gap * 1e3
            ),
        }
    }
}

/// One merged scan.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Merged {
    /// The real near points, then the far ones.
    pub points: Vec<Point>,
    /// Real points kept.
    pub near: usize,
    /// Real points dropped in a cut box.
    pub cut: usize,
    /// Far points added.
    pub far: usize,
    /// s between the far points' pose and the scan (None: no far points).
    pub gap: Option<f64>,
    /// Why there are no far points, if there aren't.
    pub problem: Option<FarProblem>,
}

/// Merge one real scan with its far points by `rules`.
#[must_use]
pub fn merge(real: &[Point], far: Far<'_>, rules: &Rules) -> Merged {
    let r = rules.near_radius;
    let mut out = Merged {
        points: Vec::with_capacity(real.len() * 2),
        ..Merged::default()
    };
    for p in real.iter().filter(|p| p.flat_range() < r) {
        if rules.cut_boxes.iter().any(|b| b.contains(p)) {
            out.cut += 1;
        } else {
            out.points.push(*p);
        }
    }
    out.near = out.points.len();
    match far {
        Far::Missing => out.problem = Some(FarProblem::Missing),
        Far::Cast { gap, .. } if gap.is_nan() || gap > rules.max_gap => {
            out.gap = Some(gap);
            out.problem = Some(FarProblem::Late { gap });
        }
        Far::Cast { gap, points } => {
            out.gap = Some(gap);
            out.points
                .extend(points.iter().filter(|p| p.flat_range() >= r));
            out.far = out.points.len() - out.near;
        }
    }
    out
}

/// The campus's points as the roof lidar sees them from `lidar` (its pose in the map), in
/// `lidar_link`: Ravensim's own ray casting (sim-core `lidar.rs`).
#[must_use]
pub fn cast_far(
    spec: &LidarSpec,
    scene: &Scene,
    lidar: &Pose,
    noise: &mut Noise,
    threads: usize,
) -> Vec<Point> {
    let scan = Scan::cast(spec, scene, lidar, noise, threads);
    scan.hits()
        .map(|(p, ring)| Point {
            x: p.x as f32,
            y: p.y as f32,
            z: p.z as f32,
            intensity: 0.0,
            ring,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::math::{Rot3, Vec3};
    use sim_core::scene::{Mesh, Scene};

    fn at(x: f32, y: f32) -> Point {
        Point {
            x,
            y,
            z: 0.0,
            ..Point::default()
        }
    }

    #[test]
    fn a_real_point_at_3_9_m_is_kept_and_at_4_1_m_replaced() {
        let real = [at(3.9, 0.0), at(0.0, -4.1)];
        let cast = [at(4.1, 0.0), at(2.0, 0.0), at(0.0, 30.0)];
        let m = merge(
            &real,
            Far::Cast {
                gap: 0.0,
                points: &cast,
            },
            &Rules::default(),
        );
        assert_eq!(m.points, vec![at(3.9, 0.0), at(4.1, 0.0), at(0.0, 30.0)]);
        assert_eq!((m.near, m.far, m.cut), (1, 2, 0));
        assert_eq!(m.problem, None);
    }

    #[test]
    fn a_real_point_inside_a_cut_box_is_removed() {
        let wall = CutBox::from_flat(&[1.0, -3.0, -1.0, 1.5, 3.0, 2.0]).expect("one box");
        let rules = Rules::new(4.0, 0.05, wall).expect("rules");
        let real = [at(1.2, 0.0), at(0.5, 0.0), at(1.2, 3.5)];
        let m = merge(
            &real,
            Far::Cast {
                gap: 0.01,
                points: &[],
            },
            &rules,
        );
        assert_eq!(m.points, vec![at(0.5, 0.0), at(1.2, 3.5)]);
        assert_eq!((m.near, m.cut), (2, 1));
    }

    #[test]
    fn a_far_cast_over_50_ms_old_gives_near_points_and_a_warning() {
        let real = [at(1.0, 0.0), at(10.0, 0.0)];
        let cast = [at(20.0, 0.0)];
        let late = merge(
            &real,
            Far::Cast {
                gap: 0.051,
                points: &cast,
            },
            &Rules::default(),
        );
        assert_eq!(late.points, vec![at(1.0, 0.0)]);
        assert_eq!(late.problem, Some(FarProblem::Late { gap: 0.051 }));
        assert!(late.problem.expect("late").to_string().contains("51 ms"));
        let missing = merge(&real, Far::Missing, &Rules::default());
        assert_eq!((missing.points.len(), missing.far), (1, 0));
        assert_eq!(missing.problem, Some(FarProblem::Missing));
        let on_time = merge(
            &real,
            Far::Cast {
                gap: 0.05,
                points: &cast,
            },
            &Rules::default(),
        );
        assert_eq!((on_time.far, on_time.problem), (1, None));
        // A NaN gap is never on time.
        let nan = merge(
            &real,
            Far::Cast {
                gap: f64::NAN,
                points: &cast,
            },
            &Rules::default(),
        );
        assert_eq!(nan.far, 0);
    }

    #[test]
    fn bad_rules_are_refused() {
        assert!(Rules::new(0.0, 0.05, Vec::new()).is_err());
        assert!(Rules::new(4.0, f64::NAN, Vec::new()).is_err());
        assert!(CutBox::from_flat(&[1.0; 5]).is_err());
        assert!(CutBox::from_flat(&[0.0, 0.0, 0.0, 1.0, 1.0, 0.0]).is_err());
        assert_eq!(CutBox::from_flat(&[]).expect("none"), Vec::new());
    }

    #[test]
    fn the_far_cast_sees_a_wall_from_the_twins_pose() {
        // A wall 10 m east of the origin; the lidar 1.5 m up, at (2, 0), facing east.
        let wall = Mesh::cuboid(Vec3::new(0.2, 20.0, 6.0));
        let mut scene = Scene::new(Vec::new());
        scene.place(
            "wall",
            &wall,
            &Pose::new(Vec3::new(10.0, 0.0, 3.0), Rot3::IDENTITY),
        );
        let lidar = Pose::from_xyz_rpy([2.0, 0.0, 1.5], [0.0; 3]);
        let points = cast_far(&LidarSpec::ROOF, &scene, &lidar, &mut Noise::new(1), 2);
        let ahead: Vec<_> = points.iter().filter(|p| p.y.abs() < 0.05).collect();
        assert!(!ahead.is_empty());
        for p in ahead {
            assert!(
                (p.x - 7.9).abs() < 0.2,
                "the wall's face 7.9 m ahead: {p:?}"
            );
        }
    }
}
