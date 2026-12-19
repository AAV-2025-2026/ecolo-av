//! The lidar on the level body, and each point moved to the cloud's stamp (TODO 5c,
//! `docs/designs/2026-12-18_level-body.md`, steps 6 and D15). No ROS.
//!
//! ```text
//! a point, in the lidar's frame
//!   ─ mount ─▶ body_lidar (base_link at rest) ─ mast ─▶ body ─ body ─▶ base_link
//! ```
//!
//! `level_body` publishes `base_link → body` (the body's sway about its pivots) and
//! `body → body_lidar` (the mast's swing). [`Leans`] keeps each for 1 s; at a cloud's
//! stamp the two, interpolated, put the lidar's mount where the lidar really was
//! ([`Rigid::mount`]). [`Motion`] is the car's planar motion over the sweep: a point taken
//! `dt` s after the stamp is moved to where it is in `base_link` at the stamp.

use std::collections::VecDeque;

use crate::Vec3;

/// s of frames kept.
pub const LEANS_KEPT: f64 = 1.0;
/// A frame older than this (s) before a cloud: no frame at all (the cloud as it is).
pub const LEAN_TOO_OLD: f64 = 0.5;

/// A rigid motion: `p → rotation p + translation`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rigid {
    /// Row by row.
    pub rotation: [[f64; 3]; 3],
    /// m.
    pub translation: Vec3,
}

impl Rigid {
    /// The identity.
    #[must_use]
    pub fn identity() -> Self {
        Self::from_xyz_rpy([0.0; 3], [0.0; 3])
    }

    /// At `xyz` (m), turned by `rpy` (rad, as URDF and REP-103 mean them: Rz Ry Rx).
    #[must_use]
    pub fn from_xyz_rpy(xyz: Vec3, rpy: Vec3) -> Self {
        let [(sr, cr), (sp, cp), (sy, cy)] = rpy.map(f64::sin_cos);
        Self {
            rotation: [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            translation: xyz,
        }
    }

    /// A TF transform: the quaternion (x, y, z, w; normalised here) and the translation.
    #[must_use]
    pub fn from_lean(lean: &Lean) -> Self {
        let n = lean.q.iter().map(|v| v * v).sum::<f64>().sqrt();
        let [x, y, z, w] = if n > 0.0 {
            lean.q.map(|v| v / n)
        } else {
            [0.0, 0.0, 0.0, 1.0]
        };
        Self {
            rotation: [
                [
                    1.0 - 2.0 * (y * y + z * z),
                    2.0 * (x * y - z * w),
                    2.0 * (x * z + y * w),
                ],
                [
                    2.0 * (x * y + z * w),
                    1.0 - 2.0 * (x * x + z * z),
                    2.0 * (y * z - x * w),
                ],
                [
                    2.0 * (x * z - y * w),
                    2.0 * (y * z + x * w),
                    1.0 - 2.0 * (x * x + y * y),
                ],
            ],
            translation: lean.t,
        }
    }

    /// `p` moved.
    #[must_use]
    pub fn apply(&self, p: Vec3) -> Vec3 {
        let r = &self.rotation;
        std::array::from_fn(|i| {
            r[i][0] * p[0] + r[i][1] * p[1] + r[i][2] * p[2] + self.translation[i]
        })
    }

    /// `self` after `inner`: `p → self (inner p)`.
    #[must_use]
    pub fn then(&self, inner: &Rigid) -> Rigid {
        let a = &self.rotation;
        let b = &inner.rotation;
        let moved = self.apply(inner.translation);
        Rigid {
            rotation: std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum())
            }),
            translation: moved,
        }
    }

    /// The motion back.
    #[must_use]
    pub fn inverse(&self) -> Rigid {
        let r = &self.rotation;
        let rotation: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]));
        let t = self.translation;
        Rigid {
            rotation,
            translation: std::array::from_fn(|i| {
                -(rotation[i][0] * t[0] + rotation[i][1] * t[1] + rotation[i][2] * t[2])
            }),
        }
    }

    /// Roll, pitch, yaw (rad) of the rotation, as [`Rigid::from_xyz_rpy`] takes them.
    #[must_use]
    pub fn rpy(&self) -> Vec3 {
        let r = &self.rotation;
        [
            r[2][1].atan2(r[2][2]),
            (-r[2][0]).clamp(-1.0, 1.0).asin(),
            r[1][0].atan2(r[0][0]),
        ]
    }

    /// The lidar's mount on the swaying body: `body` (`base_link → body`) after `mast`
    /// (`body → body_lidar`) after `self` (the mount at rest).
    #[must_use]
    pub fn mount(&self, body: &Rigid, mast: &Rigid) -> Rigid {
        body.then(&mast.then(self))
    }
}

/// One TF transform as it came: rotation as a quaternion (x, y, z, w), translation (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lean {
    /// x, y, z, w.
    pub q: [f64; 4],
    /// m.
    pub t: Vec3,
}

impl Lean {
    /// None.
    pub const LEVEL: Lean = Lean {
        q: [0.0, 0.0, 0.0, 1.0],
        t: [0.0; 3],
    };

    /// Between `self` (0) and `other` (1): the quaternions' normalised blend (small
    /// angles), the translations' line.
    #[must_use]
    pub fn lerp(&self, other: &Lean, k: f64) -> Lean {
        let dot: f64 = self.q.iter().zip(other.q).map(|(a, b)| a * b).sum();
        let sign = if dot < 0.0 { -1.0 } else { 1.0 };
        let q: [f64; 4] = std::array::from_fn(|i| self.q[i] + (sign * other.q[i] - self.q[i]) * k);
        let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        Lean {
            q: if n > 0.0 {
                q.map(|v| v / n)
            } else {
                Lean::LEVEL.q
            },
            t: std::array::from_fn(|i| self.t[i] + (other.t[i] - self.t[i]) * k),
        }
    }
}

/// The last [`LEANS_KEPT`] s of one frame, oldest first.
#[derive(Debug, Clone, Default)]
pub struct Leans {
    kept: VecDeque<(f64, Lean)>,
}

impl Leans {
    /// Empty.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// A frame at `stamp` s. Time going back (a simulator restarted): start again.
    pub fn push(&mut self, stamp: f64, lean: Lean) {
        if self.kept.back().is_some_and(|(t, _)| stamp < *t) {
            self.kept.clear();
        }
        if self.kept.back().is_some_and(|(t, _)| stamp == *t) {
            self.kept.pop_back();
        }
        self.kept.push_back((stamp, lean));
        while self
            .kept
            .front()
            .is_some_and(|(t, _)| stamp - t > LEANS_KEPT)
        {
            self.kept.pop_front();
        }
    }

    /// The frame at `stamp`: between the two round it; the oldest before them all; the
    /// newest held past them. None while empty, or when the newest is more than
    /// [`LEAN_TOO_OLD`] s before `stamp` (`level_body` stopped).
    #[must_use]
    pub fn at(&self, stamp: f64) -> Option<Lean> {
        let (newest_t, newest) = *self.kept.back()?;
        if stamp - newest_t > LEAN_TOO_OLD {
            return None;
        }
        match self.kept.iter().position(|(t, _)| *t >= stamp) {
            None => Some(newest),
            Some(0) => self.kept.front().map(|(_, l)| *l),
            Some(i) => {
                let ((t0, a), (t1, b)) = (self.kept[i - 1], self.kept[i]);
                Some(a.lerp(&b, (stamp - t0) / (t1 - t0)))
            }
        }
    }

    /// No frame yet.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.kept.is_empty()
    }
}

/// The car's planar motion in `base_link` round a cloud's stamp: m/s forward and left,
/// rad/s.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Motion {
    /// m/s, x forward.
    pub vx: f64,
    /// m/s, y left.
    pub vy: f64,
    /// rad/s, + left.
    pub yaw_rate: f64,
}

impl Motion {
    /// From two poses in `odom` (x, y, yaw), `dt` s apart, seen from the first's heading.
    #[must_use]
    pub fn between(a: [f64; 3], b: [f64; 3], dt: f64) -> Motion {
        if dt <= 0.0 {
            return Motion::default();
        }
        let (s, c) = a[2].sin_cos();
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let turn = (b[2] - a[2] + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        Motion {
            vx: (c * dx + s * dy) / dt,
            vy: (-s * dx + c * dy) / dt,
            yaw_rate: turn / dt,
        }
    }

    /// `base_link` at `dt` s after the stamp, seen from `base_link` at the stamp.
    #[must_use]
    pub fn at(&self, dt: f64) -> Rigid {
        let yaw = self.yaw_rate * dt;
        // Half the turn first: the arc's chord.
        let (s, c) = (yaw / 2.0).sin_cos();
        let (fx, fy) = (self.vx * dt, self.vy * dt);
        Rigid::from_xyz_rpy([c * fx - s * fy, s * fx + c * fy, 0.0], [0.0, 0.0, yaw])
    }
}

/// Each point (in the lidar's frame, the lidar at `mount` in `base_link`) taken
/// `offsets[i]` s after the stamp, moved to where it is from the lidar at the stamp. The
/// points and offsets pair up; extra ones on either side are left.
pub fn deskew(points: &mut [voxels::Point], offsets: &[f64], mount: &Rigid, motion: &Motion) {
    let back = mount.inverse();
    for (p, &dt) in points.iter_mut().zip(offsets) {
        if !dt.is_finite() || dt == 0.0 {
            continue;
        }
        let moved = back.apply(motion.at(dt).apply(mount.apply([p.x, p.y, p.z])));
        *p = voxels::Point::new(moved[0], moved[1], moved[2]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < tol)
    }

    fn lean_of(r: &Rigid) -> Lean {
        // Quaternion from a small rotation (w > 0), as level_body publishes.
        let m = &r.rotation;
        let w = (1.0 + m[0][0] + m[1][1] + m[2][2]).sqrt() / 2.0;
        Lean {
            q: [
                (m[2][1] - m[1][2]) / (4.0 * w),
                (m[0][2] - m[2][0]) / (4.0 * w),
                (m[1][0] - m[0][1]) / (4.0 * w),
                w,
            ],
            t: r.translation,
        }
    }

    #[test]
    fn a_rotation_round_trips_through_rpy_and_the_quaternion() {
        let r = Rigid::from_xyz_rpy([1.0, -0.5, 2.0], [0.05, -0.08, 0.3]);
        let back = Rigid::from_xyz_rpy(r.translation, r.rpy());
        assert!(close(
            back.apply([3.0, 1.0, -1.0]),
            r.apply([3.0, 1.0, -1.0]),
            1e-12
        ));
        let q = Rigid::from_lean(&lean_of(&r));
        assert!(close(
            q.apply([3.0, 1.0, -1.0]),
            r.apply([3.0, 1.0, -1.0]),
            1e-12
        ));
        let there_and_back = r.inverse().then(&r);
        assert!(close(
            there_and_back.apply([3.0, 1.0, -1.0]),
            [3.0, 1.0, -1.0],
            1e-12
        ));
    }

    #[test]
    fn a_nose_down_body_puts_the_lidars_road_back_on_the_ground() {
        // The lidar 1.6 m up at x 1.0; the body pitched 2 degrees nose down about a pivot
        // at x 0.78, z 0.3 (REP-103: + pitch is nose down).
        let rest = Rigid::from_xyz_rpy([1.0, 0.0, 1.6], [0.0; 3]);
        let pitch = 2f64.to_radians();
        let pivot = [0.78, 0.0, 0.3];
        let turn = Rigid::from_xyz_rpy([0.0; 3], [0.0, pitch, 0.0]);
        let turned = turn.apply(pivot);
        let body = Rigid {
            translation: std::array::from_fn(|i| pivot[i] - turned[i]),
            ..turn
        };
        // A road point 15 m ahead as the tilted lidar sees it (the real lidar is at
        // body ∘ rest): rest⁻¹ body⁻¹ of the road point.
        let road = [16.0, 0.0, 0.0];
        let seen = rest.inverse().apply(body.inverse().apply(road));
        // Read with the fixed mount: off the ground by about 15 m × 2°.
        let flat = rest.apply(seen);
        assert!(flat[2] > 0.4, "the fixed mount lifts it: {flat:?}");
        // With the level body's frames: back on the ground.
        let level = rest.mount(&body, &Rigid::identity()).apply(seen);
        assert!(close(level, road, 1e-9), "{level:?}");
    }

    #[test]
    fn leans_interpolate_hold_and_forget() {
        let mut leans = Leans::new();
        assert!(leans.at(1.0).is_none());
        let a = lean_of(&Rigid::from_xyz_rpy([0.0, 0.0, 0.0], [0.0, 0.02, 0.0]));
        let b = lean_of(&Rigid::from_xyz_rpy([0.0, 0.0, 0.01], [0.0, 0.04, 0.0]));
        leans.push(1.0, a);
        leans.push(1.02, b);
        let mid = Rigid::from_lean(&leans.at(1.01).expect("a frame"));
        assert!((mid.rpy()[1] - 0.03).abs() < 1e-6);
        assert!((mid.translation[2] - 0.005).abs() < 1e-12);
        assert_eq!(leans.at(0.5), Some(a), "before them all: the oldest");
        assert_eq!(leans.at(1.3), Some(b), "past them: the newest held");
        assert!(leans.at(1.6).is_none(), "level_body stopped: none");
        leans.push(0.2, a);
        assert_eq!(leans.at(0.2), Some(a), "time went back: started again");
        for i in 0..200 {
            leans.push(0.2 + f64::from(i) * 0.01, a);
        }
        assert!(leans.kept.len() <= 102, "1 s kept: {}", leans.kept.len());
    }

    #[test]
    fn the_motion_reads_the_car_in_its_own_frame() {
        // Heading north (yaw 90°) at 2 m/s, turning 0.5 rad/s.
        let a = [10.0, 5.0, std::f64::consts::FRAC_PI_2];
        let b = [10.0, 5.2, std::f64::consts::FRAC_PI_2 + 0.05];
        let m = Motion::between(a, b, 0.1);
        assert!((m.vx - 2.0).abs() < 1e-9 && m.vy.abs() < 1e-9);
        assert!((m.yaw_rate - 0.5).abs() < 1e-9);
    }

    #[test]
    fn a_wall_seen_while_driving_and_turning_comes_out_straight() {
        // A wall across the road at x = 10 m in base_link at the stamp; the car drives 3 m/s
        // and turns 0.6 rad/s; each point of the sweep is taken at its own time, from the
        // lidar (1 m up at x 1) where the car was then.
        let mount = Rigid::from_xyz_rpy([1.0, 0.0, 1.0], [0.0, 0.0, 0.0]);
        let motion = Motion {
            vx: 3.0,
            vy: 0.0,
            yaw_rate: 0.6,
        };
        let wall: Vec<Vec3> = (0..21)
            .map(|i| [10.0, -5.0 + f64::from(i) * 0.5, 0.5])
            .collect();
        let offsets: Vec<f64> = (0..21).map(|i| -0.05 + f64::from(i) * 0.005).collect();
        let mut seen: Vec<voxels::Point> = wall
            .iter()
            .zip(&offsets)
            .map(|(p, &dt)| {
                let from = motion.at(dt).then(&mount).inverse().apply(*p);
                voxels::Point::new(from[0], from[1], from[2])
            })
            .collect();
        let crooked = seen
            .iter()
            .map(|p| (mount.apply([p.x, p.y, p.z])[0] - 10.0).abs())
            .fold(0.0, f64::max);
        assert!(crooked > 0.1, "as it is, the wall bends: {crooked}");
        deskew(&mut seen, &offsets, &mount, &motion);
        for (p, w) in seen.iter().zip(&wall) {
            assert!(close(mount.apply([p.x, p.y, p.z]), *w, 1e-9));
        }
    }
}
