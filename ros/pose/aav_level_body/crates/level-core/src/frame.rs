//! The two leaf frames the level body publishes (the design's D10), and their history
//! (D12): `base_link → body` (the body's sway about its pivots) and `body → body_lidar`
//! (the lidar's mast swinging about its foot).
//!
//! A reader keeps a second of frames and asks for the one at its reading's own stamp:
//! [`History::at`] interpolates between the two round it, and holds the newest past it.

use std::collections::VecDeque;

use car_model::springs::Pivots;
pub use car_model::springs::Rigid;

/// x, y, z.
pub type Vec3 = [f64; 3];
/// Row by row.
pub type Mat3 = [[f64; 3]; 3];

/// The rotation of roll, pitch, yaw (rad) as URDF and REP-103 mean them: Rz Ry Rx.
#[must_use]
pub fn rpy(roll: f64, pitch: f64, yaw: f64) -> Mat3 {
    let [(sr, cr), (sp, cp), (sy, cy)] = [roll, pitch, yaw].map(f64::sin_cos);
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

/// m v.
#[must_use]
pub fn turn(m: &Mat3, v: Vec3) -> Vec3 {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

/// a b.
#[must_use]
pub fn mul(a: &Mat3, b: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

/// A rotation as a quaternion (x, y, z, w).
#[must_use]
pub fn quaternion(m: &Mat3) -> [f64; 4] {
    let trace = m[0][0] + m[1][1] + m[2][2];
    if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
            0.25 * s,
        ]
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.0;
        [
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[2][1] - m[1][2]) / s,
        ]
    } else if m[1][1] > m[2][2] {
        let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.0;
        [
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
            (m[0][2] - m[2][0]) / s,
        ]
    } else {
        let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.0;
        [
            (m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s,
            0.25 * s,
            (m[1][0] - m[0][1]) / s,
        ]
    }
}

/// A rotation from a quaternion (x, y, z, w), normalised.
#[must_use]
pub fn from_quaternion(q: [f64; 4]) -> Mat3 {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if n <= 0.0 || !n.is_finite() {
        return rpy(0.0, 0.0, 0.0);
    }
    let [x, y, z, w] = q.map(|v| v / n);
    [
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
    ]
}

/// A turn of `roll`, `pitch` about `pivot`: the same turn about the origin plus a shift.
#[must_use]
pub fn tilt_about(pivot: Vec3, roll: f64, pitch: f64) -> Rigid {
    let rotation = rpy(roll, pitch, 0.0);
    let turned = turn(&rotation, pivot);
    Rigid {
        rotation,
        translation: std::array::from_fn(|i| pivot[i] - turned[i]),
    }
}

/// a then b: `p → a (b p)`.
#[must_use]
pub fn then(a: &Rigid, b: &Rigid) -> Rigid {
    let t = turn(&a.rotation, b.translation);
    Rigid {
        rotation: mul(&a.rotation, &b.rotation),
        translation: std::array::from_fn(|i| t[i] + a.translation[i]),
    }
}

/// The identity.
#[must_use]
pub fn identity() -> Rigid {
    Rigid {
        rotation: rpy(0.0, 0.0, 0.0),
        translation: [0.0; 3],
    }
}

/// The sway: roll and pitch (rad), heave (m).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Sway {
    /// rad, + left side up.
    pub roll: f64,
    /// rad, + nose down.
    pub pitch: f64,
    /// m, + up.
    pub heave: f64,
}

impl Sway {
    fn lerp(&self, other: &Sway, k: f64) -> Sway {
        Sway {
            roll: self.roll + (other.roll - self.roll) * k,
            pitch: self.pitch + (other.pitch - self.pitch) * k,
            heave: self.heave + (other.heave - self.heave) * k,
        }
    }

    /// Scaled by `k` (easing to level).
    #[must_use]
    pub fn scaled(&self, k: f64) -> Sway {
        Sway::default().lerp(self, k)
    }
}

/// The two frames at one stamp.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Frame {
    /// s: what the IMU felt, its lag taken off.
    pub stamp: f64,
    /// `base_link → body`: the body's sway about its pivots.
    pub body: Sway,
    /// `body → body_lidar`: the lidar's mast's swing about its foot (heave 0).
    pub mast: Sway,
}

impl Frame {
    /// `base_link → body` as a rigid motion: the sway about the pivots.
    #[must_use]
    pub fn body_transform(&self, pivots: &Pivots) -> Rigid {
        pivots.transform(self.body.roll, self.body.pitch, self.body.heave)
    }

    /// `body → body_lidar`: the mast's swing about its foot, `length` m under the lidar at
    /// `lidar` (m, `base_link` at rest). None for a rigid mast: the identity.
    #[must_use]
    pub fn mast_transform(&self, lidar: Vec3, length: Option<f64>) -> Rigid {
        match length {
            Some(l) if l > 0.0 => tilt_about(
                [lidar[0], lidar[1], lidar[2] - l],
                self.mast.roll,
                self.mast.pitch,
            ),
            _ => identity(),
        }
    }

    /// Between `self` and `later`, at `stamp`.
    #[must_use]
    pub fn lerp(&self, later: &Frame, stamp: f64) -> Frame {
        let span = later.stamp - self.stamp;
        let k = if span > 0.0 {
            ((stamp - self.stamp) / span).clamp(0.0, 1.0)
        } else {
            1.0
        };
        Frame {
            stamp,
            body: self.body.lerp(&later.body, k),
            mast: self.mast.lerp(&later.mast, k),
        }
    }
}

/// The last `keep` seconds of frames, oldest first.
#[derive(Debug, Clone, PartialEq)]
pub struct History {
    frames: VecDeque<Frame>,
    keep: f64,
}

impl History {
    /// Keeping `keep` s.
    #[must_use]
    pub fn new(keep: f64) -> Self {
        History {
            frames: VecDeque::new(),
            keep,
        }
    }

    /// A new frame. One older than the newest is dropped (frames come in order).
    pub fn push(&mut self, frame: Frame) {
        if self.frames.back().is_some_and(|b| frame.stamp < b.stamp) {
            return;
        }
        self.frames.push_back(frame);
        while self
            .frames
            .front()
            .is_some_and(|f| f.stamp < frame.stamp - self.keep)
        {
            self.frames.pop_front();
        }
    }

    /// The newest.
    #[must_use]
    pub fn newest(&self) -> Option<&Frame> {
        self.frames.back()
    }

    /// The frame at `stamp`: between the two round it; the oldest before them all; the
    /// newest past it (held). None while empty.
    #[must_use]
    pub fn at(&self, stamp: f64) -> Option<Frame> {
        let first = self.frames.front()?;
        if stamp <= first.stamp {
            return Some(Frame { stamp, ..*first });
        }
        let i = self.frames.partition_point(|f| f.stamp <= stamp);
        match self.frames.get(i) {
            Some(after) => Some(self.frames[i - 1].lerp(after, stamp)),
            None => self.frames.back().map(|f| Frame { stamp, ..*f }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9)
    }

    #[test]
    fn quaternions_go_and_come_back() {
        for (r, p, y) in [
            (0.0, 0.0, 0.0),
            (0.1, -0.2, 0.3),
            (3.0, 0.1, -2.9),
            (0.0, 1.5, 0.0),
        ] {
            let m = rpy(r, p, y);
            let back = from_quaternion(quaternion(&m));
            for i in 0..3 {
                assert!(close(m[i], back[i]), "{r} {p} {y}");
            }
        }
    }

    #[test]
    fn the_same_turn_as_car_models() {
        let pv = Pivots {
            pitch_x: 0.78,
            pitch_z: 0.3,
            roll_z: 0.25,
        };
        let frame = Frame {
            stamp: 0.0,
            body: Sway {
                roll: 0.02,
                pitch: 0.03,
                heave: 0.0,
            },
            mast: Sway::default(),
        };
        // Roll about the roll axis then pitch about the pitch centre, by hand.
        let by_hand = then(
            &tilt_about([0.78, 0.0, 0.3], 0.0, 0.03),
            &tilt_about([0.0, 0.0, 0.25], 0.02, 0.0),
        );
        let t = frame.body_transform(&pv);
        let p = [0.49, 0.1, 1.52];
        assert!(close(t.apply(p), by_hand.apply(p)));
    }

    #[test]
    fn a_mast_swings_about_its_foot() {
        let f = Frame {
            mast: Sway {
                pitch: 0.01,
                ..Sway::default()
            },
            ..Frame::default()
        };
        let t = f.mast_transform([0.49, 0.0, 1.52], Some(0.3));
        // The foot stays; the lidar goes forward (nose down: the top leans ahead).
        assert!(close(t.apply([0.49, 0.0, 1.22]), [0.49, 0.0, 1.22]));
        assert!(t.apply([0.49, 0.0, 1.52])[0] > 0.49);
        assert!(close(
            f.mast_transform([0.0; 3], None).apply([1.0, 2.0, 3.0]),
            [1.0, 2.0, 3.0]
        ));
    }

    #[test]
    fn the_history_answers_at_a_readings_own_stamp() {
        let mut h = History::new(1.0);
        assert!(h.at(0.0).is_none());
        for i in 0..100 {
            let t = f64::from(i) * 0.02;
            h.push(Frame {
                stamp: t,
                body: Sway {
                    pitch: t,
                    ..Sway::default()
                },
                ..Frame::default()
            });
        }
        // Between two frames: interpolated.
        let f = h.at(1.5).unwrap();
        assert!((f.body.pitch - 1.5).abs() < 1e-9);
        // Past the newest: held.
        assert!((h.at(5.0).unwrap().body.pitch - 1.98).abs() < 1e-9);
        // Only a second kept: older asks get the oldest.
        assert!(h.at(0.1).unwrap().body.pitch > 0.9);
        // An out-of-order frame is dropped.
        h.push(Frame::default());
        assert!((h.newest().unwrap().stamp - 1.98).abs() < 1e-9);
    }
}
