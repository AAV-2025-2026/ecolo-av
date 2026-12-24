//! The ghost's maths, no ROS: where a pretend obstacle stands, and the scan navigation
//! sees of it, and the `ghost` command's words ([`command`]). Ported from the Python
//! `aav_ghost_py`'s `ghost.py` (removed 22 Dec; tag `save/ghost-obstacle-py-2026-12-22`).
//!
//! The ghost is an upright cylinder standing on the road: a person is about 0.5 m wide
//! and 1.7 m tall, a post narrower. It stays put in a fixed frame (map) once placed; the
//! scan is what a perfect 2D lidar at `base_link` would see of it, `inf` in every other
//! direction, so the layer that reads it clears itself when the ghost goes.
//!
//! ```text
//!        map                       base_link (x forward, y left)
//!   car ●──────▶ heading            beam i ─────────▶ ( ghost )  range = near side
//!       |front|  ahead  |w/2|       every other beam: inf
//! ```

use std::f64::consts::PI;
use std::fmt;

pub mod command;

/// The car's `base_link` in the fixed frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, left of x.
    pub yaw: f64,
}

/// A pretend obstacle: its centre in the fixed frame, its width and height.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ghost {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m: a person 0.5.
    pub width: f64,
    /// m: a person 1.7.
    pub height: f64,
}

/// The ghost's scan: all the way round `base_link`, as `lidar_scan`'s (`aav_lidar`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScanShape {
    /// rad.
    pub angle_min: f64,
    /// rad between beams.
    pub angle_increment: f64,
    /// Beams.
    pub count: usize,
    /// m from `base_link`.
    pub range_min: f64,
    /// m: a ghost further away is not in the scan.
    pub range_max: f64,
}

impl Default for ScanShape {
    fn default() -> Self {
        ScanShape {
            angle_min: -PI,
            angle_increment: 0.5_f64.to_radians(),
            count: 720,
            range_min: 0.2,
            range_max: 30.0,
        }
    }
}

impl ScanShape {
    /// rad: the last beam's angle.
    #[must_use]
    pub fn angle_max(&self) -> f64 {
        self.angle_min + (self.count.saturating_sub(1)) as f64 * self.angle_increment
    }
}

/// (x, y) of a ghost's centre `ahead` m in front of the car's front bumper, on the car's
/// heading. `front` is `base_link` to the front bumper (m); the ghost's near edge is
/// `ahead` m from the bumper.
#[must_use]
pub fn ahead_of(pose: Pose, front: f64, ahead: f64, width: f64) -> (f64, f64) {
    let d = front + ahead + width / 2.0;
    (pose.x + d * pose.yaw.cos(), pose.y + d * pose.yaw.sin())
}

/// The fixed-frame point (x, y) in `base_link`'s frame, the car at `pose`.
#[must_use]
pub fn to_base(x: f64, y: f64, pose: Pose) -> (f64, f64) {
    let (dx, dy) = (x - pose.x, y - pose.y);
    let (s, c) = pose.yaw.sin_cos();
    (c * dx + s * dy, -s * dx + c * dy)
}

/// The scan of the ghost, in m: its near side, `inf` in every other direction.
///
/// Each beam from `base_link` meets the ghost's circle (radius width / 2) at its nearest
/// crossing. With `base_link` inside the ghost, every beam reads `range_min`: something
/// is touching the car all round.
#[must_use]
pub fn ranges(ghost: &Ghost, pose: Pose, shape: &ScanShape) -> Vec<f64> {
    let (cx, cy) = to_base(ghost.x, ghost.y, pose);
    let r = ghost.width / 2.0;
    if cx.hypot(cy) - r > shape.range_max {
        return vec![f64::INFINITY; shape.count];
    }
    if cx * cx + cy * cy <= r * r {
        return vec![shape.range_min; shape.count];
    }
    (0..shape.count)
        .map(|i| {
            let angle = shape.angle_min + shape.angle_increment * i as f64;
            let (uy, ux) = angle.sin_cos();
            // |t u - c|^2 = r^2: t^2 - 2 t (u.c) + |c|^2 - r^2 = 0
            let b = ux * cx + uy * cy;
            let disc = b * b - (cx * cx + cy * cy - r * r);
            if disc < 0.0 {
                return f64::INFINITY;
            }
            let near = b - disc.sqrt();
            if near <= 0.0 {
                return f64::INFINITY;
            }
            let range = near.max(shape.range_min);
            if range > shape.range_max {
                f64::INFINITY
            } else {
                range
            }
        })
        .collect()
}

/// What the parameters ask for (`config/ghost_obstacle.yaml` in `aav_ghost`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// false: no ghost.
    pub enabled: bool,
    /// m. 0 or more: the near edge this far past the front bumper, where the car is when
    /// placed. Negative: at `x`, `y`.
    pub ahead: f64,
    /// m in the fixed frame, when `ahead` is negative.
    pub x: f64,
    /// m in the fixed frame, when `ahead` is negative.
    pub y: f64,
    /// m.
    pub width: f64,
    /// m.
    pub height: f64,
}

/// What a tick changed, for the log.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Change {
    /// The ghost was put here; `ahead` is set when it was placed past the bumper.
    Placed {
        /// Where it stands.
        ghost: Ghost,
        /// m past the bumper, or `None` for a ghost at x, y.
        ahead: Option<f64>,
    },
    /// The ghost was taken away.
    Gone,
}

impl fmt::Display for Change {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Change::Placed { ghost, ahead } => {
                write!(
                    f,
                    "ghost: {:.2} m wide, {:.2} m tall, at x {:.2}, y {:.2}",
                    ghost.width, ghost.height, ghost.x, ghost.y
                )?;
                if let Some(ahead) = ahead {
                    write!(f, " ({ahead:.1} m ahead of the bumper)")?;
                }
                Ok(())
            }
            Change::Gone => f.write_str("ghost: gone"),
        }
    }
}

/// The ghost over time: placed once asked (and once the car's pose is known, for a ghost
/// ahead of it), then standing still in the fixed frame; a new size keeps it where it
/// stands.
#[derive(Debug, Clone, PartialEq)]
pub struct Placer {
    ghost: Option<Ghost>,
    placing: bool,
    /// m: `base_link` to the front bumper.
    front: f64,
}

impl Placer {
    /// No ghost yet; the first tick places one if the settings ask for it.
    #[must_use]
    pub fn new(front: f64) -> Self {
        Placer {
            ghost: None,
            placing: true,
            front,
        }
    }

    /// Place the ghost again at the next tick: `enabled`, `ahead`, `x`, `y` or `frame`
    /// was set.
    pub fn place_again(&mut self) {
        self.placing = true;
    }

    /// The ghost now, if there is one.
    #[must_use]
    pub fn ghost(&self) -> Option<&Ghost> {
        self.ghost.as_ref()
    }

    /// One tick: `pose` is the car in the fixed frame, `None` while TF can't say.
    pub fn tick(&mut self, s: &Settings, pose: Option<Pose>) -> Option<Change> {
        if !s.enabled {
            self.placing = false;
            return self.ghost.take().map(|_| Change::Gone);
        }
        if self.placing {
            let placed = if s.ahead >= 0.0 {
                pose.map(|p| {
                    let (x, y) = ahead_of(p, self.front, s.ahead, s.width);
                    (x, y, Some(s.ahead))
                })
            } else {
                Some((s.x, s.y, None))
            };
            let (x, y, ahead) = placed?;
            let ghost = Ghost {
                x,
                y,
                width: s.width,
                height: s.height,
            };
            self.ghost = Some(ghost);
            self.placing = false;
            return Some(Change::Placed { ghost, ahead });
        }
        if let Some(g) = self.ghost.as_mut() {
            g.width = s.width;
            g.height = s.height;
        }
        None
    }
}

/// A `vehicle.yaml` that can't give the bumper's distance.
#[derive(Debug)]
pub enum VehicleError {
    /// Not YAML.
    Yaml(String),
    /// `vehicle.body.<key>` is missing or not a number.
    Missing(&'static str),
}

impl fmt::Display for VehicleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            VehicleError::Yaml(e) => write!(f, "not YAML: {e}"),
            VehicleError::Missing(key) => write!(f, "vehicle.body.{key} is not a number"),
        }
    }
}

impl std::error::Error for VehicleError {}

/// m: `base_link` to the front bumper, `body.length - body.rear_overhang`, from the text
/// of a `vehicle.yaml`.
///
/// # Errors
///
/// [`VehicleError`] when the text isn't YAML or either number is missing.
pub fn front_from_vehicle_yaml(text: &str) -> Result<f64, VehicleError> {
    let yaml: serde_json::Value =
        serde_saphyr::from_str(text).map_err(|e| VehicleError::Yaml(e.to_string()))?;
    let body = &yaml["vehicle"]["body"];
    let number = |key: &'static str| body[key].as_f64().ok_or(VehicleError::Missing(key));
    Ok(number("length")? - number("rear_overhang")?)
}

/// rad: the heading of a unit quaternion (x, y, z, w).
#[must_use]
pub fn yaw_of(q: [f64; 4]) -> f64 {
    let [x, y, z, w] = q;
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRONT: f64 = 2.2; // m, base_link to the front bumper

    fn shape() -> ScanShape {
        ScanShape::default()
    }

    fn beam(angle: f64) -> usize {
        let s = shape();
        ((angle - s.angle_min) / s.angle_increment).round() as usize
    }

    fn at(x: f64, y: f64, yaw: f64) -> Pose {
        Pose { x, y, yaw }
    }

    fn person(x: f64, y: f64) -> Ghost {
        Ghost {
            x,
            y,
            width: 0.5,
            height: 1.7,
        }
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn ahead_is_from_the_bumper_to_the_near_edge_on_the_cars_heading() {
        let (x, y) = ahead_of(at(1.0, 2.0, 0.0), FRONT, 10.0, 0.5);
        assert!(close(x, 1.0 + 2.2 + 10.0 + 0.25) && close(y, 2.0));
        let (x, y) = ahead_of(at(0.0, 0.0, PI / 2.0), FRONT, 5.0, 0.5); // facing left
        assert!(close(x, 0.0) && close(y, 7.45));
    }

    #[test]
    fn to_base_is_forward_and_left() {
        let pose = at(10.0, 5.0, PI / 2.0); // facing +y
        let (x, y) = to_base(10.0, 8.0, pose);
        assert!(close(x, 3.0) && close(y, 0.0)); // 3 m ahead
        let (x, y) = to_base(9.0, 5.0, pose);
        assert!(close(x, 0.0) && close(y, 1.0)); // 1 m to the left
    }

    #[test]
    fn the_scan_sees_the_ghosts_near_side_only_where_it_is() {
        let s = shape();
        let r = ranges(&person(10.0, 0.0), at(0.0, 0.0, 0.0), &s);
        assert_eq!(r.len(), 720);
        assert!(close(r[beam(0.0)], 9.75)); // its near edge
        let hit: Vec<usize> = (0..r.len()).filter(|&i| r[i].is_finite()).collect();
        // 0.5 m wide at 10 m: about 2.9 degrees, so 5 or 6 beams of 0.5 degrees
        assert!((5..=7).contains(&hit.len()), "{}", hit.len());
        assert!(hit
            .iter()
            .all(|&i| (s.angle_min + i as f64 * s.angle_increment).abs() < 2_f64.to_radians()));
    }

    #[test]
    fn close_up_enough_beams_for_the_stop_zone() {
        // The stop zone needs 3 points: a person 1 m past the bumper gives many.
        let r = ranges(&person(FRONT + 1.25, 0.0), at(0.0, 0.0, 0.0), &shape());
        assert!(r.iter().filter(|v| v.is_finite()).count() >= 10);
    }

    #[test]
    fn the_ghost_stays_put_as_the_car_drives_and_turns() {
        let g = person(10.0, 0.0);
        let r = ranges(&g, at(5.0, 0.0, 0.0), &shape());
        assert!(close(r[beam(0.0)], 4.75));
        let r = ranges(&g, at(10.0, -5.0, 0.0), &shape()); // now 5 m to the left
        assert!(close(r[beam(PI / 2.0)], 4.75));
        assert!(r[beam(0.0)].is_infinite());
    }

    #[test]
    fn behind_the_car_and_far_away() {
        let r = ranges(&person(-6.0, 0.0), at(0.0, 0.0, 0.0), &shape());
        assert!(r[0].is_finite() || r[r.len() - 1].is_finite()); // straight behind wraps
        let far = ranges(&person(40.0, 0.0), at(0.0, 0.0, 0.0), &shape());
        assert!(far.iter().all(|v| v.is_infinite()));
    }

    #[test]
    fn inside_the_ghost_every_beam_is_blocked() {
        let g = Ghost {
            width: 1.0,
            ..person(0.1, 0.0)
        };
        let s = shape();
        assert!(ranges(&g, at(0.0, 0.0, 0.0), &s)
            .iter()
            .all(|&v| v == s.range_min));
    }

    #[test]
    fn the_last_beam_is_just_short_of_all_the_way_round() {
        assert!(close(shape().angle_max(), PI - 0.5_f64.to_radians()));
    }

    fn settings() -> Settings {
        Settings {
            enabled: true,
            ahead: 10.0,
            x: 0.0,
            y: 0.0,
            width: 0.5,
            height: 1.7,
        }
    }

    #[test]
    fn a_ghost_ahead_waits_for_the_cars_pose_then_stays_put() {
        let mut p = Placer::new(FRONT);
        assert_eq!(p.tick(&settings(), None), None);
        assert!(p.ghost().is_none());
        let placed = p.tick(&settings(), Some(at(1.0, 0.0, 0.0)));
        let Some(Change::Placed { ghost, ahead }) = placed else {
            panic!("{placed:?}");
        };
        assert!(close(ghost.x, 1.0 + 2.2 + 10.0 + 0.25));
        assert_eq!(ahead, Some(10.0));
        // The car drives on: the ghost stands where it was put.
        assert_eq!(p.tick(&settings(), Some(at(5.0, 0.0, 0.0))), None);
        assert_eq!(p.ghost(), Some(&ghost));
    }

    #[test]
    fn at_x_y_needs_no_pose_and_a_new_size_keeps_its_place() {
        let mut p = Placer::new(FRONT);
        let s = Settings {
            ahead: -1.0,
            x: 20.0,
            y: -1.5,
            ..settings()
        };
        assert!(matches!(
            p.tick(&s, None),
            Some(Change::Placed { ahead: None, .. })
        ));
        let post = Settings {
            width: 0.3,
            height: 1.2,
            ..s
        };
        assert_eq!(p.tick(&post, None), None);
        let g = p.ghost().copied();
        assert_eq!(
            g,
            Some(Ghost {
                x: 20.0,
                y: -1.5,
                width: 0.3,
                height: 1.2
            })
        );
    }

    #[test]
    fn off_takes_it_away_once_and_on_places_it_again_where_the_car_is_now() {
        let mut p = Placer::new(FRONT);
        p.tick(&settings(), Some(at(0.0, 0.0, 0.0)));
        let off = Settings {
            enabled: false,
            ..settings()
        };
        assert_eq!(p.tick(&off, None), Some(Change::Gone));
        assert_eq!(p.tick(&off, None), None);
        p.place_again();
        let again = p.tick(&settings(), Some(at(30.0, 0.0, 0.0)));
        assert!(
            matches!(again, Some(Change::Placed { ghost, .. }) if close(ghost.x, 30.0 + 12.45))
        );
    }

    #[test]
    fn off_at_start_places_nothing_until_asked() {
        let mut p = Placer::new(FRONT);
        let off = Settings {
            enabled: false,
            ..settings()
        };
        assert_eq!(p.tick(&off, Some(at(0.0, 0.0, 0.0))), None);
        // enabled set true without a placing call: nothing (as the Python: placing is
        // only set by a parameter change, which the node turns into place_again).
        assert_eq!(p.tick(&settings(), Some(at(0.0, 0.0, 0.0))), None);
        assert!(p.ghost().is_none());
    }

    #[test]
    fn the_messages_say_what_happened() {
        let placed = Change::Placed {
            ghost: person(13.45, 0.0),
            ahead: Some(10.0),
        };
        assert_eq!(
            placed.to_string(),
            "ghost: 0.50 m wide, 1.70 m tall, at x 13.45, y 0.00 (10.0 m ahead of the bumper)"
        );
        assert_eq!(Change::Gone.to_string(), "ghost: gone");
    }

    #[test]
    fn the_bumper_from_vehicle_yaml() {
        let text = "vehicle:\n  body:\n    length: 2.121\n    rear_overhang: 0.40\n";
        let front = front_from_vehicle_yaml(text).expect("a body");
        assert!(close(front, 1.721));
        assert!(matches!(
            front_from_vehicle_yaml("vehicle:\n  body:\n    length: 2.0\n"),
            Err(VehicleError::Missing("rear_overhang"))
        ));
    }

    #[test]
    fn the_heading_of_a_quaternion() {
        let yaw: f64 = 0.7;
        assert!(close(
            yaw_of([0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()]),
            yaw
        ));
    }
}
