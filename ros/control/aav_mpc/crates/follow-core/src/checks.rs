//! Nav2's goal and progress checks, for a path follower.
//!
//! | Check | Nav2's plugin | Rule |
//! |---|---|---|
//! | [`GoalCheck`] | `SimpleGoalChecker` (stateful) | within xy_goal_tolerance of the end, then the heading |
//! | [`ProgressCheck`] | `PoseProgressChecker` | moved or turned enough in time, else stuck |

use crate::pose::{wrap, Pose};

/// Nav2's SimpleGoalChecker, stateful: once within xy, only the heading is left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GoalCheck {
    /// m.
    pub xy: f64,
    /// rad.
    pub yaw: f64,
    reached_xy: bool,
}

impl GoalCheck {
    /// A check with these tolerances.
    #[must_use]
    pub fn new(xy: f64, yaw: f64) -> Self {
        Self {
            xy,
            yaw,
            reached_xy: false,
        }
    }

    /// Start again (a new goal).
    pub fn reset(&mut self) {
        self.reached_xy = false;
    }

    /// True once `pose` is at `goal`.
    pub fn done(&mut self, pose: &Pose, goal: &Pose) -> bool {
        if !self.reached_xy {
            if pose.distance(goal) > self.xy {
                return false;
            }
            self.reached_xy = true;
        }
        wrap(goal.yaw - pose.yaw).abs() <= self.yaw
    }
}

/// Nav2's PoseProgressChecker: moved `radius` m or turned `angle` rad within `time` s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProgressCheck {
    /// m.
    pub radius: f64,
    /// rad.
    pub angle: f64,
    /// s.
    pub time: f64,
    base: Option<(Pose, f64)>,
}

impl ProgressCheck {
    /// A check with these limits.
    #[must_use]
    pub fn new(radius: f64, angle: f64, time: f64) -> Self {
        Self {
            radius,
            angle,
            time,
            base: None,
        }
    }

    /// Start again.
    pub fn reset(&mut self) {
        self.base = None;
    }

    /// True once the car has neither moved nor turned enough for `time` s.
    pub fn stuck(&mut self, pose: &Pose, now: f64) -> bool {
        let Some((base, since)) = self.base else {
            self.base = Some((*pose, now));
            return false;
        };
        if pose.distance(&base) >= self.radius || wrap(pose.yaw - base.yaw).abs() >= self.angle {
            self.base = Some((*pose, now));
            return false;
        }
        now - since > self.time
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goal_check_is_stateful() {
        let mut g = GoalCheck::new(1.0, 0.5);
        let goal = Pose::new(10.0, 0.0, 0.0);
        assert!(!g.done(&Pose::new(8.0, 0.0, 0.0), &goal));
        assert!(
            !g.done(&Pose::new(9.5, 0.0, 1.0), &goal),
            "there, heading off"
        );
        // Drifted past the circle, heading now right: still done (stateful).
        assert!(g.done(&Pose::new(11.5, 0.0, 0.1), &goal));
        g.reset();
        assert!(!g.done(&Pose::new(11.5, 0.0, 0.1), &goal));
    }

    #[test]
    fn progress_check_times_out_unless_moving_or_turning() {
        let mut p = ProgressCheck::new(0.5, 0.5, 10.0);
        assert!(!p.stuck(&Pose::default(), 0.0));
        assert!(!p.stuck(&Pose::new(0.2, 0.0, 0.0), 9.0));
        assert!(p.stuck(&Pose::new(0.3, 0.0, 0.0), 10.5));
        p.reset();
        assert!(!p.stuck(&Pose::default(), 20.0));
        assert!(!p.stuck(&Pose::new(0.0, 0.0, 0.6), 29.0), "a turn counts");
        assert!(!p.stuck(&Pose::new(0.0, 0.0, 0.6), 38.0));
    }
}
