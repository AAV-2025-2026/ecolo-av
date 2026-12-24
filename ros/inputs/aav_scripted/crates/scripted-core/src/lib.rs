//! The scripted drive, with no ROS: speed up, hold, slow down (`speed_profile.py`'s twin,
//! case for case), the goal's checks, why a running goal ends, and a takeover.
//!
//! ```
//! use scripted_core::{Phase, SpeedProfile};
//!
//! let mut p = SpeedProfile::new(1.0, 0.5, 1.0, 2.0, 0.0).unwrap();
//! let mut distance = 0.0;
//! while p.phase() != Phase::Stopped {
//!     distance += p.step(0.02, distance).abs() * 0.02;
//! }
//! assert!((distance - 3.5).abs() < 0.05); // 1 m up, 2 m held, 0.5 m down
//! ```
#![warn(missing_docs, clippy::must_use_candidate)]

use std::fmt;

/// Where a profile is (ScriptedDrive's feedback `phase`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Speeding up to the target.
    Accelerate,
    /// At the target, for the hold time or distance.
    Hold,
    /// Slowing down to 0.
    Decelerate,
    /// Stopped.
    Stopped,
}

impl Phase {
    /// The feedback's number (`PHASE_ACCELERATE` = 0 ...).
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Phase::Accelerate => 0,
            Phase::Hold => 1,
            Phase::Decelerate => 2,
            Phase::Stopped => 3,
        }
    }
}

/// Why a goal can't run, checked before it is accepted: the Python's words.
#[must_use]
pub fn goal_problem(
    target_speed: f64,
    acceleration: f64,
    deceleration: f64,
    hold_time: f64,
    hold_distance: f64,
    max_speed: f64,
) -> Option<String> {
    let numbers = [
        target_speed,
        acceleration,
        deceleration,
        hold_time,
        hold_distance,
    ];
    if !numbers.iter().all(|n| n.is_finite()) {
        return Some("every number in the goal must be finite".into());
    }
    if target_speed.abs() > max_speed {
        return Some(format!("|target_speed| above max_speed {max_speed:?}"));
    }
    if acceleration <= 0.0 || deceleration <= 0.0 {
        return Some("acceleration and deceleration must be positive".into());
    }
    if hold_distance < 0.0 {
        return Some("hold_distance must not be negative".into());
    }
    if hold_distance == 0.0 && hold_time < 0.0 {
        return Some("hold_time must not be negative".into());
    }
    None
}

/// Why a running goal ends now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopReason {
    /// The e-stop is on: stop at once.
    Estop,
    /// twist_mux passes someone else's command: stop at once.
    TakenOver,
    /// A hold_distance goal lost its odometry: slow down and stop.
    OdometryStopped,
    /// The goal ran past twice its ideal time (the audit's 9 gate 5): slow down and stop.
    TooLong,
    /// Asked to move, but the odometry shows no movement (frozen wheel sensors, the car
    /// held): slow down and stop.
    NotMoving,
}

impl fmt::Display for StopReason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            StopReason::Estop => "e-stop",
            StopReason::TakenOver => "someone else is driving",
            StopReason::OdometryStopped => "odometry stopped arriving",
            StopReason::TooLong => "it took more than twice its time",
            StopReason::NotMoving => "the odometry shows no movement",
        })
    }
}

/// Why a running goal must end now, or None.
#[must_use]
pub fn stop_reason(
    estop: bool,
    taken_over: bool,
    needs_odom: bool,
    odom_fresh: bool,
) -> Option<StopReason> {
    if estop {
        Some(StopReason::Estop)
    } else if taken_over {
        Some(StopReason::TakenOver)
    } else if needs_odom && !odom_fresh {
        Some(StopReason::OdometryStopped)
    } else {
        None
    }
}

/// Whether twist_mux's output (`theirs`: speed, turn rate) is none of our recent commands:
/// someone higher (the joystick, the keyboard) is driving (`aav_actuator_tests` safety.py).
pub fn taken_over(ours: impl IntoIterator<Item = (f64, f64)>, theirs: (f64, f64)) -> bool {
    const TOLERANCE: f64 = 1e-3;
    !ours
        .into_iter()
        .any(|(v, w)| (v - theirs.0).abs() <= TOLERANCE && (w - theirs.1).abs() <= TOLERANCE)
}

/// A goal's time limit: twice its ideal time, and [`TIME_MARGIN`] for the car's lag.
pub const TIME_MARGIN: f64 = 3.0;

/// The commanded speed (m/s) from which a goal must see the car move.
pub const MOVING_SPEED: f64 = 0.3;

/// How long (s) a goal may command [`MOVING_SPEED`] or more while travelling under
/// [`MOVING_DISTANCE`] m.
pub const MOVING_WITHIN: f64 = 3.0;

/// The distance (m) that counts as moving.
pub const MOVING_DISTANCE: f64 = 0.1;

/// Does the odometry move while a goal asks to (the audit's 9 gate 5)? Frozen wheel
/// sensors would otherwise keep the car at speed for ever.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Moving {
    since: Option<(f64, f64)>,
}

impl Moving {
    /// At `now` s, commanding `speed` m/s, `distance` m travelled so far: true once it
    /// has asked for [`MOVING_SPEED`] or more for [`MOVING_WITHIN`] s and travelled under
    /// [`MOVING_DISTANCE`] m in that time.
    pub fn stuck(&mut self, now: f64, speed: f64, distance: f64) -> bool {
        if speed.abs() < MOVING_SPEED {
            self.since = None;
            return false;
        }
        match self.since {
            Some((_, d)) if (distance - d).abs() >= MOVING_DISTANCE => {
                self.since = Some((now, distance));
                false
            }
            Some((t, _)) => now - t > MOVING_WITHIN,
            None => {
                self.since = Some((now, distance));
                false
            }
        }
    }
}

/// Why a profile can't be made.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProfileError {
    /// acceleration or deceleration not above 0.
    NotPositive,
    /// A negative hold_time with no hold_distance.
    NegativeHold,
}

impl fmt::Display for ProfileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            ProfileError::NotPositive => "acceleration and deceleration must be positive",
            ProfileError::NegativeHold => "hold_time must not be negative",
        })
    }
}

impl std::error::Error for ProfileError {}

/// One goal's speed plan.
#[derive(Debug, Clone, PartialEq)]
pub struct SpeedProfile {
    target: f64,
    accel: f64,
    decel: f64,
    hold_time: f64,
    hold_distance: f64,
    speed: f64,
    phase: Phase,
    held: f64,
    hold_start: f64,
}

impl SpeedProfile {
    /// A profile to `target_speed` (m/s, - backwards), up at `acceleration` and down at
    /// `deceleration` (m/s²), held for `hold_time` s, or `hold_distance` m when that is
    /// above 0.
    ///
    /// # Errors
    ///
    /// [`ProfileError`]: the rates not above 0, or a negative hold time.
    pub fn new(
        target_speed: f64,
        acceleration: f64,
        deceleration: f64,
        hold_time: f64,
        hold_distance: f64,
    ) -> Result<Self, ProfileError> {
        // `!(x > 0)` refuses NaN too, as the Python's `x <= 0` does not.
        if !(acceleration > 0.0 && deceleration > 0.0) {
            return Err(ProfileError::NotPositive);
        }
        if hold_distance <= 0.0 && hold_time < 0.0 {
            return Err(ProfileError::NegativeHold);
        }
        Ok(SpeedProfile {
            target: target_speed,
            accel: acceleration,
            decel: deceleration,
            hold_time,
            hold_distance,
            speed: 0.0,
            phase: if target_speed == 0.0 {
                Phase::Stopped
            } else {
                Phase::Accelerate
            },
            held: 0.0,
            hold_start: 0.0,
        })
    }

    /// The time (s) the profile takes if the car follows it exactly: up, the hold, down.
    #[must_use]
    pub fn ideal_time(&self) -> f64 {
        let v = self.target.abs();
        let hold = if self.hold_distance > 0.0 {
            if v > 0.0 {
                self.hold_distance / v
            } else {
                0.0
            }
        } else {
            self.hold_time
        };
        v / self.accel + hold + v / self.decel
    }

    /// The most time (s) the goal may take: twice [`Self::ideal_time`], and [`TIME_MARGIN`].
    #[must_use]
    pub fn time_limit(&self) -> f64 {
        2.0 * self.ideal_time() + TIME_MARGIN
    }

    /// Where it is.
    #[must_use]
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Slow down and stop from wherever it is.
    pub fn cancel(&mut self) {
        if self.phase != Phase::Stopped {
            self.phase = Phase::Decelerate;
        }
    }

    /// Stop at once: zero from now on (an e-stop, or someone else driving).
    pub fn stop(&mut self) {
        self.speed = 0.0;
        self.phase = Phase::Stopped;
    }

    /// Advance by `dt` s; `distance` is the metres travelled so far. The speed (m/s).
    pub fn step(&mut self, dt: f64, distance: f64) -> f64 {
        match self.phase {
            Phase::Accelerate => {
                let step = self.accel * dt;
                if (self.target - self.speed).abs() <= step {
                    self.speed = self.target;
                    self.phase = Phase::Hold;
                    self.hold_start = distance;
                } else if self.target > self.speed {
                    self.speed += step;
                } else {
                    self.speed -= step;
                }
            }
            Phase::Hold => {
                self.held += dt;
                let done = if self.hold_distance > 0.0 {
                    (distance - self.hold_start).abs() >= self.hold_distance
                } else {
                    self.held >= self.hold_time
                };
                if done {
                    self.phase = Phase::Decelerate;
                }
            }
            Phase::Decelerate => {
                let step = self.decel * dt;
                if self.speed.abs() <= step {
                    self.speed = 0.0;
                    self.phase = Phase::Stopped;
                } else if self.speed > 0.0 {
                    self.speed -= step;
                } else {
                    self.speed += step;
                }
            }
            Phase::Stopped => {}
        }
        self.speed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(p: &mut SpeedProfile, dt: f64) -> (Vec<f64>, f64) {
        let (mut distance, mut speeds) = (0.0, Vec::new());
        for _ in 0..10_000 {
            let v = p.step(dt, distance);
            speeds.push(v);
            distance += v.abs() * dt;
            if p.phase() == Phase::Stopped {
                return (speeds, distance);
            }
        }
        panic!("the profile never stopped");
    }

    fn top(speeds: &[f64]) -> f64 {
        speeds.iter().copied().fold(f64::MIN, f64::max)
    }

    #[test]
    fn a_time_profile_speeds_up_holds_and_slows() {
        let mut p = SpeedProfile::new(1.0, 0.5, 1.0, 2.0, 0.0).unwrap();
        let (speeds, distance) = run(&mut p, 0.02);
        assert!((top(&speeds) - 1.0).abs() < 1e-9);
        assert_eq!(speeds.last(), Some(&0.0));
        assert!((distance - 3.5).abs() < 0.05);
    }

    #[test]
    fn the_time_limit_is_twice_the_ideal_and_a_margin() {
        // 1 m/s: 2 s up, 2 s held, 1 s down.
        let p = SpeedProfile::new(1.0, 0.5, 1.0, 2.0, 0.0).unwrap();
        assert!((p.ideal_time() - 5.0).abs() < 1e-9);
        assert!((p.time_limit() - 13.0).abs() < 1e-9);
        // 10 m at 2 m/s: 2 s up, 5 s held, 2 s down.
        let d = SpeedProfile::new(2.0, 1.0, 1.0, 0.0, 10.0).unwrap();
        assert!((d.ideal_time() - 9.0).abs() < 1e-9);
    }

    #[test]
    fn a_car_that_doesnt_move_is_stuck_after_the_window() {
        let mut m = Moving::default();
        // Slow commands never count.
        assert!(!m.stuck(0.0, 0.2, 0.0));
        assert!(!m.stuck(10.0, 0.2, 0.0));
        // Asked for 0.5 m/s, the odometry frozen.
        assert!(!m.stuck(10.0, 0.5, 0.0));
        assert!(!m.stuck(12.9, 0.5, 0.05));
        assert!(m.stuck(13.1, 0.5, 0.05));
        // Moving resets it.
        let mut ok = Moving::default();
        for i in 0..100 {
            let t = f64::from(i) * 0.1;
            assert!(!ok.stuck(t, 1.0, t * 0.9));
        }
        // Reverse counts by size.
        let mut back = Moving::default();
        assert!(!back.stuck(0.0, -0.5, 0.0));
        assert!(back.stuck(3.5, -0.5, 0.0));
    }

    #[test]
    fn a_distance_profile_holds_for_the_distance() {
        let mut p = SpeedProfile::new(2.0, 1.0, 1.0, 0.0, 10.0).unwrap();
        let (_, distance) = run(&mut p, 0.02);
        assert!((distance - 14.0).abs() < 0.1);
    }

    #[test]
    fn reverse() {
        let mut p = SpeedProfile::new(-0.5, 0.5, 0.5, 1.0, 0.0).unwrap();
        let (speeds, _) = run(&mut p, 0.02);
        let low = speeds.iter().copied().fold(f64::MAX, f64::min);
        assert!((low + 0.5).abs() < 1e-9);
    }

    #[test]
    fn cancel_slows_down_and_stop_is_at_once() {
        let mut p = SpeedProfile::new(1.0, 1.0, 2.0, 100.0, 0.0).unwrap();
        for _ in 0..100 {
            p.step(0.02, 0.0);
        }
        assert_eq!(p.phase(), Phase::Hold);
        p.cancel();
        assert_eq!(p.phase(), Phase::Decelerate);
        let (speeds, _) = run(&mut p, 0.02);
        assert_eq!(speeds.last(), Some(&0.0));
        let mut q = SpeedProfile::new(1.0, 1.0, 1.0, 10.0, 0.0).unwrap();
        for _ in 0..100 {
            q.step(0.02, 0.0);
        }
        q.stop();
        assert_eq!((q.phase(), q.step(0.02, 0.0)), (Phase::Stopped, 0.0));
    }

    #[test]
    fn the_phases_come_in_order() {
        let mut p = SpeedProfile::new(1.0, 1.0, 1.0, 0.1, 0.0).unwrap();
        let mut seen = Vec::new();
        while p.phase() != Phase::Stopped {
            if seen.last() != Some(&p.phase()) {
                seen.push(p.phase());
            }
            p.step(0.05, 0.0);
        }
        assert_eq!(seen, [Phase::Accelerate, Phase::Hold, Phase::Decelerate]);
        assert_eq!(seen.iter().map(|p| p.code()).collect::<Vec<_>>(), [0, 1, 2]);
    }

    #[test]
    fn bad_goals_are_refused() {
        assert!(SpeedProfile::new(1.0, 0.0, 1.0, 1.0, 0.0).is_err());
        for g in [
            (1.0, 0.5, 1.0, -1.0, 0.0),
            (f64::NAN, 0.5, 1.0, 1.0, 0.0),
            (1.0, 0.5, 1.0, f64::INFINITY, 0.0),
            (3.0, 0.5, 1.0, 1.0, 0.0),
            (1.0, 0.0, 1.0, 1.0, 0.0),
            (1.0, 0.5, 1.0, 0.0, -2.0),
        ] {
            assert!(
                goal_problem(g.0, g.1, g.2, g.3, g.4, 2.0).is_some(),
                "{g:?}"
            );
        }
        assert_eq!(
            goal_problem(3.0, 0.5, 1.0, 1.0, 0.0, 2.0).as_deref(),
            Some("|target_speed| above max_speed 2.0")
        );
    }

    #[test]
    fn good_goals_are_taken_and_the_profile_takes_them() {
        for g in [
            (1.0, 0.5, 1.0, 2.0, 0.0),
            (-0.5, 0.5, 0.5, 1.0, 0.0),
            (1.0, 0.5, 1.0, -1.0, 5.0),
            (0.0, 0.5, 1.0, 0.0, 0.0),
        ] {
            assert_eq!(goal_problem(g.0, g.1, g.2, g.3, g.4, 2.0), None, "{g:?}");
            assert!(SpeedProfile::new(g.0, g.1, g.2, g.3, g.4).is_ok());
        }
    }

    #[test]
    fn stop_reasons_in_order() {
        assert_eq!(stop_reason(false, false, true, true), None);
        assert_eq!(stop_reason(false, false, false, false), None);
        assert_eq!(
            stop_reason(true, true, true, false),
            Some(StopReason::Estop)
        );
        assert_eq!(
            stop_reason(false, true, false, true).map(|r| r.to_string()),
            Some("someone else is driving".into())
        );
        assert_eq!(
            stop_reason(false, false, true, false).map(|r| r.to_string()),
            Some("odometry stopped arriving".into())
        );
    }

    #[test]
    fn a_command_not_ours_is_a_takeover() {
        let ours = [(1.0, 0.0), (0.98, 0.01)];
        assert!(!taken_over(ours, (0.9805, 0.0101)));
        assert!(taken_over(ours, (0.5, 0.0)));
        assert!(taken_over([], (0.0, 0.0)));
    }
}
