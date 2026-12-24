//! A differential-drive robot (RavenBody step 7, `physics: diff_drive`): two driven wheels
//! and a caster, turning on the spot. It follows a twist (`/control/sim/cmd_vel`) within its
//! acceleration limits:
//!
//! ```text
//!  speed v, turn rate w ──▶ each ramps to its target (max_accel, max_yaw_accel)
//!                          ──▶ x' = v cos yaw, y' = v sin yaw, yaw' = w   (a unicycle)
//!  left wheel = v - w track / 2,  right wheel = v + w track / 2
//! ```
//!
//! Behind the car model's [`CarModel`] trait, so the loop, the ground and the walls treat it
//! as they treat our car; its steering is always 0. Units: m, m/s, rad, s.

use crate::car::{CarModel, CarState, Command};
use crate::math::wrap;

/// A two-wheeled robot's limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiffDriveLimits {
    /// m between the wheels.
    pub track: f64,
    /// m/s, either way.
    pub max_speed: f64,
    /// m/s².
    pub max_accel: f64,
    /// rad/s.
    pub max_yaw_rate: f64,
    /// rad/s².
    pub max_yaw_accel: f64,
}

impl DiffDriveLimits {
    /// A small indoor-outdoor robot's limits, for a robot with wheels `track` m apart.
    #[must_use]
    pub fn for_track(track: f64) -> Self {
        Self {
            track,
            max_speed: 1.5,
            max_accel: 1.0,
            max_yaw_rate: 2.0,
            max_yaw_accel: 4.0,
        }
    }
}

/// A differential-drive robot.
#[derive(Debug, Clone)]
pub struct DiffDrive {
    limits: DiffDriveLimits,
    state: CarState,
}

impl DiffDrive {
    /// A robot standing at the origin.
    #[must_use]
    pub fn new(limits: DiffDriveLimits) -> Self {
        Self {
            limits,
            state: CarState::default(),
        }
    }

    /// Its limits.
    #[must_use]
    pub fn limits(&self) -> &DiffDriveLimits {
        &self.limits
    }

    /// Each wheel's ground speed now, left then right (m/s).
    #[must_use]
    pub fn wheel_speeds(&self) -> (f64, f64) {
        let half = self.limits.track / 2.0 * self.state.yaw_rate;
        (self.state.speed - half, self.state.speed + half)
    }
}

fn toward(now: f64, target: f64, step: f64) -> f64 {
    now + (target - now).clamp(-step, step)
}

impl CarModel for DiffDrive {
    fn step(&mut self, command: &Command, dt: f64) -> CarState {
        let l = self.limits;
        let (speed, yaw_rate) = match *command {
            Command::Twist { speed, yaw_rate } => (speed, yaw_rate),
            // Not its kind of command: it stops.
            Command::Drive(_) | Command::Fly(_) => (0.0, 0.0),
        };
        let s = &mut self.state;
        let before = s.speed;
        s.speed = toward(
            s.speed,
            speed.clamp(-l.max_speed, l.max_speed),
            l.max_accel * dt,
        );
        s.accel = (s.speed - before) / dt;
        s.yaw_rate = toward(
            s.yaw_rate,
            yaw_rate.clamp(-l.max_yaw_rate, l.max_yaw_rate),
            l.max_yaw_accel * dt,
        );
        s.steering = 0.0;
        let mid = s.yaw + 0.5 * s.yaw_rate * dt;
        s.x += s.speed * mid.cos() * dt;
        s.y += s.speed * mid.sin() * dt;
        s.yaw = wrap(s.yaw + s.yaw_rate * dt);
        *s
    }

    fn state(&self) -> CarState {
        self.state
    }

    fn reset(&mut self, x: f64, y: f64, yaw: f64) {
        self.state = CarState {
            x,
            y,
            yaw,
            ..CarState::default()
        };
    }

    fn hold(&mut self, at: &CarState) {
        self.state = CarState {
            speed: 0.0,
            accel: 0.0,
            yaw_rate: 0.0,
            ..*at
        };
    }

    fn pin(&mut self, x: f64, y: f64, yaw: f64) {
        self.state.x = x;
        self.state.y = y;
        self.state.yaw = yaw;
    }
}

/// rad/s each drive wheel turns (left, right) as the robot goes at `speed` (m/s, forward)
/// and turns at `yaw_rate` (rad/s, left): the wheels `track` apart, `radius` m each.
#[must_use]
pub fn wheel_rates(speed: f64, yaw_rate: f64, track: f64, radius: f64) -> [f64; 2] {
    let half = track / 2.0;
    [
        (speed - yaw_rate * half) / radius,
        (speed + yaw_rate * half) / radius,
    ]
}

/// The drive wheels' angles as the robot drives: its joint states (left, right), for its
/// TF tree (robot_state_publisher).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WheelTurns {
    /// rad, each wrapped to (-pi, pi].
    pub angles: [f64; 2],
    /// rad/s, at the last turn.
    pub rates: [f64; 2],
}

impl WheelTurns {
    /// Turn the wheels on for `dt` s of the robot going at `speed` and `yaw_rate`.
    pub fn turn(&mut self, speed: f64, yaw_rate: f64, track: f64, radius: f64, dt: f64) {
        self.rates = wheel_rates(speed, yaw_rate, track, radius);
        for (angle, rate) in self.angles.iter_mut().zip(self.rates) {
            *angle = crate::math::wrap(*angle + rate * dt);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.001;

    fn run(robot: &mut DiffDrive, command: Command, secs: f64) -> CarState {
        (0..(secs / DT).round() as usize).fold(robot.state(), |_, _| robot.step(&command, DT))
    }

    #[test]
    fn it_turns_on_the_spot() {
        let mut r = DiffDrive::new(DiffDriveLimits::for_track(0.45));
        let spin = Command::Twist {
            speed: 0.0,
            yaw_rate: 1.0,
        };
        let s = run(&mut r, spin, 2.0);
        assert!(s.x.hypot(s.y) < 1e-9, "it stays where it is");
        assert!((s.yaw_rate - 1.0).abs() < 1e-9);
        let (left, right) = r.wheel_speeds();
        assert!((left + 0.225).abs() < 1e-9 && (right - 0.225).abs() < 1e-9);
    }

    #[test]
    fn it_speeds_up_within_its_limit_and_drives_straight() {
        let mut r = DiffDrive::new(DiffDriveLimits::for_track(0.45));
        let go = Command::Twist {
            speed: 3.0,
            yaw_rate: 0.0,
        };
        let s = run(&mut r, go, 0.5);
        assert!((s.speed - 0.5).abs() < 1e-9, "1 m/s² for 0.5 s");
        let s = run(&mut r, go, 3.0);
        assert!((s.speed - 1.5).abs() < 1e-9, "its top speed");
        assert!(s.y.abs() < 1e-9 && s.steering == 0.0);
    }

    #[test]
    fn a_circle_has_the_radius_of_speed_over_turn() {
        let mut r = DiffDrive::new(DiffDriveLimits::for_track(0.45));
        let arc = Command::Twist {
            speed: 0.5,
            yaw_rate: 0.5,
        };
        // Already turning: 0.5 m/s at 0.5 rad/s is a 1 m circle round (0, 0), 4 pi s a lap.
        r.reset(0.0, -1.0, 0.0);
        r.state.speed = 0.5;
        r.state.yaw_rate = 0.5;
        let s = run(&mut r, arc, 2.0 * std::f64::consts::TAU);
        assert!(s.x.hypot(s.y + 1.0) < 1e-3, "back at the start: {s:?}");
    }

    #[test]
    fn the_wheels_turn_with_the_robot() {
        // 1 m/s ahead on 0.1 m wheels: 10 rad/s each.
        assert_eq!(wheel_rates(1.0, 0.0, 0.45, 0.1), [10.0, 10.0]);
        // Turning left on the spot: the left wheel back, the right ahead.
        let [l, r] = wheel_rates(0.0, 1.0, 0.4, 0.1);
        assert!((l + 2.0).abs() < 1e-12 && (r - 2.0).abs() < 1e-12);
        let mut turns = WheelTurns::default();
        for _ in 0..10 {
            turns.turn(0.1, 0.0, 0.45, 0.1, 0.1);
        }
        assert!((turns.angles[0] - 1.0).abs() < 1e-12, "{turns:?}");
        assert_eq!(turns.rates, [1.0, 1.0]);
    }
}
