//! The twin: the real car on its stands, driven on the campus.
//!
//! ```text
//!  /vehicle/odom's speed (the rear wheels, spinning in the air) ─┐
//!  /ego/actuator_cmd's steering ─> car-model's steering ─> δ ────┴─> TwinCar ─> a pose
//! ```
//!
//! The speed is what the wheels measure, as it is: no model in between. The steering is
//! the command through the one car model's steering motor (its deadband, rate limit,
//! linkage lag, dead time and offset: `car-model`), as the wheels on the stands turn.
//! [`TwinCar`] then moves on the kinematic bicycle about the rear axle, so its pose follows
//! `car-model`'s own `predict` for the same speeds and commands.

use std::collections::VecDeque;

use car_model::{ActuatorConfig, CarState as ModelState, Command as ModelCommand, ModelError};
use sim_core::car::{bicycle, ActuatorLevels, CarModel, CarState, Command};
use sim_core::math::Pose;

/// The steering half of the car model, stepped at a fixed `dt`.
#[derive(Debug, Clone)]
pub struct Twin {
    config: ActuatorConfig,
    steering: ModelState,
    dt: f64,
}

impl Twin {
    /// A twin with this car model, stepped every `dt` seconds.
    ///
    /// # Errors
    ///
    /// [`ModelError::NonPositiveDt`] for `dt` not above 0.
    pub fn new(config: ActuatorConfig, dt: f64) -> Result<Self, ModelError> {
        if dt <= 0.0 || dt.is_nan() {
            return Err(ModelError::NonPositiveDt(dt));
        }
        Ok(Self {
            config,
            steering: ModelState::default(),
            dt,
        })
    }

    /// s per step.
    #[must_use]
    pub fn dt(&self) -> f64 {
        self.dt
    }

    /// m: the car model's wheelbase.
    #[must_use]
    pub fn wheelbase(&self) -> f64 {
        self.config.wheelbase
    }

    /// rad: the wheels' angle now (+ left).
    #[must_use]
    pub fn steering(&self) -> f64 {
        self.steering.steer
    }

    /// One step: the steering motor toward `steer_target` (rad, + left), then the command
    /// for [`TwinCar`]: the measured `speed` (m/s) and the turn rate it gives at the new
    /// angle.
    ///
    /// # Errors
    ///
    /// Only what `car-model`'s step returns; with `dt` checked in [`Twin::new`], none.
    pub fn command(&mut self, speed: f64, steer_target: f64) -> Result<Command, ModelError> {
        // The pedals stay at rest and the speed at 0: only the steering moves.
        let mut next = self.config.step(
            &self.steering,
            ModelCommand::pedals(0.0, 0.0, steer_target),
            self.dt,
            None,
        )?;
        next.x = 0.0;
        next.y = 0.0;
        next.yaw = 0.0;
        next.v = 0.0;
        self.steering = next;
        Ok(Command::Twist {
            speed,
            yaw_rate: speed * self.steering.steer.tan() / self.config.wheelbase,
        })
    }
}

/// The twin's body in Ravensim's loop: it moves at exactly the speed it is given, at the
/// angle the turn rate says (`atan(L ω / v)`), held while it stands still.
#[derive(Debug, Clone)]
pub struct TwinCar {
    wheelbase: f64,
    steering: f64,
    state: CarState,
}

impl TwinCar {
    /// A body for a car this long (m).
    #[must_use]
    pub fn new(wheelbase: f64) -> Self {
        Self {
            wheelbase,
            steering: 0.0,
            state: CarState::default(),
        }
    }
}

impl CarModel for TwinCar {
    fn step(&mut self, command: &Command, dt: f64) -> CarState {
        let (speed, yaw_rate) = match *command {
            Command::Twist { speed, yaw_rate } => (speed, yaw_rate),
            Command::Drive(_) | Command::Fly(_) => (0.0, 0.0),
        };
        if speed.abs() > 1e-9 {
            self.steering = (self.wheelbase * yaw_rate / speed).atan();
        }
        let s = &mut self.state;
        s.accel = if dt > 0.0 {
            (speed - s.speed) / dt
        } else {
            0.0
        };
        s.speed = speed;
        s.steering = self.steering;
        bicycle(s, self.wheelbase, dt);
        *s
    }

    fn state(&self) -> CarState {
        self.state
    }

    fn reset(&mut self, x: f64, y: f64, yaw: f64) {
        self.steering = 0.0;
        self.state = CarState {
            x,
            y,
            yaw,
            ..CarState::default()
        };
    }

    fn actuators(&self) -> Option<ActuatorLevels> {
        None
    }

    fn hold(&mut self, at: &CarState) {
        // The twin never stops for a wall: the real wheels keep turning. Only its place.
        self.state = CarState { speed: 0.0, ..*at };
    }

    fn pin(&mut self, x: f64, y: f64, yaw: f64) {
        self.state.x = x;
        self.state.y = y;
        self.state.yaw = yaw;
    }
}

/// The wheels' last speed, and when it came: too old, the twin stands still.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Wheels {
    last: Option<(f64, u64)>,
}

impl Wheels {
    /// The wheels said `speed` (m/s) at `ns`.
    pub fn heard(&mut self, speed: f64, ns: u64) {
        if speed.is_finite() {
            self.last = Some((speed, ns));
        }
    }

    /// The speed to drive the twin at, at `now_ns`: the last one, or 0 once it is older
    /// than `max_age_ns` (or never came).
    #[must_use]
    pub fn speed(&self, now_ns: u64, max_age_ns: u64) -> f64 {
        match self.last {
            Some((speed, at)) if now_ns.saturating_sub(at) <= max_age_ns => speed,
            _ => 0.0,
        }
    }
}

/// The twin's recent poses (`/vehicle/sim/truth`), to find where it was at a scan's stamp.
#[derive(Debug, Clone, Default)]
pub struct PoseHistory {
    poses: VecDeque<(u64, Pose)>,
}

impl PoseHistory {
    /// How many poses are kept: 2 s at the truth's 50 Hz.
    pub const KEEP: usize = 100;

    /// Add a pose stamped `ns` (older stamps than the last are dropped: a restart).
    pub fn push(&mut self, ns: u64, pose: Pose) {
        if self.poses.back().is_some_and(|&(last, _)| ns < last) {
            self.poses.clear();
        }
        self.poses.push_back((ns, pose));
        while self.poses.len() > Self::KEEP {
            self.poses.pop_front();
        }
    }

    /// The pose nearest `ns`, and how far its stamp is from it (s). None before the first.
    #[must_use]
    pub fn nearest(&self, ns: u64) -> Option<(Pose, f64)> {
        self.poses
            .iter()
            .min_by_key(|(at, _)| at.abs_diff(ns))
            .map(|&(at, pose)| (pose, at.abs_diff(ns) as f64 * 1e-9))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::math::Vec3;

    const DT: f64 = 0.001;

    /// car-model's trace for these commands, and the twin fed its speeds and the same
    /// steering commands: both poses after every step.
    fn follow(commands: &[ModelCommand]) -> Vec<(ModelState, CarState)> {
        let config = ActuatorConfig::default();
        let trace = config
            .predict(&ModelState::default(), commands, DT, 4.0, None)
            .expect("the car model runs");
        let mut twin = Twin::new(config, DT).expect("dt above 0");
        let mut car = TwinCar::new(config.wheelbase);
        let last = *commands.last().expect("a command");
        trace
            .into_iter()
            .enumerate()
            .map(|(i, state)| {
                let steer = commands.get(i).copied().unwrap_or(last).steer;
                let command = twin.command(state.v, steer).expect("a step");
                let body = car.step(&command, DT);
                (state, body)
            })
            .collect()
    }

    fn assert_follows(commands: &[ModelCommand]) {
        let path = follow(commands);
        let (model, twin) = path.last().expect("4 s of steps");
        assert!(model.x.hypot(model.y) > 1.0, "the car model moved");
        for (model, twin) in &path {
            assert!(
                (model.x - twin.x).abs() < 1e-6,
                "x {} vs {}",
                model.x,
                twin.x
            );
            assert!(
                (model.y - twin.y).abs() < 1e-6,
                "y {} vs {}",
                model.y,
                twin.y
            );
            assert!((model.yaw - twin.yaw).abs() < 1e-6);
        }
        assert!((model.steer - twin.steering).abs() < 1e-9);
    }

    #[test]
    fn the_pose_follows_the_car_model_on_a_straight() {
        assert_follows(&[ModelCommand::pedals(0.5, 0.0, 0.0)]);
        let (model, twin) = follow(&[ModelCommand::pedals(0.5, 0.0, 0.0)])
            .pop()
            .expect("steps");
        assert!(model.y.abs() < 1e-12 && twin.y.abs() < 1e-12);
    }

    #[test]
    fn the_pose_follows_the_car_model_on_an_arc() {
        assert_follows(&[ModelCommand::pedals(0.5, 0.0, 0.25)]);
        let (_, twin) = follow(&[ModelCommand::pedals(0.5, 0.0, 0.25)])
            .pop()
            .expect("steps");
        assert!(twin.y > 0.5 && twin.yaw > 0.3, "it turned left: {twin:?}");
    }

    #[test]
    fn the_steering_takes_the_motors_time_not_the_commands() {
        let mut twin = Twin::new(ActuatorConfig::default(), 0.01).expect("dt");
        let command = twin.command(1.0, 0.4).expect("a step");
        assert!(twin.steering() < 0.4, "one step can't reach full lock");
        assert!(matches!(command, Command::Twist { speed, .. } if speed == 1.0));
        assert!(Twin::new(ActuatorConfig::default(), 0.0).is_err());
    }

    #[test]
    fn standing_still_the_twin_holds_its_place_and_angle() {
        let mut car = TwinCar::new(1.5);
        car.reset(3.0, 4.0, 1.0);
        car.step(
            &Command::Twist {
                speed: 1.0,
                yaw_rate: 0.2,
            },
            0.01,
        );
        let before = car.state();
        let after = car.step(
            &Command::Twist {
                speed: 0.0,
                yaw_rate: 0.0,
            },
            0.5,
        );
        assert_eq!(
            (after.x, after.y, after.yaw),
            (before.x, before.y, before.yaw)
        );
        assert_eq!(after.steering, before.steering);
    }

    #[test]
    fn silent_wheels_stop_the_twin() {
        let mut wheels = Wheels::default();
        assert_eq!(wheels.speed(0, 500), 0.0);
        wheels.heard(1.2, 1_000);
        assert_eq!(wheels.speed(1_400, 500), 1.2);
        assert_eq!(wheels.speed(1_600, 500), 0.0);
        wheels.heard(f64::NAN, 1_500);
        assert_eq!(wheels.speed(1_400, 500), 1.2);
    }

    #[test]
    fn the_history_finds_the_nearest_pose_and_its_gap() {
        let mut h = PoseHistory::default();
        assert!(h.nearest(0).is_none());
        for i in 0..200u64 {
            let at = Pose::new(Vec3::new(i as f64, 0.0, 0.0), Default::default());
            h.push(i * 20_000_000, at);
        }
        let (pose, gap) = h.nearest(150 * 20_000_000 + 4_000_000).expect("a pose");
        assert_eq!(pose.position.x, 150.0);
        assert!((gap - 0.004).abs() < 1e-12);
        // Only the last 2 s are kept.
        let (oldest, _) = h.nearest(0).expect("a pose");
        assert_eq!(oldest.position.x, 100.0);
    }
}
