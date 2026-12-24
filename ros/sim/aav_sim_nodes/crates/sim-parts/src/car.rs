//! `sim_adapter`'s car: the actuator model between ego (or a firmware) and Ravensim.
//!
//! [`Actuators`] is the modelled car as an object, as `car_model.py`'s `Actuators`: a speed
//! loop (spine-core's own, by `speed_loop`), the adaptive brake when it is on, the
//! actuators' faults, then `car-model`'s step (dead times, lags, the steering motor, the
//! bicycle). [`Ideal`] is the old car with no model: Gazebo's limits and an instant steer.
//!
//! ```text
//! ego's speed ─▶ SpeedLoop ─▶ AdaptiveBrake ─▶ ActuatorFaults ─▶ car-model step ─▶ State
//! a firmware's pedals ──────────────────────▶ ActuatorFaults ─▶ car-model step ─▶ State
//! ```
//!
//! Also here: the car's own numbers over `vehicle.yaml`'s ([`overridden`], the
//! `actuators:=` parameter), the car on stands ([`free_wheels`]), each wheel's speed from
//! the joints ([`ground_speeds`]), the bicycle's turn rate and the odometry's covariance.

use std::fmt;
use std::path::Path;

use adaptive_brake::{AdaptiveBrake, BrakeLimits};
use car_model::{ActuatorConfig, CarState, Command, Drive, SpeedLoop, SpeedLoopProfile};
use serde::Deserialize;

use crate::fault::{ActuatorFaults, Pedals};

/// kg: what the motor moves with the car on stands (two rear wheels, the axle, the motor
/// through its gearing). A GUESS: nobody has measured it.
pub const FREE_WHEEL_MASS: f64 = 20.0;
/// What a silent spine_sim leaves on the actuators: no throttle, full brake.
pub const SILENT_SPINE: Pedals = Pedals {
    throttle: 0.0,
    brake: 1.0,
    reverse: false,
};
/// m/s: slower than this, the wheels read standing still (vehicle.py `STANDSTILL_SPEED`).
pub const STANDSTILL_SPEED: f64 = 0.01;
/// (m/s)², (rad/s)²: a standing car's twist variance: the zero is known.
pub const STANDSTILL_VARIANCE: f64 = 1e-6;

/// The actuators after one step: what they were told, and what they did.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State {
    /// m/s, + forward.
    pub speed: f64,
    /// m/s², this step.
    pub accel: f64,
    /// rad: the wheels' real angle (offset included).
    pub steering: f64,
    /// rad: what was asked.
    pub steer_command: f64,
    /// 0..1, the real level (NaN with no model).
    pub throttle: f64,
    /// 0..1, what was asked (NaN with no model).
    pub throttle_command: f64,
    /// 0..1, the real level (NaN with no model).
    pub brake: f64,
    /// 0..1, what was asked (NaN with no model).
    pub brake_command: f64,
}

/// Why a step couldn't run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StepError {
    /// dt not above 0.
    BadStep(f64),
    /// The adaptive brake refused (its own reason).
    Brake(adaptive_brake::Error),
}

impl fmt::Display for StepError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StepError::BadStep(dt) => write!(f, "dt must be positive, not {dt}"),
            StepError::Brake(e) => write!(f, "the adaptive brake: {e}"),
        }
    }
}

impl std::error::Error for StepError {}

/// The modelled car, as an object.
#[derive(Debug, Clone)]
pub struct Actuators {
    /// The numbers it runs with now (a payload, or free wheels, changes them).
    pub cfg: ActuatorConfig,
    speed_loop: SpeedLoop,
    /// The adaptive brake between the speed loop and the brake, when it is on.
    pub brake_loop: Option<AdaptiveBrake>,
    state: CarState,
}

impl Actuators {
    /// A car standing still, with this speed loop.
    #[must_use]
    pub fn new(cfg: ActuatorConfig, profile: SpeedLoopProfile) -> Self {
        Actuators {
            cfg,
            speed_loop: SpeedLoop::new(profile.config()),
            brake_loop: None,
            state: CarState::default(),
        }
    }

    /// m/s now.
    #[must_use]
    pub fn speed(&self) -> f64 {
        self.state.v
    }

    /// Set the speed (a test's start).
    pub fn set_speed(&mut self, v: f64) {
        self.state.v = v;
    }

    /// Step ego's speed (m/s) and steering angle (rad): the speed loop, the adaptive brake,
    /// the faults, then the actuators. The commands in the State are what was asked; its
    /// levels and angle what the car did.
    ///
    /// # Errors
    ///
    /// [`StepError`]: dt not above 0, or the adaptive brake's own.
    pub fn step(
        &mut self,
        speed_command: f64,
        steer_command: f64,
        dt: f64,
        faults: &mut ActuatorFaults,
    ) -> Result<State, StepError> {
        if dt.is_nan() || dt <= 0.0 {
            return Err(StepError::BadStep(dt));
        }
        // spine-core's loop is the spine's own, in f32.
        let d = self
            .speed_loop
            .update(speed_command as f32, self.state.v as f32, dt as f32);
        let mut asked = Pedals {
            throttle: f64::from(d.throttle.get()),
            brake: f64::from(d.brake),
            reverse: d.reverse,
        };
        if let Some(brake) = self.brake_loop.as_mut() {
            let sent = brake
                .update(asked.throttle, asked.brake, Some(self.state.v), dt)
                .map_err(StepError::Brake)?;
            asked.brake = sent.brake;
        }
        let (given, steer) = faults.apply(asked, steer_command);
        let out = self.drive(given, steer, dt)?;
        Ok(State {
            steer_command,
            throttle_command: asked.throttle,
            brake_command: asked.brake,
            ..out
        })
    }

    /// Drive the actuators alone: the pedals and a steering target (a firmware's outputs).
    ///
    /// # Errors
    ///
    /// [`StepError::BadStep`]: dt not above 0.
    pub fn drive(&mut self, d: Pedals, steer_command: f64, dt: f64) -> Result<State, StepError> {
        let before = self.state.v;
        let command = Command {
            drive: Drive::Pedals {
                throttle: d.throttle,
                brake: d.brake,
                reverse: d.reverse,
            },
            steer: steer_command,
        };
        self.state = self
            .cfg
            .step(&self.state, command, dt, None)
            .map_err(|_| StepError::BadStep(dt))?;
        let s = &self.state;
        Ok(State {
            speed: s.v,
            accel: (s.v - before) / dt,
            steering: s.steer,
            steer_command,
            throttle: s.throttle_level,
            throttle_command: d.throttle,
            brake: s.brake_level,
            brake_command: d.brake,
        })
    }
}

/// The old behaviour: Gazebo's own limits on the speed, and an instant steer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ideal {
    max_steering: f64,
    speed: f64,
}

impl Ideal {
    /// m/s²: aav.gazebo.xacro's max_acceleration, until 15 Oct.
    pub const MAX_ACCEL: f64 = 1.5;
    /// m/s²: its min_acceleration.
    pub const MIN_ACCEL: f64 = -3.0;

    /// A car standing still, steering at most `max_steering` (rad).
    #[must_use]
    pub fn new(max_steering: f64) -> Self {
        Ideal {
            max_steering,
            speed: 0.0,
        }
    }

    /// One step: the speed toward ego's within the old limits; the steering at once.
    ///
    /// # Errors
    ///
    /// [`StepError::BadStep`]: dt not above 0.
    pub fn step(
        &mut self,
        speed_command: f64,
        steer_command: f64,
        dt: f64,
    ) -> Result<State, StepError> {
        if dt.is_nan() || dt <= 0.0 {
            return Err(StepError::BadStep(dt));
        }
        let before = self.speed;
        self.speed += (speed_command - before)
            .max(Self::MIN_ACCEL * dt)
            .min(Self::MAX_ACCEL * dt);
        Ok(State {
            speed: self.speed,
            accel: (self.speed - before) / dt,
            steering: steer_command.max(-self.max_steering).min(self.max_steering),
            steer_command,
            throttle: f64::NAN,
            throttle_command: f64::NAN,
            brake: f64::NAN,
            brake_command: f64::NAN,
        })
    }
}

/// The car model's numbers an `actuators:=` text may set: not its size or load
/// (wheelbase, max_steering, mass, payload come from `vehicle.yaml` and the run).
pub const OVERRIDE_KEYS: [&str; 13] = [
    "max_accel",
    "throttle_deadband",
    "throttle_lag",
    "max_brake",
    "brake_lag",
    "drag",
    "steer_rate",
    "steer_lag",
    "steer_offset",
    "steer_deadband",
    "throttle_dead_time",
    "brake_dead_time",
    "steer_dead_time",
];

fn field<'a>(cfg: &'a mut ActuatorConfig, name: &str) -> Option<&'a mut f64> {
    Some(match name {
        "max_accel" => &mut cfg.max_accel,
        "throttle_deadband" => &mut cfg.throttle_deadband,
        "throttle_lag" => &mut cfg.throttle_lag,
        "max_brake" => &mut cfg.max_brake,
        "brake_lag" => &mut cfg.brake_lag,
        "drag" => &mut cfg.drag,
        "steer_rate" => &mut cfg.steer_rate,
        "steer_lag" => &mut cfg.steer_lag,
        "steer_offset" => &mut cfg.steer_offset,
        "steer_deadband" => &mut cfg.steer_deadband,
        "throttle_dead_time" => &mut cfg.throttle_dead_time,
        "brake_dead_time" => &mut cfg.brake_dead_time,
        "steer_dead_time" => &mut cfg.steer_dead_time,
        _ => return None,
    })
}

/// `name=value` pairs, by commas or spaces ("" gives none), each checked.
///
/// # Errors
///
/// Not `name=value`, a name not in [`OVERRIDE_KEYS`], not a number, or a negative number
/// (but `steer_offset`): the Python's words.
pub fn parse_overrides(text: &str) -> Result<Vec<(&str, f64)>, String> {
    text.split([',', ' ', '\t', '\n'])
        .filter(|part| !part.is_empty())
        .map(|part| {
            let (name, value) = part
                .split_once('=')
                .ok_or_else(|| format!("actuators: not name=value: '{part}'"))?;
            if !OVERRIDE_KEYS.contains(&name) {
                return Err(format!(
                    "actuators: no actuator number '{name}' (pick from {})",
                    OVERRIDE_KEYS.join(", ")
                ));
            }
            let number: f64 = value
                .parse()
                .map_err(|_| format!("actuators: {name} is not a number: '{value}'"))?;
            if number < 0.0 && name != "steer_offset" {
                return Err(format!("actuators: {name} must not be negative ({number})"));
            }
            Ok((name, number))
        })
        .collect()
}

/// The config with the overrides in `text`.
///
/// # Errors
///
/// [`parse_overrides`]'s.
pub fn overridden(mut cfg: ActuatorConfig, text: &str) -> Result<ActuatorConfig, String> {
    for (name, value) in parse_overrides(text)? {
        if let Some(f) = field(&mut cfg, name) {
            *f = value;
        }
    }
    Ok(cfg)
}

/// The throttle's, brake's and steering's lags times `scale` (`lag_scale:=`): a car slower
/// than `vehicle.yaml` says.
///
/// # Errors
///
/// `scale` outside (0, 10].
pub fn lags_scaled(cfg: ActuatorConfig, scale: f64) -> Result<ActuatorConfig, String> {
    if !(scale > 0.0 && scale <= 10.0) {
        return Err(format!("lag_scale must be in (0, 10], not {scale}"));
    }
    Ok(ActuatorConfig {
        throttle_lag: scale * cfg.throttle_lag,
        brake_lag: scale * cfg.brake_lag,
        steer_lag: scale * cfg.steer_lag,
        ..cfg
    })
}

/// Why this free-wheel mass (kg) can't be.
///
/// # Errors
///
/// Not a weight above 0.
pub fn check_free_wheel_mass(mass: f64) -> Result<(), String> {
    if mass.is_finite() && mass > 0.0 {
        Ok(())
    } else {
        Err(format!("free_wheel_mass must be above 0 kg, not {mass}"))
    }
}

/// The car model's numbers with the car on stands: only the payload changes, so the motor
/// and brake move `free_wheel_mass`, not the car (share = mass / free_wheel_mass).
#[must_use]
pub fn free_wheels(cfg: ActuatorConfig, free_wheel_mass: f64) -> ActuatorConfig {
    ActuatorConfig {
        payload: free_wheel_mass - cfg.mass,
        ..cfg
    }
}

/// Bicycle model: the yaw rate that gives this steering angle at this speed.
#[must_use]
pub fn turn_rate(speed: f64, steering: f64, wheelbase: f64) -> f64 {
    speed * steering.tan() / wheelbase
}

/// Each wheel's ground speed (m/s): front left, front right, rear left, rear right, from
/// Ravensim's joint states (spin × radius); NaN for a wheel the message doesn't have.
#[must_use]
pub fn ground_speeds(names: &[String], velocities: &[f64], radius: f64) -> [f64; 4] {
    [
        "front_left_wheel_joint",
        "front_right_wheel_joint",
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
    ]
    .map(|joint| {
        names
            .iter()
            .zip(velocities)
            .rev() // the last one wins, as a dict's
            .find(|(n, _)| n.as_str() == joint)
            .map_or(f64::NAN, |(_, v)| v * radius)
    })
}

/// The odometry's twist covariance: the backend's 36 numbers, nearly certain in x, y and
/// yaw while the wheels read standing still (vehicle.py `standstill_covariance`).
#[must_use]
pub fn twist_covariance(speed: f64, speed_variance: f64) -> [f64; 36] {
    let mut cov = [0.0; 36];
    cov[0] = speed_variance;
    cov[7] = 1e-4;
    cov[14] = 1e3;
    cov[21] = 1e3;
    cov[28] = 1e3;
    cov[35] = 0.02;
    if speed.is_finite() && speed.abs() < STANDSTILL_SPEED {
        for i in [0, 7, 35] {
            cov[i] = STANDSTILL_VARIANCE;
        }
    }
    cov
}

/// `vehicle.yaml`'s `brake:` section, as the adaptive brake's limits.
#[derive(Debug, Deserialize)]
struct VehicleFile {
    #[serde(default)]
    brake: Option<BrakeSection>,
}

#[derive(Debug, Deserialize)]
struct BrakeSection {
    released: f64,
    touch: f64,
    full: f64,
    safe_max: f64,
    max_hold_time: f64,
}

/// The brake's limits from a `vehicle.yaml` (none there: the firmware's defaults).
///
/// # Errors
///
/// The file can't be read or isn't the YAML expected, or its limits don't make sense.
pub fn brake_limits(path: &Path) -> Result<BrakeLimits, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let file: VehicleFile =
        serde_saphyr::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    match file.brake {
        None => Ok(BrakeLimits::default()),
        Some(b) => BrakeLimits::new(b.released, b.touch, b.full, b.safe_max, b.max_hold_time)
            .map_err(|e| format!("{} brake: {e}", path.display())),
    }
}

/// The adaptive brake for the empty car with these numbers (it finds the load out).
#[must_use]
pub fn adaptive_brake(cfg: &ActuatorConfig, limits: BrakeLimits) -> AdaptiveBrake {
    AdaptiveBrake::new(
        adaptive_brake::CarModel {
            max_brake: cfg.max_brake,
            brake_lag: cfg.brake_lag,
            brake_dead_time: cfg.brake_dead_time,
            drag: cfg.drag,
            throttle_dead_time: cfg.throttle_dead_time,
            throttle_lag: cfg.throttle_lag,
        },
        limits,
        adaptive_brake::Tuning::default(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fault::{Actuator, ActuatorMode};

    fn near(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn overrides_take_commas_or_spaces_and_change_only_what_is_named() {
        assert_eq!(
            parse_overrides("throttle_lag=0.3,drag=0.2 brake_dead_time=0.06").unwrap(),
            [
                ("throttle_lag", 0.3),
                ("drag", 0.2),
                ("brake_dead_time", 0.06)
            ]
        );
        assert!(parse_overrides("").unwrap().is_empty());
        let base = ActuatorConfig::default();
        let car = overridden(base, "throttle_lag=0.3,steer_dead_time=0.08").unwrap();
        assert_eq!((car.throttle_lag, car.steer_dead_time), (0.3, 0.08));
        assert_eq!(
            (car.max_accel, car.wheelbase),
            (base.max_accel, base.wheelbase)
        );
        assert_eq!(
            parse_overrides("steer_offset=-0.01").unwrap(),
            [("steer_offset", -0.01)]
        );
    }

    #[test]
    fn overrides_refuse_what_they_cannot_take() {
        for bad in [
            "throttle_lag",
            "wheelbase=2",
            "nonsense=1",
            "drag=fast",
            "drag=-0.1",
        ] {
            assert!(parse_overrides(bad).is_err(), "{bad}");
        }
        for key in ["wheelbase", "mass", "payload", "max_steering"] {
            assert!(!OVERRIDE_KEYS.contains(&key));
        }
    }

    #[test]
    fn lags_scale_and_refuse_nonsense() {
        let car = lags_scaled(ActuatorConfig::default(), 2.0).unwrap();
        assert!(near(car.throttle_lag, 0.2, 1e-12) && near(car.steer_lag, 0.2, 1e-12));
        assert!(lags_scaled(ActuatorConfig::default(), 0.0).is_err());
        assert!(lags_scaled(ActuatorConfig::default(), 11.0).is_err());
    }

    #[test]
    fn on_stands_the_motor_moves_only_the_free_wheel_mass() {
        let cfg = ActuatorConfig {
            payload: 90.0,
            ..ActuatorConfig::default()
        };
        let free = free_wheels(cfg, FREE_WHEEL_MASS);
        assert!(near(free.share(), cfg.mass / FREE_WHEEL_MASS, 1e-12));
        assert!(check_free_wheel_mass(0.0).is_err() && check_free_wheel_mass(f64::NAN).is_err());
        assert!(check_free_wheel_mass(20.0).is_ok());
    }

    #[test]
    fn free_wheels_spin_up_far_faster_at_the_same_throttle() {
        let push = Pedals {
            throttle: 0.3,
            ..Pedals::default()
        };
        let mut ground = Actuators::new(ActuatorConfig::default(), SpeedLoopProfile::Default);
        let mut stands = Actuators::new(
            free_wheels(ActuatorConfig::default(), FREE_WHEEL_MASS),
            SpeedLoopProfile::Default,
        );
        for _ in 0..50 {
            ground.drive(push, 0.0, 0.02).unwrap();
            stands.drive(push, 0.0, 0.02).unwrap();
        }
        assert!(stands.speed() > 5.0 * ground.speed());
    }

    #[test]
    fn the_speed_loop_settles_on_the_target() {
        let mut car = Actuators::new(ActuatorConfig::default(), SpeedLoopProfile::Default);
        let mut f = ActuatorFaults::default();
        let mut s = None;
        for _ in 0..1500 {
            s = Some(car.step(1.0, 0.0, 0.02, &mut f).unwrap());
        }
        assert!(near(s.unwrap().speed, 1.0, 0.05));
    }

    #[test]
    fn a_dead_brake_lets_the_car_roll_on() {
        let roll = |faults: &mut ActuatorFaults| {
            let mut car = Actuators::new(ActuatorConfig::default(), SpeedLoopProfile::Default);
            car.set_speed(1.0);
            let mut s = None;
            for _ in 0..300 {
                s = Some(car.step(0.0, 0.0, 0.01, faults).unwrap());
            }
            s.unwrap()
        };
        let healthy = roll(&mut ActuatorFaults::default());
        let mut dead = ActuatorFaults::default();
        dead.switch(Actuator::Brake, ActuatorMode::Dead);
        let dead = roll(&mut dead);
        assert!(healthy.speed < 0.05 && 0.05 < dead.speed);
        assert!(dead.brake_command > 0.0 && dead.brake == 0.0); // asked, never given
    }

    #[test]
    fn the_adaptive_brake_brakes_a_loaded_car_harder() {
        let stop = |adaptive: bool| {
            let cfg = ActuatorConfig {
                payload: 180.0,
                ..ActuatorConfig::default()
            };
            let mut car = Actuators::new(cfg, SpeedLoopProfile::Default);
            if adaptive {
                car.brake_loop = Some(adaptive_brake(
                    &ActuatorConfig::default(),
                    BrakeLimits::default(),
                ));
            }
            car.set_speed(2.0);
            let mut f = ActuatorFaults::default();
            let mut travelled = 0.0;
            for _ in 0..1000 {
                travelled += car.step(0.0, 0.0, 0.01, &mut f).unwrap().speed * 0.01;
            }
            travelled
        };
        assert!(stop(true) < stop(false));
    }

    #[test]
    fn ideal_keeps_the_old_limits_and_steers_at_once() {
        let mut car = Ideal::new(0.5);
        let s = car.step(5.0, 0.9, 0.1).unwrap();
        assert!(near(s.speed, 0.15, 1e-12) && s.steering == 0.5 && s.throttle.is_nan());
        assert!(car.step(0.0, 0.0, 0.0).is_err());
    }

    #[test]
    fn the_turn_rate_is_the_bicycles() {
        assert_eq!(turn_rate(0.0, 0.3, 1.57), 0.0);
        assert_eq!(turn_rate(2.0, 0.0, 1.57), 0.0);
        let r = turn_rate(2.0, 0.3, 1.57);
        assert!(near(r, 2.0 * 0.3f64.tan() / 1.57, 1e-12));
        assert!(near(turn_rate(-2.0, 0.3, 1.57), -r, 1e-12));
    }

    #[test]
    fn wheel_speeds_are_spin_times_radius_and_nan_where_missing() {
        let names: Vec<String> = ["rear_left_wheel_joint", "front_left_wheel_joint", "x"]
            .map(String::from)
            .to_vec();
        let [fl, fr, rl, rr] = ground_speeds(&names, &[10.0, 4.0, 1.0], 0.15);
        assert!(near(fl, 0.6, 1e-12) && near(rl, 1.5, 1e-12));
        assert!(fr.is_nan() && rr.is_nan());
        assert!(ground_speeds(&names, &[], 0.15).iter().all(|v| v.is_nan()));
    }

    #[test]
    fn a_standing_car_is_known_to_stand() {
        let moving = twist_covariance(1.0, 0.01);
        assert_eq!((moving[0], moving[7], moving[35]), (0.01, 1e-4, 0.02));
        let still = twist_covariance(0.0, 0.01);
        assert_eq!((still[0], still[7], still[35]), (1e-6, 1e-6, 1e-6));
        assert_eq!(twist_covariance(f64::NAN, 0.01)[0], 0.01);
    }

    #[test]
    fn vehicle_yamls_brake_limits_are_read() {
        let path = Path::new(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../../bringup/aav_description/config/vehicle.yaml"
        ));
        let limits = brake_limits(path).unwrap();
        assert_eq!(limits, BrakeLimits::default());
        assert!(ActuatorConfig::from_vehicle_yaml(path).is_ok());
    }
}
