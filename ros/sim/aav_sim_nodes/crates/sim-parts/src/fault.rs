//! Faults on purpose, in Ravensim: what a broken sensor or actuator does instead.
//!
//! Set one while the sim runs: `pixi run sim-fault gps stop` (`ros2 param set /sim_gps
//! fault.gps stop`); `ok` puts it back.
//!
//! | Mode | What goes out | Stands for, on the car |
//! |---|---|---|
//! | ok | the message as it came | |
//! | stop | nothing | a cable pulled, a driver crashed, a GPS under a bridge |
//! | freeze | the last good message again, with fresh stamps | a driver stuck in a loop: it looks alive |
//! | nan | NaN in every number | a driver that parsed garbage |
//! | jump | the GPS only: [`JUMP_NORTH`] m north, and there it stays | a bad multipath fix |
//! | drift | the GPS only: north at [`DRIFT_RATE`] m/s up to [`DRIFT_MAX`] m, then held | multipath near buildings: never silent, the fix still says it is good |
//!
//! The actuators' (TODO 159), between the speed loop and the car: a stuck steering
//! actuator or throttle holds what it was asked when it failed; a weak brake gives
//! [`WEAK_BRAKE`] of what is asked, a dead one none.

use std::fmt;
use std::str::FromStr;

/// m: how far north a GPS `jump` moves the fix.
pub const JUMP_NORTH: f64 = 20.0;
/// m: the most a GPS `drift` slides.
pub const DRIFT_MAX: f64 = 5.0;
/// m/s: a GPS `drift`'s speed, under the watchdog's 0.15 m/s wheels-against-GPS check.
pub const DRIFT_RATE: f64 = DRIFT_MAX / 60.0;
/// m of latitude a degree, on a 6371 km Earth.
pub const METRES_PER_DEGREE: f64 = 111_195.0;
/// The share of the asked brake a weak brake gives.
pub const WEAK_BRAKE: f64 = 0.3;

/// A sensor that can fail on purpose.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sensor {
    /// `/sensors/gps/fix` (`sim_gps`).
    Gps,
    /// `/sensors/imu/data_raw` (`sim_imu`).
    Imu,
    /// The wheels: `/vehicle/odom` and `/vehicle/wheels` (`sim_adapter`).
    Odom,
    /// `/sensors/radar/points` (`sim_radar`).
    Radar,
    /// The front left camera's picture (`sim_camera_relay`).
    Camera,
    /// `/sensors/lidar/points` (`sim_lidar_relay`).
    Lidar,
}

impl Sensor {
    /// Every sensor, in the order the messages list them.
    pub const ALL: [Sensor; 6] = [
        Sensor::Gps,
        Sensor::Imu,
        Sensor::Odom,
        Sensor::Radar,
        Sensor::Camera,
        Sensor::Lidar,
    ];

    /// Its name, as in `fault.<name>`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Sensor::Gps => "gps",
            Sensor::Imu => "imu",
            Sensor::Odom => "odom",
            Sensor::Radar => "radar",
            Sensor::Camera => "camera",
            Sensor::Lidar => "lidar",
        }
    }

    /// The faults it can have.
    #[must_use]
    pub fn modes(self) -> &'static [Mode] {
        use Mode::{Drift, Freeze, Jump, Nan, Ok, Stop};
        match self {
            Sensor::Gps => &[Ok, Stop, Freeze, Nan, Jump, Drift],
            Sensor::Imu | Sensor::Odom => &[Ok, Stop, Freeze, Nan],
            Sensor::Radar | Sensor::Camera | Sensor::Lidar => &[Ok, Stop, Freeze],
        }
    }

    /// The node that passes it on, and so takes its `fault.<sensor>` parameter.
    #[must_use]
    pub fn node(self) -> &'static str {
        match self {
            Sensor::Gps => "sim_gps",
            Sensor::Imu => "sim_imu",
            Sensor::Odom => "sim_adapter",
            Sensor::Radar => "sim_radar",
            Sensor::Camera => "sim_camera_relay",
            Sensor::Lidar => "sim_lidar_relay",
        }
    }

    /// The mode named `text`, if this sensor can have it; else why not (the Python's words).
    ///
    /// # Errors
    ///
    /// The mode isn't one of [`Sensor::modes`].
    pub fn check(self, text: &str) -> Result<Mode, String> {
        match text.parse::<Mode>() {
            Ok(mode) if self.modes().contains(&mode) => Ok(mode),
            _ => Err(format!(
                "{} has no '{text}' fault: pick one of {}",
                self.name(),
                join(self.modes())
            )),
        }
    }
}

impl FromStr for Sensor {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Sensor::ALL
            .into_iter()
            .find(|sensor| sensor.name() == s)
            .ok_or_else(|| {
                let names: Vec<_> = Sensor::ALL.iter().map(|s| s.name()).collect();
                format!("no sensor '{s}': pick one of {}", names.join(", "))
            })
    }
}

/// What a faulty sensor does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Passed on as it came.
    Ok,
    /// Nothing sent.
    Stop,
    /// The last good message again.
    Freeze,
    /// NaN in every number.
    Nan,
    /// The GPS [`JUMP_NORTH`] m north.
    Jump,
    /// The GPS sliding north.
    Drift,
}

impl Mode {
    /// Its name, as set on the parameter.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Mode::Ok => "ok",
            Mode::Stop => "stop",
            Mode::Freeze => "freeze",
            Mode::Nan => "nan",
            Mode::Jump => "jump",
            Mode::Drift => "drift",
        }
    }
}

impl fmt::Display for Mode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

impl FromStr for Mode {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        [
            Mode::Ok,
            Mode::Stop,
            Mode::Freeze,
            Mode::Nan,
            Mode::Jump,
            Mode::Drift,
        ]
        .into_iter()
        .find(|m| m.name() == s)
        .ok_or_else(|| format!("no fault '{s}'"))
    }
}

fn join(modes: &[Mode]) -> String {
    modes
        .iter()
        .map(|m| m.name())
        .collect::<Vec<_>>()
        .join(", ")
}

/// The latitude `metres` further north.
#[must_use]
pub fn jumped(latitude: f64, metres: f64) -> f64 {
    latitude + metres / METRES_PER_DEGREE
}

/// How far north (m) a drift has slid `seconds` after it began.
#[must_use]
pub fn drifted(seconds: f64) -> f64 {
    DRIFT_MAX.min(DRIFT_RATE * seconds.max(0.0))
}

/// How a faulty message is changed: the caller knows its type.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Change {
    /// Every number NaN.
    Nan,
    /// [`JUMP_NORTH`] m north.
    Jump,
    /// This many metres north ([`drifted`]).
    Drift(f64),
}

/// One sensor's fault: decides what goes out in place of each message.
#[derive(Debug, Clone)]
pub struct Fault<T> {
    sensor: Sensor,
    mode: Mode,
    /// The last message passed on while ok: what freeze repeats.
    held: Option<T>,
    /// drift: when it began (the first message's time after it was set).
    since: Option<f64>,
}

impl<T: Clone> Fault<T> {
    /// A sensor with no fault.
    #[must_use]
    pub fn new(sensor: Sensor) -> Self {
        Fault {
            sensor,
            mode: Mode::Ok,
            held: None,
            since: None,
        }
    }

    /// The fault now.
    #[must_use]
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Set the fault (a drift starts again from where the fix is).
    ///
    /// # Errors
    ///
    /// This sensor can't have that fault.
    pub fn switch(&mut self, mode: Mode) -> Result<(), String> {
        self.sensor.check(mode.name())?;
        self.mode = mode;
        self.since = None;
        Ok(())
    }

    /// What to send for `msg` (None: nothing). `now` (s, the message's own time) times a
    /// drift from its first message; `change` changes a message for nan, jump and drift.
    /// A frozen message comes back as it was held: the caller stamps it fresh.
    pub fn apply(&mut self, msg: T, now: f64, change: impl FnOnce(&mut T, Change)) -> Option<T> {
        match self.mode {
            Mode::Ok => {
                self.held = Some(msg.clone());
                Some(msg)
            }
            Mode::Stop => None,
            Mode::Freeze => self.held.clone(),
            Mode::Nan | Mode::Jump | Mode::Drift => {
                let mut out = msg;
                let how = match self.mode {
                    Mode::Nan => Change::Nan,
                    Mode::Jump => Change::Jump,
                    _ => Change::Drift(drifted(now - *self.since.get_or_insert(now))),
                };
                change(&mut out, how);
                Some(out)
            }
        }
    }
}

/// An actuator that can fail on purpose (`sim_adapter`, the actuator model only).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Actuator {
    /// The steering actuator: ok, stuck.
    Steer,
    /// The throttle: ok, stuck.
    Throttle,
    /// The brake actuator: ok, weak, dead.
    Brake,
}

impl Actuator {
    /// Every actuator.
    pub const ALL: [Actuator; 3] = [Actuator::Steer, Actuator::Throttle, Actuator::Brake];

    /// Its name, as in `fault.<name>`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Actuator::Steer => "steer",
            Actuator::Throttle => "throttle",
            Actuator::Brake => "brake",
        }
    }

    fn modes(self) -> &'static [&'static str] {
        match self {
            Actuator::Steer | Actuator::Throttle => &["ok", "stuck"],
            Actuator::Brake => &["ok", "weak", "dead"],
        }
    }

    /// The fault named `text`, if this actuator can have it; else why not.
    ///
    /// # Errors
    ///
    /// The actuator has no such fault.
    pub fn check(self, text: &str) -> Result<ActuatorMode, String> {
        let mode = match text {
            "ok" => Some(ActuatorMode::Ok),
            "stuck" => Some(ActuatorMode::Stuck),
            "weak" => Some(ActuatorMode::Weak),
            "dead" => Some(ActuatorMode::Dead),
            _ => None,
        };
        match mode {
            Some(m) if self.modes().contains(&text) => Ok(m),
            _ => Err(format!(
                "{} has no '{text}' fault: pick one of {}",
                self.name(),
                self.modes().join(", ")
            )),
        }
    }
}

impl FromStr for Actuator {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Actuator::ALL
            .into_iter()
            .find(|a| a.name() == s)
            .ok_or_else(|| format!("no actuator '{s}': pick one of steer, throttle, brake"))
    }
}

/// What a faulty actuator does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActuatorMode {
    /// As asked.
    Ok,
    /// Holds what it was asked when it failed.
    Stuck,
    /// The brake: [`WEAK_BRAKE`] of what is asked.
    Weak,
    /// The brake: none.
    Dead,
}

impl ActuatorMode {
    /// Its name, as `fault.<actuator>` takes it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            ActuatorMode::Ok => "ok",
            ActuatorMode::Stuck => "stuck",
            ActuatorMode::Weak => "weak",
            ActuatorMode::Dead => "dead",
        }
    }
}

/// What a speed loop or a firmware asks of the pedals.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pedals {
    /// 0..1.
    pub throttle: f64,
    /// 0..1.
    pub brake: f64,
    /// The gear: true backwards.
    pub reverse: bool,
}

/// The actuators' faults on purpose: what reaches the car in place of the asked pedals.
#[derive(Debug, Clone)]
pub struct ActuatorFaults {
    steer: ActuatorMode,
    throttle: ActuatorMode,
    brake: ActuatorMode,
    held_steer: Option<f64>,
    held_throttle: Option<f64>,
}

impl Default for ActuatorFaults {
    fn default() -> Self {
        ActuatorFaults {
            steer: ActuatorMode::Ok,
            throttle: ActuatorMode::Ok,
            brake: ActuatorMode::Ok,
            held_steer: None,
            held_throttle: None,
        }
    }
}

impl ActuatorFaults {
    /// Set one actuator's fault; a stuck one holds from the next [`ActuatorFaults::apply`].
    pub fn switch(&mut self, actuator: Actuator, mode: ActuatorMode) {
        match actuator {
            Actuator::Steer => {
                self.steer = mode;
                self.held_steer = None;
            }
            Actuator::Throttle => {
                self.throttle = mode;
                self.held_throttle = None;
            }
            Actuator::Brake => self.brake = mode,
        }
    }

    /// Whether every actuator is healthy.
    #[must_use]
    pub fn all_ok(&self) -> bool {
        [self.steer, self.throttle, self.brake]
            .iter()
            .all(|m| *m == ActuatorMode::Ok)
    }

    /// The pedals and steering target as the faulty actuators give them.
    pub fn apply(&mut self, mut pedals: Pedals, mut steer: f64) -> (Pedals, f64) {
        if self.steer == ActuatorMode::Stuck {
            steer = *self.held_steer.get_or_insert(steer);
        }
        if self.throttle == ActuatorMode::Stuck {
            pedals.throttle = *self.held_throttle.get_or_insert(pedals.throttle);
        }
        match self.brake {
            ActuatorMode::Weak => pedals.brake *= WEAK_BRAKE,
            ActuatorMode::Dead => pedals.brake = 0.0,
            _ => {}
        }
        (pedals, steer)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, PartialEq)]
    struct Reading {
        value: f64,
        stamp: u32,
    }

    fn reading(value: f64) -> Reading {
        Reading { value, stamp: 0 }
    }

    fn change(m: &mut Reading, how: Change) {
        match how {
            Change::Nan => m.value = f64::NAN,
            Change::Jump => m.value = jumped(m.value, JUMP_NORTH),
            Change::Drift(metres) => m.value = jumped(m.value, metres),
        }
    }

    #[test]
    fn ok_passes_on_and_stop_sends_nothing() {
        let mut f = Fault::new(Sensor::Imu);
        assert_eq!(f.apply(reading(1.0), 0.0, change), Some(reading(1.0)));
        f.switch(Mode::Stop).unwrap();
        assert_eq!(f.apply(reading(2.0), 0.0, change), None);
    }

    #[test]
    fn freeze_repeats_the_last_good_message() {
        let mut f = Fault::new(Sensor::Odom);
        f.apply(reading(1.0), 0.0, change);
        f.switch(Mode::Freeze).unwrap();
        let out = f.apply(reading(2.0), 0.0, change).unwrap();
        assert!((out.value - 1.0).abs() < 1e-12);
        // The node restamps its copy: the held one stays as it was.
        let restamped = Reading { stamp: 99, ..out };
        assert_eq!(restamped.stamp, 99);
        assert_eq!(f.apply(reading(3.0), 0.0, change).unwrap().stamp, 0);
    }

    #[test]
    fn freeze_before_anything_sends_nothing() {
        let mut f = Fault::new(Sensor::Camera);
        f.switch(Mode::Freeze).unwrap();
        assert_eq!(f.apply(reading(1.0), 0.0, change), None);
    }

    #[test]
    fn nan_and_jump_change_the_message() {
        let mut f = Fault::new(Sensor::Gps);
        f.switch(Mode::Nan).unwrap();
        assert!(f.apply(reading(45.0), 0.0, change).unwrap().value.is_nan());
        f.switch(Mode::Jump).unwrap();
        let out = f.apply(reading(45.0), 0.0, change).unwrap();
        assert!(((out.value - 45.0) * METRES_PER_DEGREE - JUMP_NORTH).abs() < 1e-6);
    }

    #[test]
    fn drift_slides_north_slowly_then_stays_and_restarts_when_set_again() {
        let north = |r: Reading| (r.value - 45.0) * METRES_PER_DEGREE;
        let mut f = Fault::new(Sensor::Gps);
        f.switch(Mode::Drift).unwrap();
        assert!(north(f.apply(reading(45.0), 100.0, change).unwrap()).abs() < 1e-6);
        assert!((north(f.apply(reading(45.0), 130.0, change).unwrap()) - 2.5).abs() < 1e-6);
        assert!((north(f.apply(reading(45.0), 400.0, change).unwrap()) - DRIFT_MAX).abs() < 1e-6);
        const { assert!(DRIFT_RATE < 0.15) };
        f.switch(Mode::Drift).unwrap();
        assert!(north(f.apply(reading(45.0), 500.0, change).unwrap()).abs() < 1e-6);
    }

    #[test]
    fn each_sensor_has_only_its_own_faults() {
        assert_eq!(Sensor::Gps.check("jump"), Ok(Mode::Jump));
        assert!(Sensor::Imu.check("jump").unwrap_err().contains("no"));
        assert!(Sensor::Imu.check("drift").is_err());
        assert!("sonar".parse::<Sensor>().unwrap_err().contains("no sensor"));
        assert!(Fault::<Reading>::new(Sensor::Radar)
            .switch(Mode::Nan)
            .is_err());
        assert!(Sensor::Lidar.check("stop").is_ok() && Sensor::Lidar.check("freeze").is_ok());
        assert!(Sensor::Lidar.check("nan").is_err());
    }

    #[test]
    fn every_sensor_has_one_node_for_its_fault() {
        let mut nodes: Vec<_> = Sensor::ALL.iter().map(|s| s.node()).collect();
        nodes.sort_unstable();
        nodes.dedup();
        assert_eq!(nodes.len(), Sensor::ALL.len());
        assert_eq!(Sensor::Odom.node(), "sim_adapter");
    }

    #[test]
    fn a_stuck_steering_actuator_holds_the_angle_it_had() {
        let mut f = ActuatorFaults::default();
        let d = Pedals {
            throttle: 0.2,
            ..Pedals::default()
        };
        assert_eq!(f.apply(d, 0.1), (d, 0.1));
        f.switch(Actuator::Steer, ActuatorMode::Stuck);
        assert_eq!(f.apply(d, 0.1).1, 0.1);
        assert_eq!(f.apply(d, -0.4).1, 0.1);
        f.switch(Actuator::Steer, ActuatorMode::Ok);
        assert_eq!(f.apply(d, -0.4).1, -0.4);
    }

    #[test]
    fn a_stuck_throttle_keeps_pushing_while_the_brake_still_works() {
        let mut f = ActuatorFaults::default();
        f.switch(Actuator::Throttle, ActuatorMode::Stuck);
        f.apply(
            Pedals {
                throttle: 0.3,
                ..Pedals::default()
            },
            0.0,
        );
        let (out, _) = f.apply(
            Pedals {
                brake: 0.8,
                ..Pedals::default()
            },
            0.0,
        );
        assert_eq!((out.throttle, out.brake), (0.3, 0.8));
    }

    #[test]
    fn a_weak_brake_gives_a_share_and_a_dead_one_none() {
        let mut f = ActuatorFaults::default();
        let d = Pedals {
            brake: 1.0,
            ..Pedals::default()
        };
        f.switch(Actuator::Brake, ActuatorMode::Weak);
        assert!((f.apply(d, 0.0).0.brake - WEAK_BRAKE).abs() < 1e-12);
        f.switch(Actuator::Brake, ActuatorMode::Dead);
        assert_eq!(f.apply(d, 0.0).0.brake, 0.0);
        assert!(Actuator::Brake.check("stuck").is_err());
        assert!("gear"
            .parse::<Actuator>()
            .unwrap_err()
            .contains("no actuator"));
        assert!(Actuator::Steer.check("weak").is_err());
    }
}
