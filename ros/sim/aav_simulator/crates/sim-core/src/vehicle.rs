//! The vehicle a Ravensim moves: one of a few kinds, read from the car file's `physics:`
//! (RavenBody, `docs/designs/2026-12-15_raven-body.md`, section 2, DQ3).
//!
//! | Kind | `physics:` | Moves | Its command |
//! |---|---|---|---|
//! | [`Vehicle::Car`] | `car_model` | our car in the plane: the car model (the MPC's), behind [`CarModel`] | a twist from `sim_adapter`, or the actuators' demands |
//! | [`Vehicle::DiffDrive`] | `diff_drive` | a two-wheeled robot from a URDF ([`crate::diff_drive`]) | a twist (`/control/sim/cmd_vel`) |
//!
//! No new trait: the car model's [`CarModel`] stays the vehicle interface, and each kind is a
//! variant here (an enum, not an associated command type, so the loop holds any of them).
//! Bodies with no command (walkers, cones) are `peer-core`'s `BodyPhysics`, not vehicles.

use std::fmt;
use std::str::FromStr;

use crate::car::CarModel;
use crate::diff_drive::DiffDrive;

/// The car file's `physics:`: which kind of vehicle a Ravensim moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Physics {
    /// Our car: the measured car model (the default).
    #[default]
    CarModel,
    /// A two-wheeled robot (a URDF's body).
    DiffDrive,
}

impl Physics {
    /// The car file's word.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Physics::CarModel => "car_model",
            Physics::DiffDrive => "diff_drive",
        }
    }
}

impl fmt::Display for Physics {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// `physics:` named no kind we have.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnknownPhysics(pub String);

impl fmt::Display for UnknownPhysics {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "physics: {}: car_model or diff_drive", self.0)
    }
}

impl std::error::Error for UnknownPhysics {}

impl FromStr for Physics {
    type Err = UnknownPhysics;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim() {
            "car_model" | "" => Ok(Physics::CarModel),
            "diff_drive" => Ok(Physics::DiffDrive),
            other => Err(UnknownPhysics(other.to_owned())),
        }
    }
}

/// The vehicle in a Ravensim.
pub enum Vehicle {
    /// Our car, or any planar car model behind [`CarModel`].
    Car(Box<dyn CarModel>),
    /// A two-wheeled robot.
    DiffDrive(DiffDrive),
}

impl Vehicle {
    /// Its kind, as the car file says it.
    #[must_use]
    pub fn physics(&self) -> Physics {
        match self {
            Vehicle::Car(_) => Physics::CarModel,
            Vehicle::DiffDrive(_) => Physics::DiffDrive,
        }
    }

    /// Its motion in the plane, as the loop steps it.
    #[must_use]
    pub fn model(&self) -> &dyn CarModel {
        match self {
            Vehicle::Car(car) => car.as_ref(),
            Vehicle::DiffDrive(robot) => robot,
        }
    }

    /// The same, to step it.
    pub fn model_mut(&mut self) -> &mut dyn CarModel {
        match self {
            Vehicle::Car(car) => car.as_mut(),
            Vehicle::DiffDrive(robot) => robot,
        }
    }
}

impl fmt::Debug for Vehicle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Vehicle").field(&self.physics()).finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::car::TwistFollower;

    #[test]
    fn physics_reads_the_car_files_word() {
        assert_eq!("car_model".parse(), Ok(Physics::CarModel));
        assert_eq!(" diff_drive".parse(), Ok(Physics::DiffDrive));
        assert_eq!("".parse(), Ok(Physics::CarModel));
        assert_eq!(
            "rocket".parse::<Physics>(),
            Err(UnknownPhysics("rocket".into()))
        );
        assert_eq!(Physics::default().to_string(), "car_model");
    }

    #[test]
    fn a_car_is_its_car_model() {
        let v = Vehicle::Car(Box::new(TwistFollower::new(1.561, 0.5)));
        assert_eq!(v.physics(), Physics::CarModel);
        assert_eq!(v.model().state().speed, 0.0);
    }
}
