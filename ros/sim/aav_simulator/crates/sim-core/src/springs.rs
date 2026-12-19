//! The body on springs in the loop (`body_springs:=true`, off by default): the sensors
//! ride the sprung body, not `base_link` on the ground.
//!
//! The car model still moves `base_link` in the plane (the MPC's model). Over it the body
//! pitches, rolls and heaves on its suspension, and a sensor's mast swings on the body.
//! The maths is `car-model`'s `springs.rs` (feature `shared`, [`CarSprings`]); the loop
//! sees only a [`Suspension`], so the stands model and the sim parts never build it.
//!
//! ```text
//!   world ─ base_link (the ground, the truth) ─ body() (the springs) ─ carrier(link) ─ mount ─ sensor
//! ```
//!
//! Without springs the loop never composes these poses, so today's streams stay bit for
//! bit (`tests/plain_streams.rs`).

use crate::math::Pose;

/// What pushes the body this step (m/s²).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Ride {
    /// + forward: the car's forward acceleration.
    pub accel: f64,
    /// + left: the turn's pull, speed × yaw rate.
    pub lateral: f64,
    /// + up: how the ground under `base_link` speeds up and down (a kerb, a slope's start).
    pub vertical: f64,
}

/// A body on springs over `base_link`.
pub trait Suspension: Send + std::fmt::Debug {
    /// One step of `dt` s under `ride`.
    fn step(&mut self, ride: Ride, dt: f64);

    /// The sprung body in `base_link`: tilted and lifted off its rest.
    fn body(&self) -> Pose;

    /// Where a sensor's mount is bolted, in `base_link`: the body, and the mast's swing
    /// if `link` (`vehicle.yaml`'s, `lidar_link`) has one. The sensor is then this, then
    /// its mount (`mount`, in `base_link` at rest).
    fn carrier(&self, link: &str, mount: &Pose) -> Pose;
}

/// A rotation of `roll` and `pitch` (rad) about `pivot`, lifted `heave` (m).
#[must_use]
pub fn tilt_about(pivot: crate::math::Vec3, roll: f64, pitch: f64, heave: f64) -> Pose {
    let turn = Pose::new(
        crate::math::Vec3::ZERO,
        crate::math::Rot3::from_rpy(roll, pitch, 0.0),
    );
    let to = Pose::new(
        pivot + crate::math::Vec3::new(0.0, 0.0, heave),
        crate::math::Rot3::IDENTITY,
    );
    let back = Pose::new(-pivot, crate::math::Rot3::IDENTITY);
    to.then(&turn).then(&back)
}

/// `car-model`'s body on springs as the loop's [`Suspension`]: the body pitches about its
/// pitch centre and rolls about its roll axis (`vehicle.yaml`; else the centre of mass); a mast swings about its foot, `length` m under its sensor.
#[cfg(feature = "shared")]
#[derive(Debug, Clone)]
pub struct CarSprings(pub car_model::springs::BodySprings);

#[cfg(feature = "shared")]
impl CarSprings {
    /// From `vehicle.yaml`'s `body_springs:` and centre of mass.
    ///
    /// # Errors
    ///
    /// The file can't be read, or isn't as expected.
    pub fn from_vehicle_yaml(
        path: impl AsRef<std::path::Path>,
    ) -> Result<Self, car_model::ConfigError> {
        let config = car_model::springs::BodySpringsConfig::from_vehicle_yaml(path)?;
        Ok(CarSprings(car_model::springs::BodySprings::new(config)))
    }

    /// The pitch centre and a point on the roll axis (`vehicle.yaml`'s pivots, else the
    /// centre of mass).
    fn pivots(&self) -> (crate::math::Vec3, crate::math::Vec3) {
        let p = self.0.config().pivots();
        (
            crate::math::Vec3::new(p.pitch_x, 0.0, p.pitch_z),
            crate::math::Vec3::new(0.0, 0.0, p.roll_z),
        )
    }
}

#[cfg(feature = "shared")]
impl Suspension for CarSprings {
    fn step(&mut self, ride: Ride, dt: f64) {
        self.0.step(
            car_model::springs::Ride {
                accel: ride.accel,
                lateral: ride.lateral,
                vertical: ride.vertical,
            },
            dt,
        );
    }

    fn body(&self) -> Pose {
        let s = self.0.body();
        let (pitch_centre, roll_axis) = self.pivots();
        // Roll about the roll axis first, then pitch about the pitch centre, then lift.
        tilt_about(pitch_centre, 0.0, s.pitch, s.heave)
            .then(&tilt_about(roll_axis, s.roll, 0.0, 0.0))
    }

    fn carrier(&self, link: &str, mount: &Pose) -> Pose {
        let body = self.body();
        match self.0.mount(link) {
            Some((swing, length)) => {
                let foot = mount.position - crate::math::Vec3::new(0.0, 0.0, length);
                body.then(&tilt_about(foot, swing.roll, swing.pitch, 0.0))
            }
            None => body,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    #[test]
    fn a_tilt_keeps_its_pivot_and_dips_the_nose() {
        let pivot = Vec3::new(0.7, 0.0, 0.55);
        let t = tilt_about(pivot, 0.0, 0.05, 0.0);
        assert!((t.apply(pivot) - pivot).length() < 1e-12);
        // + pitch is nose down: a point ahead of the pivot goes down.
        assert!(t.apply(Vec3::new(1.7, 0.0, 0.55)).z < 0.55);
        // + roll is left side up.
        let r = tilt_about(pivot, 0.05, 0.0, 0.0);
        assert!(r.apply(Vec3::new(0.7, 0.5, 0.55)).z > 0.55);
        let h = tilt_about(pivot, 0.0, 0.0, 0.02);
        assert!((h.apply(Vec3::ZERO).z - 0.02).abs() < 1e-12);
    }
}
