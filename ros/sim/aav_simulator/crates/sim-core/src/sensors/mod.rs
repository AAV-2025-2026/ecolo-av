//! Sensor components: each sensor's own noise model, rate, mount error and seed (physics
//! and sensor parts, step 1; `docs/designs/2026-12-06_physics-and-sensor-parts.md`,
//! sections 5 and 6).
//!
//! | Profile | What the sensors add |
//! |---|---|
//! | [`NoiseProfile::Plain`] (`sensor_noise:=plain`, the default; the stands model always) | today's white noise ([`crate::sim::SensorNoise`]), today's code path, today's streams bit-for-bit |
//! | [`NoiseProfile::Measured`] (`sensor_noise:=measured`) | each component's model ([`imu::ImuModel`]; [`gps::GpsModel`] since step 2; the lidar's and radar's [`RayComponent`] and the wheels' [`wheels::WheelModel`] since step 3, RavenBody step 4), its rate, its own seed ([`crate::noise::component_seed`]) |
//!
//! Units: a model's numbers are densities (per √Hz), as a datasheet or an Allan deviation
//! gives them; a reading's spread is `density / sqrt(dt)`. The GPS's are per fix (m), as
//! a receiver's datasheet gives them.

pub mod gps;
pub mod imu;
pub mod wheels;

use std::fmt;
use std::str::FromStr;

use crate::lidar::{Dropout, LidarSpec};
use crate::math::Pose;

/// `sensor_noise:=`: how the simulated sensors are noisy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NoiseProfile {
    /// Today's white noise, today's streams (the default).
    #[default]
    Plain,
    /// Each sensor component's own model, rate and seed.
    Measured,
}

impl NoiseProfile {
    /// The switch's word.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            NoiseProfile::Plain => "plain",
            NoiseProfile::Measured => "measured",
        }
    }
}

impl fmt::Display for NoiseProfile {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// `sensor_noise:=` was neither `plain` nor `measured`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnknownProfile(pub String);

impl fmt::Display for UnknownProfile {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "sensor_noise:={}: plain or measured", self.0)
    }
}

impl std::error::Error for UnknownProfile {}

impl FromStr for NoiseProfile {
    type Err = UnknownProfile;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim() {
            "plain" | "" => Ok(NoiseProfile::Plain),
            "measured" => Ok(NoiseProfile::Measured),
            other => Err(UnknownProfile(other.to_owned())),
        }
    }
}

/// A lidar's or the radar's component (RavenBody step 4): its range noise, its lost rays,
/// its rate, its seed and where it really sits against its mount.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayComponent {
    /// m: the range's white noise, per ray.
    pub range_white: f64,
    /// Rays lost; `None`: every hit returns.
    pub dropout: Option<Dropout>,
    /// Hz.
    pub rate: f64,
    /// Its own noise stream's seed.
    pub seed: u64,
    /// Where it really sits against vehicle.yaml's mount, unknown to the stack.
    pub mount_error: Pose,
}

impl RayComponent {
    /// `spec` (the sensor's scan pattern) with this component's noise, dropout and rate.
    #[must_use]
    pub fn spec(&self, spec: LidarSpec) -> LidarSpec {
        LidarSpec {
            noise: self.range_white,
            dropout: self.dropout,
            rate: self.rate,
            ..spec
        }
    }
}

/// The car's sensor components, used under [`NoiseProfile::Measured`] only.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Components {
    /// The IMU.
    pub imu: imu::ImuComponent,
    /// The GPS (step 2). Its default is a perfect GPS: no noise, no rays.
    pub gps: gps::GpsComponent,
    /// The roof lidar (RavenBody step 4); `None`: today's lidar, even under measured.
    pub lidar: Option<RayComponent>,
    /// The radar stand-in; `None`: today's.
    pub radar: Option<RayComponent>,
    /// The wheels' encoder; `None`: today's wheels (`wheel_noise`, `wheel_slip`).
    pub wheels: Option<wheels::WheelsComponent>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_switch_reads_plain_or_measured() {
        assert_eq!("plain".parse(), Ok(NoiseProfile::Plain));
        assert_eq!("".parse(), Ok(NoiseProfile::Plain));
        assert_eq!(" measured ".parse(), Ok(NoiseProfile::Measured));
        assert_eq!(
            "loud".parse::<NoiseProfile>(),
            Err(UnknownProfile("loud".into()))
        );
        assert_eq!(NoiseProfile::default(), NoiseProfile::Plain);
        assert_eq!(NoiseProfile::Measured.to_string(), "measured");
    }
}
