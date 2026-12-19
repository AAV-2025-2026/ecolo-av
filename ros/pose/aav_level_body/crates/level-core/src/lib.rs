//! The level body without ROS (`docs/designs/2026-12-18_level-body.md`): the body's tilt
//! from the IMU, the masts from the springs, the two leaf frames and their history, and
//! the IMU's self-check while the car stands.
//!
//! | Module | Holds |
//! |---|---|
//! | [`filter`] | one axis's Kalman filter: the angle and the gyro's bias |
//! | [`body`] | [`body::LevelBody`]: the IMU and the odometry in, the frames and the status out |
//! | [`frame`] | the frames (`base_link → body`, `body → body_lidar`), their history, the rotations |
//! | [`selfcheck`] | the still windows: the gyro's offset, each axis's spread, the 10 Hz line, the Allan curve |
//! | [`settings`] | the car's numbers, read from `vehicle.yaml` and the IMU's model file |
//!
//! Units: m, rad, s. REP-103: x forward, y left, z up; pitch + nose down, roll + left side up.
#![warn(missing_docs, clippy::missing_errors_doc)]

pub mod body;
pub mod filter;
pub mod frame;
pub mod selfcheck;
pub mod settings;

#[cfg(test)]
mod tests;
