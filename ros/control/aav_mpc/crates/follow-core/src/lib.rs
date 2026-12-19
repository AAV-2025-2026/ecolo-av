//! What a path follower needs besides its own maths: Nav2's goal and progress checks,
//! the held map -> odom, and `/world/trajectory` as a speed reference. No ROS.
//!
//! Moved here from MPPI's crate (aav_mppi, stripped 15 Dec: `save/mppi-2026-12-15`), so
//! the MPC keeps them.
//!
//! | Module | Holds |
//! |---|---|
//! | [`pose`] | [`Pose`] (base_link in a frame) and [`wrap`] |
//! | [`checks`] | [`GoalCheck`], [`ProgressCheck`]: Nav2's `SimpleGoalChecker`, `PoseProgressChecker` |
//! | [`map_correction`] | follow in odom, correct slowly: the held map -> odom, rate-limited |
//! | [`trajectory`] | `/world/trajectory` as a speed reference along the horizon |
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

pub mod checks;
pub mod map_correction;
pub mod pose;
pub mod trajectory;

pub use checks::{GoalCheck, ProgressCheck};
pub use map_correction::{Correction, MapCorrection, Shift, SlewLimits};
pub use pose::{wrap, Pose};
pub use trajectory::{SpeedReference, Trajectory, TrajectoryFoot, TrajectoryPoint};
