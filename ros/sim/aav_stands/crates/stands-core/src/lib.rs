//! The stands model, with no ROS (the digital twin, step 7, G5;
//! `docs/designs/2026-12-03_digital-twin.md`, section 8): the real car on its stands,
//! thinking it drives on the campus.
//!
//! | Module | Holds |
//! |---|---|
//! | [`twin`] | the twin's pose: the wheels' speed and the steering command through `car-model`, on the kinematic bicycle; its recent poses |
//! | [`sim_settings`] | the settings `stands_twin` gives Ravensim's loop, always `sensor_noise:=plain` (physics and sensor parts, G9) |
//! | [`merge`] | the lidar merge: real points under 4 m less the cut boxes, far points cast from the campus (sim-core `lidar.rs`, `scene.rs`), near only when those are missing or late |
//!
//! Units: m, m/s, rad, s. Frames: REP-103 and REP-105; points in `lidar_link`.
// The Rust API Guidelines, kept (TODO 176): every public item documented, its errors
// too, and a pure function's value never dropped.
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

pub mod merge;
pub mod sim_settings;
pub mod twin;
