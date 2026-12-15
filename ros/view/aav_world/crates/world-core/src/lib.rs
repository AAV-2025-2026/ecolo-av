//! The world sim's logic (`docs/designs/2026-12-03_digital-twin.md`, section 6), with no ROS
//! and no Bevy, so `cargo test -p world-core` runs on any laptop.
//!
//! | Module | Holds |
//! |---|---|
//! | [`cars`] | the registry: a car is found only by its `/system/car`; the domain rule |
//! | [`colour`] | a car's colour, `#e6194b`, as RGB |
//! | [`guard`] | what the world sim may make in each domain: nothing written into the real car's |
//! | [`pose`] | a car's pose, extrapolated from its last two to now |
//! | [`world`] | the world domain as watched: every peer and its bodies, moved to now, dropped when old (it places nothing) |

pub mod cars;
pub mod colour;
pub mod guard;
pub mod pose;
pub mod world;
