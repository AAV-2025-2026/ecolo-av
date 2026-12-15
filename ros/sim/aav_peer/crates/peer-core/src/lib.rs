//! The peer-to-peer world's logic, with no ROS (`docs/designs/2026-12-14_p2p-world.md`).
//!
//! | Module | Holds |
//! |---|---|
//! | [`body`] | a body (kind, shape, size, where and how it moves), one peer's message, moving a body to now |
//! | [`map_id`] | whether two peers' maps agree: the same datum a must, another hash a warning |
//! | [`clock`] | the clock check both ways: a round trip carried in `PeerInfo` |
//! | [`table`] | every other peer's bodies: accept, refuse, move to now, hold, drop, the limits |
//! | [`physics`] | one body's physics: the `BodyPhysics` trait, `Walker`, `Still` |

pub mod body;
pub mod clock;
pub mod map_id;
pub mod physics;
pub mod table;
