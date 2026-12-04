//! parts-core: a car's parts, with no ROS (docs/designs/2026-12-03_digital-twin.md).
//!
//! A car is one stack in one ROS domain: a brain (ego) plus parts. A part is the nodes
//! that fill one slot (`gps: real`, `follower: mppi_lag`).
//!
//! | Module | Knows |
//! |---|---|
//! | [`car`] | who a car is ([`Car`], from its car file) and its domain (step 1) |
//! | [`slots`] | the car file's slots, and the command that starts one part alone (step 3) |
//! | [`swap`] | the swap: its order, time limits and refusals; `/system/parts`' views (step 3) |
//!
//! ```
//! use parts_core::{Car, Kind};
//! let car = Car::from_yaml("name: mppi-1\ncolour: '#3cb44b'\nkind: virtual\n").unwrap();
//! assert_eq!((car.name.as_str(), car.kind), ("mppi-1", Kind::Virtual));
//! ```

pub mod car;
pub mod slots;
pub mod swap;

pub use car::{domain_from_env, Car, CarError, Kind};
pub use slots::{slot_arguments, slots_from_yaml, Needs, Ready, Slot, OFF};
pub use swap::{Keeper, Order, Refusal, Seen, Signal, SlotView, State};
