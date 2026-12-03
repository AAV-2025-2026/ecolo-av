//! parts-core: a car's parts, with no ROS (docs/designs/2026-12-03_digital-twin.md).
//!
//! A car is one stack in one ROS domain: a brain (ego) plus parts. Step 1 knows only who a
//! car is ([`Car`], from its car file) and the domain it runs on; the slots, the parts and
//! the swaps come in steps 2 and 3.
//!
//! ```
//! use parts_core::{Car, Kind};
//! let car = Car::from_yaml("name: mppi-1\ncolour: '#3cb44b'\nkind: virtual\n").unwrap();
//! assert_eq!((car.name.as_str(), car.kind), ("mppi-1", Kind::Virtual));
//! ```

pub mod car;

pub use car::{domain_from_env, Car, CarError, Kind};
