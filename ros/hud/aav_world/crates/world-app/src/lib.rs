//! The world sim's parts below the window: what it hears ([`link`]), pretend cars
//! ([`pretend`]) and, with the `ros` feature, the domains themselves (`ros`). The window
//! is `main.rs`; `examples/dq5.rs` and `tests/real_car_guard.rs` use the same code.

pub mod car_scene;
pub mod glass;
pub mod link;
pub mod pretend;
#[cfg(feature = "ros")]
pub mod ros;
