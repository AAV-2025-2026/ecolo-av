//! A ROS node's own numbers, without ROS (docs/designs/2026-12-21_watching-ros.md).
//!
//! - [`TopicStats`]: each topic a node takes: rate, largest gap, transport age, messages
//!   lost (sequence gaps per publisher);
//! - [`CallbackStats`]: each callback's run time against its budget, and overruns;
//! - [`ProcessStats`]: the process's CPU share and memory;
//! - [`Watcher`]: all of them for one node, a [`Report`] each window;
//! - [`trace`]: one Chrome-JSON trace file per process, and [`trace::merge`], which joins
//!   them into one timeline with an arrow from each publish to its take (Perfetto).
//!
//! The rclrs side (`watch-rclrs`) only converts ROS's types into these.

mod callback;
mod process;
mod report;
mod topic;
pub mod trace;
mod watcher;

pub use callback::{CallbackReport, CallbackStats};
pub use process::{ProcessReport, ProcessStats};
pub use report::{Item, Level, Report};
pub use topic::{Take, TopicReport, TopicStats};
pub use watcher::Watcher;
