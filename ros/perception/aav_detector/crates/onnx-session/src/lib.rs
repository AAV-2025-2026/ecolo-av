//! Our ONNX models on ONNX Runtime, in plain Rust (no ROS): one session builder for every
//! model (the detector, and any after it), so each picks its hardware the same way.
//!
//! | Part | What |
//! |---|---|
//! | [`Provider`] | where the model runs: the CPU, Core ML (a Mac), CUDA or TensorRT (the Orin) |
//! | [`open`] | a session on that provider, and only that one; what it compiles kept in [`cache_dir`] |
//! | [`open_first`] | the first of several providers that opens (`auto`: TensorRT, CUDA, the CPU), and why the others didn't ([`Refusal`]) |
//! | [`ort`] | the `ort` crate itself: linked in on a Mac; on Linux opened at start from `ORT_DYLIB_PATH` ([`DYLIB_ENV`]) |
//! | [`Coverage`] | how much of the graph the provider took (ONNX Runtime's own log line) |
//! | [`placements`] | which provider ran each node (ONNX Runtime's profile) |
//!
//! The coverage is the best guess, on a Mac, of whether TensorRT will run a model whole:
//! a node Core ML hands back to the CPU is usually one TensorRT's parser balks at too.

mod coverage;
mod error;
mod fallback;
mod provider;
mod session;

pub use coverage::{placements, Coverage, Placements};
pub use error::Error;
pub use fallback::{first_that_opens, refusals_line, Found, Refusal};
/// The `ort` crate, as this crate builds it (linked, or opened at start on Linux): use it
/// from here, so every crate gets the same one.
pub use ort;
pub use provider::Provider;
pub use session::{cache_dir, open, open_first, Opened, Options, DYLIB_ENV};

/// This crate's `Result`.
pub type Result<T> = std::result::Result<T, Error>;
