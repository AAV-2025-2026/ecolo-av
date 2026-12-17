//! RF-DETR from its ONNX file, in plain Rust (no ROS): a picture in, boxes out.
//!
//! The steps are aav_detector_py's `detr.py`, ported (the Python's answers are the tests):
//!
//! | Step | Module | What |
//! |---|---|---|
//! | in | [`Picture`] | a camera picture, RGB or BGR, 8 bits, any row stride |
//! | resize, normalise | [`preprocess`] | bilinear to the model's square (384 px for Nano), as OpenCV's `INTER_LINEAR`; ImageNet's mean and spread; (1, 3, H, W) |
//! | the model | `Detector` (feature `ort` or `coreml-native`) | ONNX Runtime through the `ort` crate (CPU, Core ML's provider, CUDA or TensorRT), or on a Mac Core ML itself on a `.mlpackage` |
//! | decode | [`decode`] | sigmoid scores, the best (query, class) pairs over a threshold, boxes in the picture's pixels; no NMS (DETR needs none) |
//!
//! Without either feature the crate is only the maths, and builds anywhere.

pub mod backend;
mod coco;
#[cfg(all(feature = "coreml-native", target_os = "macos"))]
mod coreml;
mod decode;
mod draw;
mod error;
#[cfg(any(feature = "ort", all(feature = "coreml-native", target_os = "macos")))]
mod model;
mod picture;
mod preprocess;
pub mod strided;

pub use backend::Backend;
pub use coco::{normal_label, parse_labels, ClassId};
#[cfg(all(feature = "coreml-native", target_os = "macos"))]
pub use coreml::ComputeUnits;
pub use decode::{decode, Corners, DecodeOptions, Detection};
pub use draw::Canvas;
pub use error::Error;
#[cfg(feature = "ort")]
pub use model::{cache_dir, Provider};
#[cfg(any(feature = "ort", all(feature = "coreml-native", target_os = "macos")))]
pub use model::{Detector, Runtime};
pub use picture::{Picture, PixelOrder};
pub use preprocess::{preprocess, InputSize, IMAGENET_MEAN, IMAGENET_STD};

/// This crate's `Result`.
pub type Result<T> = std::result::Result<T, Error>;
