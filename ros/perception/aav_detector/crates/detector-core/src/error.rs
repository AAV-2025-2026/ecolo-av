//! What can go wrong: a picture of the wrong size, a model of the wrong shape, the runtime.

use std::fmt;

/// An error from this crate.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// The picture's bytes don't match its width, height and row stride.
    Picture {
        /// Bytes needed.
        needed: usize,
        /// Bytes given.
        given: usize,
    },
    /// A model's input or outputs aren't RF-DETR's.
    Shape(String),
    /// The execution provider asked for isn't in this build, or failed to start.
    Provider(String),
    /// Core ML failed (a Mac, feature `coreml-native`): its own message.
    CoreMl(String),
    /// ONNX Runtime failed.
    #[cfg(feature = "ort")]
    Runtime(onnx_session::ort::Error),
    /// ONNX Runtime couldn't start: its library missing (Linux), or no provider opened.
    #[cfg(feature = "ort")]
    NoRuntime(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Picture { needed, given } => {
                write!(f, "picture: needs {needed} bytes, has {given}")
            }
            Self::Shape(what) => write!(f, "not an RF-DETR model: {what}"),
            Self::Provider(what) => write!(f, "execution provider {what}"),
            Self::CoreMl(what) => write!(f, "Core ML: {what}"),
            #[cfg(feature = "ort")]
            Self::Runtime(e) => write!(f, "ONNX Runtime: {e}"),
            #[cfg(feature = "ort")]
            Self::NoRuntime(what) => write!(f, "{what}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            #[cfg(feature = "ort")]
            Self::Runtime(e) => Some(e),
            _ => None,
        }
    }
}

#[cfg(feature = "ort")]
impl From<onnx_session::Error> for Error {
    fn from(e: onnx_session::Error) -> Self {
        match e {
            onnx_session::Error::Runtime(e) => Self::Runtime(e),
            e @ (onnx_session::Error::Load(_) | onnx_session::Error::NoProvider(_)) => {
                Self::NoRuntime(e.to_string())
            }
            other => Self::Provider(other.to_string()),
        }
    }
}

#[cfg(feature = "ort")]
impl From<onnx_session::ort::Error> for Error {
    fn from(e: onnx_session::ort::Error) -> Self {
        Self::Runtime(e)
    }
}
