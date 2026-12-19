//! The model, run by one of two runtimes:
//!
//! | Runtime | File | Feature | Where |
//! |---|---|---|---|
//! | ONNX Runtime (the `ort` crate, by `onnx-session`), on the provider asked for | `.onnx` | `ort` | anywhere: CPU, Core ML's provider, CUDA, TensorRT |
//! | Core ML itself ([`crate::coreml`]) | `.mlpackage` | `coreml-native` | a Mac |

use std::fmt;
use std::path::Path;

#[cfg(feature = "ort")]
use onnx_session::ort::{self, session::Session, value::TensorRef};
#[cfg(feature = "ort")]
use onnx_session::{Coverage, Opened, Options};

#[cfg(feature = "ort")]
pub use onnx_session::{cache_dir, Provider, Refusal};

#[cfg(all(feature = "coreml-native", target_os = "macos"))]
use crate::coreml::{ComputeUnits, CoreMlModel};
#[cfg(feature = "ort")]
use crate::Error;
use crate::{decode, preprocess, DecodeOptions, Detection, InputSize, Picture, Result};

/// RF-DETR, ready to run: [`Detector::detect`] for each picture. Opened from an ONNX file
/// ([`Detector::open`], ONNX Runtime) or, on a Mac, a Core ML package
/// ([`Detector::open_coreml`], Core ML itself): the same boxes out.
pub struct Detector {
    engine: Engine,
    size: InputSize,
}

enum Engine {
    #[cfg(feature = "ort")]
    Ort(OrtEngine),
    #[cfg(all(feature = "coreml-native", target_os = "macos"))]
    CoreMl(CoreMlModel),
}

#[cfg(feature = "ort")]
struct OrtEngine {
    session: Session,
    input: String,
    boxes: String,
    logits: String,
    provider: Provider,
    refused: Vec<Refusal>,
    coverage: Option<Coverage>,
    notes: Vec<String>,
}

impl fmt::Debug for Detector {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Detector")
            .field("runtime", &self.runtime())
            .field("size", &self.size)
            .finish_non_exhaustive()
    }
}

/// Which runtime a [`Detector`] runs on, for log lines: `ONNX Runtime on coreml`,
/// `Core ML (all compute units)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Runtime {
    /// ONNX Runtime, on this provider.
    #[cfg(feature = "ort")]
    Ort(Provider),
    /// Core ML itself, on these compute units.
    #[cfg(all(feature = "coreml-native", target_os = "macos"))]
    CoreMl(ComputeUnits),
}

impl fmt::Display for Runtime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            #[cfg(feature = "ort")]
            Self::Ort(provider) => write!(f, "ONNX Runtime on {provider}"),
            #[cfg(all(feature = "coreml-native", target_os = "macos"))]
            Self::CoreMl(units) => write!(f, "Core ML ({})", units.name()),
        }
    }
}

impl Detector {
    /// Load a Core ML package (`.mlpackage`, `.mlmodel` or a compiled `.mlmodelc`) onto
    /// `units`. The first time, Core ML compiles it for this Mac (seconds) into
    /// `<model>.cache/coreml-native/`.
    ///
    /// # Errors
    ///
    /// An error when Core ML cannot compile or load the model, or its input or outputs are
    /// not the detector's shape.
    #[cfg(all(feature = "coreml-native", target_os = "macos"))]
    pub fn open_coreml(path: impl AsRef<Path>, units: ComputeUnits) -> Result<Self> {
        let model = CoreMlModel::open(path.as_ref(), units)?;
        Ok(Self {
            size: model.input_size(),
            engine: Engine::CoreMl(model),
        })
    }

    /// Which runtime runs the model.
    pub fn runtime(&self) -> Runtime {
        match &self.engine {
            #[cfg(feature = "ort")]
            Engine::Ort(e) => Runtime::Ort(e.provider),
            #[cfg(all(feature = "coreml-native", target_os = "macos"))]
            Engine::CoreMl(m) => Runtime::CoreMl(m.units),
        }
    }

    /// The model's input size (384 x 384 for RF-DETR Nano).
    pub fn input_size(&self) -> InputSize {
        self.size
    }

    /// Find things in `picture`: those scoring over `threshold`, best first.
    ///
    /// # Errors
    ///
    /// An error when the runtime fails to run the model or its outputs cannot be read.
    pub fn detect(&mut self, picture: &Picture<'_>, threshold: f32) -> Result<Vec<Detection>> {
        let input = preprocess(picture, self.size);
        let options = DecodeOptions {
            threshold,
            ..DecodeOptions::default()
        };
        let (w, h) = (picture.width(), picture.height());
        match &mut self.engine {
            #[cfg(feature = "ort")]
            Engine::Ort(e) => {
                let shape = [1, 3, self.size.height, self.size.width];
                let tensor = TensorRef::from_array_view((shape, input.as_slice()))?;
                let outputs = e.session.run(ort::inputs![e.input.as_str() => tensor])?;
                let (_, boxes) = outputs[e.boxes.as_str()].try_extract_tensor::<f32>()?;
                let (shape, logits) = outputs[e.logits.as_str()].try_extract_tensor::<f32>()?;
                let classes = shape.last().copied().unwrap_or(0).max(0) as usize;
                decode(boxes, logits, classes, w, h, options)
            }
            #[cfg(all(feature = "coreml-native", target_os = "macos"))]
            Engine::CoreMl(m) => {
                let (boxes, logits, classes) = m.run(&input)?;
                decode(&boxes, &logits, classes, w, h, options)
            }
        }
    }
}

#[cfg(feature = "ort")]
impl Detector {
    /// Load the ONNX model at `path` onto `provider`.
    ///
    /// # Errors
    ///
    /// An error when the model cannot be loaded, or its input or outputs are not the detector's
    /// shape.
    pub fn open(path: impl AsRef<Path>, provider: Provider) -> Result<Self> {
        Self::open_with(path, provider, None)
    }

    /// As [`Detector::open`], writing ONNX Runtime's profile (a JSON trace: each node, its
    /// provider and time) to `profile`'s prefix; [`Detector::end_profiling`] finishes it.
    ///
    /// # Errors
    ///
    /// An error when the model cannot be loaded, or its input or outputs are not the detector's
    /// shape.
    pub fn open_with(
        path: impl AsRef<Path>,
        provider: Provider,
        profile: Option<&Path>,
    ) -> Result<Self> {
        let options = Options {
            profile: profile.map(Path::to_path_buf),
            ..Options::default()
        };
        Self::from_opened(onnx_session::open(path, provider, &options)?)
    }

    /// Load the ONNX model at `path` onto the first of `candidates` that opens
    /// ([`Provider::candidates`]: `auto` is TensorRT, CUDA, then the CPU on the Orin);
    /// [`Detector::refused`] says why the ones before it didn't.
    ///
    /// # Errors
    ///
    /// An error when ONNX Runtime's library can't be opened, no candidate opens (each
    /// one's reason), or the model's input or outputs are not the detector's shape.
    pub fn open_first(path: impl AsRef<Path>, candidates: &[Provider]) -> Result<Self> {
        Self::from_opened(onnx_session::open_first(
            path,
            candidates,
            &Options::default(),
        )?)
    }

    fn from_opened(opened: Opened) -> Result<Self> {
        let provider = opened.provider;
        let session = opened.session;
        let input = session
            .inputs()
            .first()
            .ok_or_else(|| Error::Shape("no input".into()))?;
        let dims: Vec<i64> = input
            .dtype()
            .tensor_shape()
            .map(|s| s.iter().copied().collect())
            .unwrap_or_default();
        let size = match dims[..] {
            [1, 3, h, w] if h > 0 && w > 0 => InputSize {
                height: h as usize,
                width: w as usize,
            },
            _ => {
                return Err(Error::Shape(format!(
                    "expected an input of (1, 3, H, W), fixed; got {dims:?}"
                )))
            }
        };
        let names: Vec<String> = session
            .outputs()
            .iter()
            .map(|o| o.name().to_owned())
            .collect();
        if !(names.iter().any(|n| n == "dets") && names.iter().any(|n| n == "labels")) {
            return Err(Error::Shape(format!(
                "expected outputs dets and labels; got {names:?}"
            )));
        }
        Ok(Self {
            engine: Engine::Ort(OrtEngine {
                input: input.name().to_owned(),
                session,
                boxes: "dets".into(),
                logits: "labels".into(),
                provider,
                refused: opened.refused,
                coverage: opened.coverage,
                notes: opened.notes,
            }),
            size,
        })
    }

    fn ort(&self) -> Option<&OrtEngine> {
        match &self.engine {
            Engine::Ort(e) => Some(e),
            #[cfg(all(feature = "coreml-native", target_os = "macos"))]
            Engine::CoreMl(_) => None,
        }
    }

    /// ONNX Runtime's provider, as asked for (`None` on Core ML itself). The CPU still runs
    /// any node it couldn't take: [`Detector::coverage`] says how many.
    pub fn provider(&self) -> Option<Provider> {
        self.ort().map(|e| e.provider)
    }

    /// The providers tried before the one that opened ([`Detector::open_first`]), and why
    /// each didn't.
    pub fn refused(&self) -> &[Refusal] {
        self.ort().map_or(&[], |e| &e.refused)
    }

    /// The provider's share of the graph, as ONNX Runtime logged it (Core ML: 802 of 808).
    pub fn coverage(&self) -> Option<Coverage> {
        self.ort().and_then(|e| e.coverage)
    }

    /// ONNX Runtime's lines on which provider took how much of the graph.
    pub fn notes(&self) -> &[String] {
        self.ort().map_or(&[], |e| &e.notes)
    }

    /// Finish the profile started by [`Detector::open_with`]; return its file's name.
    ///
    /// # Errors
    ///
    /// An error when ONNX Runtime cannot finish the profile.
    pub fn end_profiling(&mut self) -> Result<String> {
        match &mut self.engine {
            Engine::Ort(e) => Ok(e.session.end_profiling()?),
            #[cfg(all(feature = "coreml-native", target_os = "macos"))]
            Engine::CoreMl(_) => Err(Error::CoreMl(
                "Core ML keeps no ONNX Runtime profile".into(),
            )),
        }
    }
}
