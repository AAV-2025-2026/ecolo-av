//! Which runtime runs the model: the node's `backend`, `device` and `model` parameters in,
//! one [`Backend`] and its model file out. No ROS, no runtime: tested on any computer.
//!
//! | `backend` | Runs | Model, when `model` is empty |
//! |---|---|---|
//! | `auto` (the default) | Core ML itself on a Mac built with it, unless `device` or `model` asks for ONNX Runtime; else ONNX Runtime | `models/rf-detr-nano.mlpackage` or `.onnx` |
//! | `coreml` | Core ML itself (a Mac): `device` auto, coreml or mps (all compute units) or cpu | `models/rf-detr-nano.mlpackage` |
//! | `ort` | ONNX Runtime on `device`'s provider: the Orin (TensorRT), Linux, a Mac's CPU | `models/rf-detr-nano.onnx` |

use std::fmt;
use std::path::Path;

/// The ONNX model, from the repository's root.
pub const DEFAULT_ONNX: &str = "models/rf-detr-nano.onnx";
/// The Core ML package, from the repository's root.
pub const DEFAULT_PACKAGE: &str = "models/rf-detr-nano.mlpackage";

/// The runtime that runs the model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Backend {
    /// ONNX Runtime (the `ort` crate), on `device`'s provider; an `.onnx` file.
    Ort,
    /// Core ML itself, a Mac only; a `.mlpackage` (or `.mlmodel`, `.mlmodelc`).
    CoreMl,
}

impl Backend {
    /// The parameter's name for it: `ort` or `coreml`.
    pub fn name(self) -> &'static str {
        match self {
            Self::Ort => "ort",
            Self::CoreMl => "coreml",
        }
    }

    /// The model file it reads when `model` is empty.
    pub fn default_model(self) -> &'static str {
        match self {
            Self::Ort => DEFAULT_ONNX,
            Self::CoreMl => DEFAULT_PACKAGE,
        }
    }

    /// Whether `model` is a file of this runtime's kind (by its extension).
    pub fn reads(self, model: &Path) -> bool {
        let ext = model
            .extension()
            .map(|x| x.to_string_lossy().to_lowercase())
            .unwrap_or_default();
        match self {
            Self::Ort => ext == "onnx",
            Self::CoreMl => matches!(ext.as_str(), "mlpackage" | "mlmodel" | "mlmodelc"),
        }
    }
}

impl fmt::Display for Backend {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Is `device` one Core ML itself takes: auto (or empty), coreml, mps (all compute units),
/// or cpu (the CPU alone)?
fn core_ml_device(device: &str) -> bool {
    matches!(
        device.trim().to_lowercase().as_str(),
        "" | "auto" | "coreml" | "mps" | "cpu"
    )
}

/// The backend for the node's parameters. `core_ml_built`: this build has Core ML itself
/// (a Mac with the `coreml-native` feature).
///
/// # Errors
///
/// A sentence for the log when the parameters disagree: an unknown backend, Core ML on a
/// build without it, a device Core ML doesn't have, or a model file of the other kind.
pub fn choose(
    backend: &str,
    device: &str,
    model: &str,
    core_ml_built: bool,
) -> Result<Backend, String> {
    let model = model.trim();
    let given = (!model.is_empty()).then(|| Path::new(model));
    let wants_ort = !core_ml_device(device)
        || device.trim().eq_ignore_ascii_case("cpu")
        || given.is_some_and(|m| Backend::Ort.reads(m));
    let chosen = match backend.trim().to_lowercase().as_str() {
        "" | "auto" => {
            if core_ml_built && !wants_ort {
                Backend::CoreMl
            } else {
                Backend::Ort
            }
        }
        "coreml" => {
            if !core_ml_built {
                return Err("backend:=coreml: this build has no Core ML (a Mac only, \
                            detector-core's coreml-native feature); use backend:=ort"
                    .into());
            }
            if !core_ml_device(device) {
                return Err(format!(
                    "backend:=coreml with device:={device}: Core ML takes auto, coreml, mps \
                     or cpu"
                ));
            }
            Backend::CoreMl
        }
        "ort" | "onnx" | "onnxruntime" => Backend::Ort,
        other => return Err(format!("backend:={other}: auto, coreml or ort")),
    };
    if let Some(m) = given {
        if !chosen.reads(m) {
            return Err(format!(
                "model:={model}: backend {chosen} reads {}",
                match chosen {
                    Backend::Ort => "an .onnx (tools/export_model.py --format onnx)",
                    Backend::CoreMl => "a .mlpackage (tools/export_model.py --format coreml)",
                }
            ));
        }
    }
    Ok(chosen)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_is_core_ml_itself_on_a_mac_that_has_it() {
        assert_eq!(choose("auto", "auto", "", true), Ok(Backend::CoreMl));
        assert_eq!(choose("", "coreml", "", true), Ok(Backend::CoreMl));
        assert_eq!(choose("auto", "mps", "", true), Ok(Backend::CoreMl));
        assert_eq!(Backend::CoreMl.default_model(), DEFAULT_PACKAGE);
    }

    #[test]
    fn auto_is_onnx_runtime_elsewhere_or_when_asked_for_its_things() {
        // Linux, the Orin: no Core ML.
        assert_eq!(choose("auto", "auto", "", false), Ok(Backend::Ort));
        assert_eq!(choose("auto", "tensorrt", "", false), Ok(Backend::Ort));
        // A Mac asked for a provider, the CPU, or an ONNX file: ONNX Runtime, as before.
        assert_eq!(choose("auto", "cuda", "", true), Ok(Backend::Ort));
        assert_eq!(choose("auto", "cpu", "", true), Ok(Backend::Ort));
        assert_eq!(
            choose("auto", "auto", "models/x.onnx", true),
            Ok(Backend::Ort)
        );
        assert_eq!(Backend::Ort.default_model(), DEFAULT_ONNX);
    }

    #[test]
    fn asked_by_name() {
        assert_eq!(choose("ort", "coreml", "", true), Ok(Backend::Ort));
        assert_eq!(choose("ONNX", "auto", "", true), Ok(Backend::Ort));
        assert_eq!(choose("coreml", "cpu", "", true), Ok(Backend::CoreMl));
        assert_eq!(
            choose("coreml", "auto", "models/d.mlpackage", true),
            Ok(Backend::CoreMl)
        );
        assert_eq!(
            choose("auto", "auto", "/m/d.mlmodelc", true),
            Ok(Backend::CoreMl)
        );
    }

    #[test]
    fn disagreements_are_errors_not_guesses() {
        assert!(choose("coreml", "auto", "", false)
            .unwrap_err()
            .contains("no Core ML"));
        assert!(choose("coreml", "tensorrt", "", true)
            .unwrap_err()
            .contains("tensorrt"));
        assert!(choose("coreml", "auto", "m.onnx", true)
            .unwrap_err()
            .contains(".mlpackage"));
        assert!(choose("ort", "auto", "m.mlpackage", true)
            .unwrap_err()
            .contains(".onnx"));
        assert!(choose("auto", "auto", "m.mlpackage", false)
            .unwrap_err()
            .contains(".onnx"));
        assert!(choose("tflite", "auto", "", true)
            .unwrap_err()
            .contains("auto, coreml or ort"));
    }
}
