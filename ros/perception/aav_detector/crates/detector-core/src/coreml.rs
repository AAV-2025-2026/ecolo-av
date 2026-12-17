//! The model as a Core ML package (`.mlpackage`), run by Apple's Core ML itself: no ONNX
//! Runtime. A Mac only (feature `coreml-native`); objc2's bindings to the framework.
//!
//! Core ML compiles a package for this Mac once (a few seconds); the compiled model
//! (`.mlmodelc`) is kept in `<model>.cache/coreml-native/`, and compiled again when the package is
//! newer. The input is RF-DETR's (1, 3, H, W) of 32-bit floats, as the ONNX file's; the
//! outputs are found by shape (Core ML names them after its graph): the boxes' last size is 4.

use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::ptr::NonNull;
use std::sync::mpsc;
use std::time::Duration;

use block2::RcBlock;
use objc2::rc::{autoreleasepool, Retained};
use objc2::runtime::{AnyObject, ProtocolObject};
use objc2::AnyThread;
use objc2_core_ml::{
    MLComputeUnits, MLDictionaryFeatureProvider, MLFeatureProvider, MLFeatureValue, MLModel,
    MLModelConfiguration, MLMultiArray, MLMultiArrayDataType,
};
use objc2_foundation::{NSArray, NSDictionary, NSError, NSNumber, NSString, NSURL};

use crate::strided::{f16_to_f32, gather};
use crate::{Error, InputSize, Result};

/// How long Core ML may take to compile a package before we give up.
const COMPILE_WAIT: Duration = Duration::from_secs(300);

/// Which of a Mac's processors Core ML may use (`MLComputeUnits`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum ComputeUnits {
    /// The CPU, the GPU and the Neural Engine: Core ML splits the model itself.
    #[default]
    All,
    /// The CPU alone.
    CpuOnly,
    /// The CPU and the GPU.
    CpuAndGpu,
    /// The CPU and the Neural Engine.
    CpuAndNeuralEngine,
}

impl ComputeUnits {
    fn units(self) -> MLComputeUnits {
        match self {
            Self::All => MLComputeUnits::All,
            Self::CpuOnly => MLComputeUnits::CPUOnly,
            Self::CpuAndGpu => MLComputeUnits::CPUAndGPU,
            Self::CpuAndNeuralEngine => MLComputeUnits::CPUAndNeuralEngine,
        }
    }

    /// The name a log line uses.
    pub fn name(self) -> &'static str {
        match self {
            Self::All => "all compute units",
            Self::CpuOnly => "the CPU only",
            Self::CpuAndGpu => "the CPU and GPU",
            Self::CpuAndNeuralEngine => "the CPU and Neural Engine",
        }
    }
}

/// One output of the model, read out row-major as 32-bit floats.
struct Output {
    shape: Vec<usize>,
    values: Vec<f32>,
}

/// A loaded Core ML model and its reused input array.
pub(crate) struct CoreMlModel {
    model: Retained<MLModel>,
    input_name: Retained<NSString>,
    input: Retained<MLMultiArray>,
    outputs: Vec<Retained<NSString>>,
    size: InputSize,
    pub(crate) units: ComputeUnits,
}

// SAFETY: the model and its input array are only used through `&mut self`, one call at a time,
// and neither is tied to a thread: Core ML's MLModel may be used from any thread (Apple's
// "Core ML: thread safety": predictions on one model from several threads are allowed),
// and an MLMultiArray is a plain buffer. Nothing here belongs to the main thread.
unsafe impl Send for CoreMlModel {}

// SAFETY: every method that touches the Objective-C objects takes `&mut self` (`run`, and
// `fill` from it); through `&self` only the plain fields (`size`, `units`) are read. So no
// two threads ever reach Core ML through one model at once.
unsafe impl Sync for CoreMlModel {}

fn ns_error(what: &str, e: &NSError) -> Error {
    Error::CoreMl(format!("{what}: {}", e.localizedDescription()))
}

fn numbers(array: &NSArray<NSNumber>) -> Vec<usize> {
    array
        .iter()
        .map(|n| usize::try_from(n.integerValue()).unwrap_or(0))
        .collect()
}

/// The compiled model for `path`: a `.mlmodelc` as it is; a `.mlpackage` (or `.mlmodel`)
/// compiled into its cache, unless the cache is already newer.
fn compiled(path: &Path) -> Result<PathBuf> {
    if path.extension().is_some_and(|x| x == "mlmodelc") {
        return Ok(path.to_path_buf());
    }
    let stem = path
        .file_stem()
        .ok_or_else(|| Error::CoreMl(format!("{}: no file name", path.display())))?
        .to_string_lossy()
        .into_owned();
    let cache = path
        .with_file_name(format!("{stem}.cache"))
        .join("coreml-native");
    let target = cache.join(format!("{stem}.mlmodelc"));
    if newer_than(&target, path) {
        return Ok(target);
    }
    let made = compile(path)?;
    std::fs::create_dir_all(&cache).map_err(|e| io(&cache, &e))?;
    if target.exists() {
        std::fs::remove_dir_all(&target).map_err(|e| io(&target, &e))?;
    }
    // Core ML compiles into a temporary folder: move it beside the model (copy across disks).
    if std::fs::rename(&made, &target).is_err() {
        copy_dir(&made, &target)?;
        // A leftover temporary folder is harmless.
        let _ = std::fs::remove_dir_all(&made);
    }
    Ok(target)
}

fn io(path: &Path, e: &std::io::Error) -> Error {
    Error::CoreMl(format!("{}: {e}", path.display()))
}

/// The newest change under `path` (a package is a folder).
fn modified(path: &Path) -> Option<std::time::SystemTime> {
    let meta = std::fs::metadata(path).ok()?;
    let mut newest = meta.modified().ok()?;
    if meta.is_dir() {
        for entry in std::fs::read_dir(path).ok()?.flatten() {
            if let Some(t) = modified(&entry.path()) {
                newest = newest.max(t);
            }
        }
    }
    Some(newest)
}

fn newer_than(made: &Path, source: &Path) -> bool {
    match (modified(made), modified(source)) {
        (Some(m), Some(s)) => m >= s,
        _ => false,
    }
}

fn copy_dir(from: &Path, to: &Path) -> Result<()> {
    std::fs::create_dir_all(to).map_err(|e| io(to, &e))?;
    for entry in std::fs::read_dir(from).map_err(|e| io(from, &e))?.flatten() {
        let (src, dst) = (entry.path(), to.join(entry.file_name()));
        if src.is_dir() {
            copy_dir(&src, &dst)?;
        } else {
            std::fs::copy(&src, &dst).map_err(|e| io(&src, &e))?;
        }
    }
    Ok(())
}

/// Ask Core ML to compile `path`; wait for its answer (the completion handler, on its queue).
fn compile(path: &Path) -> Result<PathBuf> {
    let url = NSURL::fileURLWithPath(&NSString::from_str(&path.to_string_lossy()));
    let (send, receive) = mpsc::channel::<std::result::Result<PathBuf, String>>();
    let handler = RcBlock::new(move |made: *mut NSURL, error: *mut NSError| {
        // SAFETY: Core ML hands either a valid URL or a valid error, alive for this call.
        let answer = match (unsafe { made.as_ref() }, unsafe { error.as_ref() }) {
            (Some(made), _) => made
                .path()
                .map(|p| PathBuf::from(p.to_string()))
                .ok_or_else(|| "the compiled model has no path".to_owned()),
            (None, Some(e)) => Err(e.localizedDescription().to_string()),
            (None, None) => Err("no model and no error".to_owned()),
        };
        // The receiver may have given up waiting: nothing to tell then.
        let _ = send.send(answer);
    });
    // SAFETY: the URL and the block are valid for the call; the block is 'static and owns
    // only a channel's sending end.
    unsafe { MLModel::compileModelAtURL_completionHandler(&url, &handler) };
    receive
        .recv_timeout(COMPILE_WAIT)
        .map_err(|_| {
            Error::CoreMl(format!(
                "{}: Core ML never finished compiling",
                path.display()
            ))
        })?
        .map_err(|e| Error::CoreMl(format!("{}: compiling: {e}", path.display())))
}

impl CoreMlModel {
    /// Compile (once) and load the model at `path` (`.mlpackage`, `.mlmodel` or `.mlmodelc`).
    pub(crate) fn open(path: &Path, units: ComputeUnits) -> Result<Self> {
        if !path.exists() {
            return Err(Error::CoreMl(format!("{} is missing", path.display())));
        }
        let compiled = compiled(path)?;
        autoreleasepool(|_| Self::load(compiled, units))
    }

    fn load(compiled: PathBuf, units: ComputeUnits) -> Result<Self> {
        let url = NSURL::fileURLWithPath(&NSString::from_str(&compiled.to_string_lossy()));
        // SAFETY: plain Objective-C calls on valid objects; errors come back as Result.
        let model = unsafe {
            let config = MLModelConfiguration::new();
            config.setComputeUnits(units.units());
            MLModel::modelWithContentsOfURL_configuration_error(&url, &config)
        }
        .map_err(|e| ns_error("loading the compiled model", &e))?;
        // SAFETY: the description and its dictionaries are valid while the model lives.
        let (input_name, shape, outputs) = unsafe {
            let description = model.modelDescription();
            let inputs = description.inputDescriptionsByName();
            let names = inputs.allKeys();
            if names.count() != 1 {
                return Err(Error::Shape(format!(
                    "expected one input; got {}",
                    names.count()
                )));
            }
            let name = names.objectAtIndex(0);
            let shape = inputs
                .objectForKey(&name)
                .and_then(|d| d.multiArrayConstraint())
                .map(|c| numbers(&c.shape()))
                .unwrap_or_default();
            let outputs = description.outputDescriptionsByName().allKeys();
            (name, shape, outputs.to_vec())
        };
        let size = match shape[..] {
            [1, 3, h, w] if h > 0 && w > 0 => InputSize {
                height: h,
                width: w,
            },
            _ => {
                return Err(Error::Shape(format!(
                    "expected an input of (1, 3, H, W), fixed; got {shape:?}"
                )))
            }
        };
        if outputs.len() != 2 {
            return Err(Error::Shape(format!(
                "expected two outputs (boxes and logits); got {}",
                outputs.len()
            )));
        }
        let dims: Vec<Retained<NSNumber>> = shape
            .iter()
            .map(|&n| NSNumber::new_isize(n as isize))
            .collect();
        // SAFETY: a fresh array of the model's input shape, 32-bit floats.
        let input = unsafe {
            MLMultiArray::initWithShape_dataType_error(
                MLMultiArray::alloc(),
                &NSArray::from_retained_slice(&dims),
                MLMultiArrayDataType::Float32,
            )
        }
        .map_err(|e| ns_error("the input array", &e))?;
        Ok(Self {
            model,
            input_name,
            input,
            outputs,
            size,
            units,
        })
    }

    pub(crate) fn input_size(&self) -> InputSize {
        self.size
    }

    /// Run the model on `input` (preprocessed: (1, 3, H, W), row-major); return
    /// (boxes, logits, classes), as ONNX Runtime's `dets` and `labels`.
    pub(crate) fn run(&mut self, input: &[f32]) -> Result<(Vec<f32>, Vec<f32>, usize)> {
        autoreleasepool(|_| {
            self.fill(input)?;
            let value = unsafe { MLFeatureValue::featureValueWithMultiArray(&self.input) };
            let keys: [&NSString; 1] = [&self.input_name];
            let values: [&MLFeatureValue; 1] = [&value];
            let features = NSDictionary::from_slices(&keys, &values);
            // SAFETY: an NSDictionary<NSString, MLFeatureValue> is an
            // NSDictionary<NSString, AnyObject>: the values are objects.
            let features: Retained<NSDictionary<NSString, AnyObject>> =
                unsafe { Retained::cast_unchecked(features) };
            // SAFETY: valid objects; errors come back as Result.
            let provider = unsafe {
                MLDictionaryFeatureProvider::initWithDictionary_error(
                    MLDictionaryFeatureProvider::alloc(),
                    &features,
                )
            }
            .map_err(|e| ns_error("the input features", &e))?;
            let answer = unsafe {
                self.model
                    .predictionFromFeatures_error(ProtocolObject::from_ref(&*provider))
            }
            .map_err(|e| ns_error("predicting", &e))?;
            let mut read = self
                .outputs
                .iter()
                .map(|name| read_output(&answer, name))
                .collect::<Result<Vec<Output>>>()?;
            let at = read
                .iter()
                .position(|o| o.shape.last() == Some(&4))
                .ok_or_else(|| Error::Shape("no output ends in 4 (the boxes)".into()))?;
            let boxes = read.remove(at);
            let logits = read.remove(0);
            let classes = logits.shape.last().copied().unwrap_or(0);
            Ok((boxes.values, logits.values, classes))
        })
    }

    /// Copy the picture's numbers into the reused input array, as its strides lay them out.
    fn fill(&mut self, input: &[f32]) -> Result<()> {
        let needed = 3 * self.size.height * self.size.width;
        if input.len() != needed {
            return Err(Error::Shape(format!(
                "input: {} numbers, the model takes {needed}",
                input.len()
            )));
        }
        let packed = Cell::new(false);
        let block = RcBlock::new(
            |bytes: NonNull<std::ffi::c_void>, size: isize, strides: NonNull<NSArray<NSNumber>>| {
                // SAFETY: Core ML hands the strides, valid for the call.
                let strides = numbers(unsafe { strides.as_ref() });
                let contiguous = [
                    needed,
                    self.size.height * self.size.width,
                    self.size.width,
                    1,
                ];
                if strides == contiguous && usize::try_from(size).unwrap_or(0) >= needed * 4 {
                    // SAFETY: the buffer holds at least `needed` f32s (checked above), and
                    // is ours to write for the duration of the block.
                    let out = unsafe {
                        std::slice::from_raw_parts_mut(bytes.as_ptr().cast::<f32>(), needed)
                    };
                    out.copy_from_slice(input);
                    packed.set(true);
                }
            },
        );
        // SAFETY: the block lives through the call; Core ML calls it once, synchronously.
        unsafe { self.input.getMutableBytesWithHandler(&block) };
        drop(block);
        if packed.get() {
            Ok(())
        } else {
            Err(Error::CoreMl(
                "the input array isn't packed row-major: not supported".into(),
            ))
        }
    }
}

/// One output by name, row-major, as 32-bit floats (from 32-bit, 16-bit or 64-bit).
fn read_output(answer: &ProtocolObject<dyn MLFeatureProvider>, name: &NSString) -> Result<Output> {
    // SAFETY: valid objects from Core ML's answer.
    let array = unsafe { answer.featureValueForName(name) }
        .and_then(|v| unsafe { v.multiArrayValue() })
        .ok_or_else(|| Error::Shape(format!("output {name} isn't an array")))?;
    let (shape, strides, kind) = unsafe {
        (
            numbers(&array.shape()),
            numbers(&array.strides()),
            array.dataType(),
        )
    };
    let values = Cell::new(None);
    let block = RcBlock::new(|bytes: NonNull<std::ffi::c_void>, size: isize| {
        let size = usize::try_from(size).unwrap_or(0);
        // SAFETY: Core ML hands `size` readable bytes, valid for the call; each slice is
        // that many bytes of its element type.
        values.set(unsafe {
            match kind {
                MLMultiArrayDataType::Float32 => gather(
                    std::slice::from_raw_parts(bytes.as_ptr().cast::<f32>(), size / 4),
                    &shape,
                    &strides,
                ),
                MLMultiArrayDataType::Float16 => gather(
                    std::slice::from_raw_parts(bytes.as_ptr().cast::<u16>(), size / 2),
                    &shape,
                    &strides,
                )
                .map(|v| v.into_iter().map(f16_to_f32).collect()),
                MLMultiArrayDataType::Double => gather(
                    std::slice::from_raw_parts(bytes.as_ptr().cast::<f64>(), size / 8),
                    &shape,
                    &strides,
                )
                .map(|v| v.into_iter().map(|x| x as f32).collect()),
                _ => None,
            }
        });
    });
    // SAFETY: the block lives through the call; Core ML calls it once, synchronously.
    unsafe { array.getBytesWithHandler(&block) };
    drop(block);
    let values = values.into_inner().ok_or_else(|| {
        Error::Shape(format!(
            "output {name}: {kind:?} of {shape:?} with strides {strides:?} can't be read"
        ))
    })?;
    Ok(Output { shape, values })
}
