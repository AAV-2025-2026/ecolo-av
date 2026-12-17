# aav_detector

## Overview

The object detector in Rust (rclrs): a **drop-in challenger** for `aav_detector_py`'s Python
node. RF-DETR Nano: on a Mac through Core ML itself (a `.mlpackage`, objc2's bindings;
17 Dec), elsewhere exported to ONNX and run by ONNX Runtime through the `ort` crate (Ben,
16 Nov, TODO 243). The same node name, parameters and topics. The Python stays the
default. Why, and the numbers: [docs/onnx.md](../../../docs/onnx.md).

```
image (the front camera) ──► detector (Rust) ──► /perception/detections
                                  └────────────► /perception/detections/image (boxes outlined)
```

Pick it with `detector_impl:=rust` (`detector.launch.py`; `sim.launch.py` with
`perception:=true`). It reads `models/rf-detr-nano.mlpackage` on a Mac (`tools/export_model.py
--format coreml`), else `models/rf-detr-nano.onnx` (`--format onnx`); neither is in git.

| Where | Runs on | Tested |
|---|---|---|
| a Mac (`backend:=auto`, the default) | Core ML itself: all compute units, its own split | [[works]] same boxes as the Python; 7 ms, half a core, 0.26 GB ([numbers](../../../docs/detector-test.md#the-rust-detector-on-core-ml-itself-17-dec)); a stop sign from a saved picture through the node |
| a Mac (`backend:=ort device:=coreml`) | ONNX Runtime's Core ML provider: 802 of 808 nodes | [[works]] same boxes as the Python; Ravensim's stop sign; 1.7 GB |
| any computer | the CPU provider | [[works]] same boxes as the Python |
| the Orin | TensorRT's provider (`-DDETECTOR_FEATURES=tensorrt`) | [[untested]] the Rust compiles; never linked or run |

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/detector-core` | resize, normalise, decode, labels, outlines, which runtime (`backend.rs`), Core ML's padded arrays (`strided.rs`); with `--features ort`, the ONNX model; with `coreml-native` (a Mac), the Core ML package (`coreml.rs`) | no: `cargo test` on any laptop |
| `crates/detector-node` | the node, binary `detector` | yes (rclrs 0.8, `ros-env` 0.3) |

colcon builds it through `CMakeLists.txt` (`cargo build --release --locked`; Core ML, both
ways, is in on a Mac). The first build downloads ONNX Runtime (pyke's build, for this computer).

### Node `detector` (runs as `object_detector`)

| In / out | Topic | Type |
|---|---|---|
| in | `image` (launch: `/sensors/camera/front_left/image_raw`) | `sensor_msgs/Image`, rgb8 or bgr8, reliable, depth 1 |
| in | each topic in `extra_images` | the same |
| out | `/perception/detections` | `vision_msgs/Detection2DArray`, the picture's header |
| out | `/perception/detections/image` | `sensor_msgs/Image`: boxes outlined in red, no text |

| Parameter | Default | Means |
|---|---|---|
| `detector` | `rfdetr` | `rfdetr` only (YOLO is the Python's) |
| `backend` | `auto` | this node's own: `auto` (Core ML itself on a Mac, unless `device` or `model` asks for ONNX Runtime, or the `.mlpackage` is missing; else ONNX Runtime), `coreml`, `ort`. Its launch argument is `detector_backend` (17 Dec): a plain `backend` took the geofence's (`sim`) in sim.launch.py, and the node stopped |
| `model` | empty | an `.onnx` or a `.mlpackage`; empty = `models/rf-detr-nano.mlpackage` (Core ML) or `.onnx`, from the repo's root |
| `device` | `auto` | ONNX Runtime: `auto`, `cpu`, `coreml` (or `mps`), `cuda`, `tensorrt`. Core ML: `auto`, `coreml`, `mps` (all compute units) or `cpu` |
| `confidence`, `labels`, `publish_image`, `extra_images` | 0.5, empty, true, empty | as the Python's |
| `compressed` | false | true stops the node: JPEG pictures need the Python |

## Invariants

- The same name, topics and messages as the Python node: nothing downstream can tell.
- The maths lives in `detector-core`, with no ROS, and its own tests.
- Only the providers asked for run: `ort`'s own default (Core ML on every Mac, even for
  the CPU) is switched off.

## Side Effects

- Loads `models/rf-detr-nano.mlpackage` or `.onnx`; Core ML and TensorRT keep what they
  compile in `models/rf-detr-nano.cache/` (outside git; Core ML itself in `coreml-native/`:
  0.5 s the first time, then 0.1 s; ONNX Runtime's Core ML: about 30 s, then 6 s).
- Logs the frame rate every 10 s.

## Verification

```sh
cargo test -p detector-core                                   # the maths (tools/test.sh)
cargo test -p detector-core --features ort,coreml,coreml-native   # + the Python's boxes
cargo run --release -p detector-core --features ort,coreml,coreml-native --example timing
pixi run -e ml sim-check --perception --with detector_impl:=rust
```
