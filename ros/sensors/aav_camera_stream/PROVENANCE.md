# Provenance

Ported for `ecolo-av` on 2026-11-18: a Rust rewrite of our own Python node and modules,
`aav_camera_stream_py` (`ros/sensors/aav_camera_stream_py` at commit `c6b40fe9`). The Python
stays, selectable with `camera_stream_impl:=python`, and runs whenever a detector or
`decoder:=opencv` is asked for.

| Part | From |
|---|---|
| `crates/stream-core/src/decoders.rs` | `decoders.py`: `check`, the GStreamer presets, `ffmpeg_command`, `gst_command`, `command`, `pixi_gst`, `gst_works`, `choose`, `child_env`. Python's `str.format` (four names) and `shlex.split` (POSIX mode) rewritten for the pipelines |
| `crates/stream-core/src/pipe.rs` | `decoders.py`'s `PipeSource`: the child in its own process group, stopped by `killpg` |
| `crates/stream-core/src/reader.rs` | `reader.py`'s `Reader` |
| `crates/stream-core/src/latest.rs` | `latest.py`: `Latest`, `Rate`, `Delays`, `stamp_ns`; `next_pause` is `reader.py`'s retry rule |
| `crates/stream-core/src/lens.rs` | `lens.py`: `Lens`, `parse_ini`, `parse_yaml`, `load`, `scaled`, `identity`, `projection`, `Undistorter`. OpenCV's `getOptimalNewCameraMatrix`, `undistortPoints` (5 rounds), `invert` (3x3 closed form), `initUndistortRectifyMap` to `CV_16SC2` and `remap` `INTER_LINEAR` with a black border (Apache-2.0; the formulas, not its code); the fixed-point remap is `aav_lane_finder`'s `Tap` |
| `crates/stream-core/src/timecode.rs` | `timecode.py` |
| `crates/stream-core/src/models.rs` | `models.py`'s detector names only (no models) |
| `crates/stream-core/src/preview.rs` | `camera_stream.py`'s `preview`: OpenCV's `INTER_AREA` shrink as area averaging; JPEG by the `jpeg-encoder` crate |
| `crates/stream-node` | `camera_stream.py`: the same name, topics, QoS, parameters, diagnostics, logs. `params.rs` is `aav_lane_finder`'s, with text |
| `gen_vectors.py`, `crates/stream-core/tests/vectors.rs` | new: the Python modules' answers |
| `test/test_camera_stream_node.py` | new |

Why no OpenCV, GStreamer or FFmpeg crate: the decoders stay child programs (JetPack's
`gst-launch-1.0` on the Orin), and the `opencv` crate binds C++ through clang at build
time, which the car kit's offline ARM build can't count on.

## Changes

- 2026-11-18: written; the Python's answers in the vectors, both nodes on the same test
  stream.
- 2026-12-03: `source:=stands` (SensorSource STANDS, the real car on its stands; the
  digital twin, step 6), as the Python's `SOURCES`.

**13 Dec 2026 (Ben: "the final cleanup for real"):** moved from `ros/sources/aav_camera_stream_rs` to `ros/sensors/aav_camera_stream` (the folders by the car's parts), and renamed `aav_camera_stream_rs` → `aav_camera_stream` (the Rust node takes the plain name). No code changed.
- 2026-12-17 (TODO 2a, Ben: "worth moving to rust now even on the orin"): the Python
  node and its package `aav_camera_stream_py` removed (tag
  `save/camera-stream-detector-py-2026-12-17`). Moved in here: its launch file (Rust
  only), `config/cameras.yaml` and the calibrations folder, `pi/` (the camera Pi's
  MediaMTX), and its modules (`decoders.py`, `latest.py`, `lens.py`, `models.py`,
  `reader.py`, `timecode.py`) as the yardstick in `aav_camera_stream/`, never installed;
  their tests. `calibration.py` went to `tools/camera_calibration_board.py`. The node runs
  no model (`detector:=none` only, now the default); new `publish_detections` (default
  true): false where the detector reads every stream's pictures.
