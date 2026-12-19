# aav_camera_stream

## Overview

`camera_stream` in Rust (rclrs): one node per camera Pi stream. The only one since
17 Dec (Ben: "worth moving to rust now even on the orin"); the Python node,
`aav_camera_stream_py`, went that day (tag `save/camera-stream-detector-py-2026-12-17`).

It runs **no model**. On the car the detector (`aav_detector`) reads its pictures.

```
camera Pi: MediaMTX ─RTSP H.264─> decoder ─> undistort ─> /sensors/camera/<c>/image_raw ─> detector
                                 (child)    (stream-core)  /sensors/camera/<c>/camera_info
                                                           /perception/detections (empty; see below)
```

| Runs here | Elsewhere |
|---|---|
| the decoders (ffmpeg, gst-nvidia, gst-soft, gst-mac) as child programs | the detector: `aav_detector` (Rust), on `image_raw` |
| `decoder:=auto`'s choice, `gst-inspect` checks, Pixi's paths kept from JetPack's GStreamer | the checkerboard: `tools/camera_calibration_board.py`, `pixi run calibrate-camera` |
| newest frame only, restarts with a growing pause, rates, delays, stamps | |
| calibration files, scaling, undistortion (OpenCV's maths, ported), `camera_info` | |
| the time code, the preview JPEG, `/diagnostics`, `/system/source` | |

`decoder:=opencv` (OpenCV in the Python process) went with the Python node.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/stream-core` | `decoders`, `pipe`, `reader`, `latest`, `lens` (the remap shared between up to 4 threads, as OpenCV's), `timecode`, `preview`, `models` | no: `cargo test -p stream-core` |
| `crates/stream-node` | the node, binary `camera_stream` | yes (rclrs 0.8, `ros-env` 0.3) |

colcon builds it through `CMakeLists.txt` (`cargo build --release --locked`).
`Cargo.lock` is in git: the car kit vendors its crates for the offline ARM build.

### Other files

| File | Holds |
|---|---|
| `launch/camera_stream.launch.py` | one node per camera; its docstring lists every argument |
| `config/cameras.yaml` | each camera's frame and calibration file |
| `config/calibrations/` | the lens files (`pixi run calibrate-camera`) |
| `pi/` | the camera Pi's MediaMTX settings |
| `aav_camera_stream/*.py` | the Python yardstick (never installed): `gen_vectors.py` runs it |

### Node `camera_stream` (runs as `camera_stream_<camera>`)

| Out | Type | Notes |
|---|---|---|
| `/sensors/camera/<camera>/image_raw` | `sensor_msgs/Image` | bgr8, with `publish_image` |
| `/sensors/camera/<camera>/camera_info` | `sensor_msgs/CameraInfo` | the undistorted lens, with each picture (with a calibration) |
| `/perception/detections` | `vision_msgs/Detection2DArray` | with `publish_detections` (default true): one per picture, no boxes, for the sensor watchdog |
| `/perception/camera/<camera>/preview/compressed` | `sensor_msgs/CompressedImage` | JPEG, `preview_width` wide, every `preview_period` s |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz |
| `/system/source` | `aav_interfaces/DataSource` | latched |

**`publish_detections`.** `car.launch.py` sets it false once the detector reads every
streamed camera: the detector's boxes are then the only detections, so a silent detector
is seen by the watchdog's `<camera>_stream` rules. Where no detector runs, the streams'
empty ones keep those rules fed.

`detector` takes `none` only. Any other stops the node and says the detector reads the
pictures.

## Invariants

- The logic lives in `stream-core`, with no ROS and no OpenCV, and its own tests.
- `gen_vectors.py` runs the Python modules; `tests/vectors.rs` must give their answers:
  command lines, choices, frames, rates, delays, stamps, time codes, lenses, undistorted
  pictures (floats to 1e-12; pictures grey level by grey level).
- The decoder runs in its own process group, stopped by group (SIGTERM, then SIGKILL).

## Side Effects

- Starts a decoder child program (ffmpeg or `gst-launch-1.0`); opens the RTSP stream.
- Reads the calibration file, if given.

## Verification

```sh
cd ros/sensors/aav_camera_stream && cargo test -p stream-core      # no ROS
pixi run python ros/sensors/aav_camera_stream/gen_vectors.py        # after a Python change
pixi run build && colcon test --packages-select aav_camera_stream
```

`cargo run --release -p stream-core --example undistort_time` times one 720p picture's
undistortion (0.8 ms on a Mac; OpenCV 0.9) and preview.
`test/test_camera_stream_node.py` runs the node on a GStreamer test pattern;
`test/test_launch_reaches_node.py` checks the launch file's values reach it. End to end
with MediaMTX: `pixi run measure stream`.
