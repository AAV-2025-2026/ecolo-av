# aav_lane_finder

## Overview

`lane_finder` in Rust (rclrs): the classic lane finder, a port of `aav_lane_finder`'s
Python node (removed 22 Nov). The same node name, topics, QoS, parameters and answers. Ben, 18 Nov: "the aav_lane_finder
might be nice to have since it helps the car stay on the correct side"; Rust where
possible, for trust and speed on the car's ARM computers.

```
/sensors/camera/front_left/image_raw ─► bird's-eye warp ─► paint mask ─► sliding windows
/sensors/camera/front_left/camera_info ─┘ (one look-up table          │
                                           per lens)                   ▼
                     /perception/lane/geometry ◄── the lane ◄── a fit per line
                     /perception/lane/image (debug_image) ◄─┘
```

**The default** wherever the lane finder runs (`lane:=true`, `lane_pose:=true`, the car's
`lane`, bench `lane:=true`). The Python node was removed on 22 Nov (Ben: "lets start
removing the python fall back after being tested enough times"; tag
`save/python-fallbacks-1`); `aav_lane_finder` keeps the launch file, the config and the
Python maths, so `gen_vectors.py` and the node test still run.

No OpenCV: the warp, the mask and the windows are a few loops, and the fit is `nalgebra`'s
SVD. So it builds anywhere `cargo` does, the car kit included, with nothing in C++.

What it does, step by step, and every parameter: `aav_lane_finder`'s README.

**A learned finder, the challenger** (TODO 262b): [aav_lane_finder_learned](../aav_lane_finder_learned/README.md),
`lane_finder_impl:=learned`, our UFLD-v2-style model through ONNX, behind the same topic.
It uses this package's `lane-core` for the lens, the mount and the fits (`Picture::rgb`
and `Distortion::apply` are public for it).

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/lane-core` | the warp, the paint mask, the windows, the fits, the lane, the debug picture | no: `cargo test` on any laptop |
| `crates/lane-node` | the node, binary `lane_finder` | yes (rclrs 0.8, `ros-env` 0.3) |

### `lane-core`

| Module | Holds | From |
|---|---|---|
| `birds_eye` | `Lens`, `Distortion`, `Mount`, `Grid`, `BirdsEye` (`warp`, `nearest_seen`), `project`, `rotation` | `birds_eye.py`; OpenCV's `projectPoints` and fixed-point `remap` |
| `lines` | `Settings`, `Line`, `Paint`, `paint_of`, `Lane`, `Window`, `Mask`, `View`, `LaneFinder`, `paint_mask`, `starts`, `follow`, `fit_line`, `lane_from`, `centre_y` | `lane_lines.py`; numpy's `polyfit`, `convolve`, `linspace` |
| `draw` | `draw`, `Drawing`: the debug picture | `lane_lines.py`'s `draw` |
| `picture` | `Picture` (borrowed, any stride), `Encoding` (an enum), `Bev` | new |
| `font` | a 5 x 7 font: the characters the debug picture writes | new |

### Node `lane_finder`

The same as `aav_lane_finder`'s (its README): topics, QoS (pictures and camera_info
reliable, the newest only), parameters with the same names and defaults. It reads
`aav_lane_finder`'s `config/lane_finder.yaml`; `aav_lane_finder`'s launch file starts it.

Pictures in `rgb8`, `bgr8`, `rgba8`, `bgra8` or `mono8`. The debug picture is `bgr8`.

## How it matches the Python

`gen_vectors.py` runs the Python modules on the pictures in
`crates/lane-core/tests/pictures/` and writes `vectors.json`; `tests/vectors.rs` runs the
Rust on the same pictures. The noisy ones get their noise from one small generator that
both languages share, so the PNGs stay small.

| Pictures | What |
|---|---|
| made up (`aav_lane_finder`'s `test/scenes.py`) | straight, offset, turned, curved left, right and tight, dashed, dashed on a curve, one side missing (each side), a yellow line (each side), no lines, night (found) and too dark (not found), a wide lane, noise on three of them; a run of 20 that teaches a 3 m lane, then one line; a camera higher and tilted, one turned and rolled; a `plumb_bob` lens and a `rational_polynomial` one; other settings and grid |
| Ravensim | front left camera frames, University Drive (`test/capture_frames.py`) |

What must agree, and how closely: what matters for driving.

| What | Allowed | Largest difference seen |
|---|---|---|
| each line found or not, its paint, the curve's direction | the same | the same |
| offset, lane width, the width it remembers | 2 cm | 7e-15 m |
| each line's heading at the look-ahead, steering hint | 0.5° | 2e-15 rad |
| each line's curvature | 0.001 1/m | 3e-16 1/m |
| each line's confidence | 0.02 | 2e-16 |
| the paint mask's pixels, the view's grey sum | 0.5 % | 0 (the same pixels) |
| where a ground point lands in the picture | 1e-6 px | 1e-13 px |

The warp gives OpenCV's grey levels exactly: it uses OpenCV's own fixed point (places to
1/32 of a pixel, rounded half to even from a float32; weights in 2^15ths). So the masks are
the same pixels, and the rest agrees to rounding.

## Measured

Ravensim, the campus, University Drive (`measure lane`: lane keeping, 150 s, 219 m), cameras
on, on a MacBook (M-series). The Rust node ran as the default; the Python one beside it as
`lane_finder_py` on the same pictures (`/perception/lane/geometry_py`). CPU from `ps`
over 60 s, both at once, about 10 pictures a second.

| | Python | Rust |
|---|---|---|
| CPU | 17.4 % of a core | **3.7 %** |
| memory | 175 MB | **37 MB** |
| lanes on the same 1,535 pictures | | the same: lines found in all, both in 965; offset within 6e-14 m |

The drive itself (Rust steering): 1.9 cm from the lane's centre on average, 3.0 cm RMS,
the lane never lost.

## Where it differs, on purpose

| | Python | Rust |
|---|---|---|
| The debug picture | OpenCV's anti-aliased lines, Hershey text | plain lines, a 5 x 7 font; the same layout, sizes and colours |
| A distortion with the wrong number of coefficients | OpenCV raises on every picture: none published | a warning; the lens without distortion |
| A tilted-sensor distortion (14 coefficients) | OpenCV's | refused as above (no camera of ours has one) |
| A parameter both in a file under the node's name and under `/**` (`-p`, or a launch dict with no namespace) | rclpy: the later one wins | rclrs: the node's name wins. `lane_finder.launch.py` gives the node `namespace='/'`, so its dict is written under `/lane_finder` and wins in both (`debug_image:=true` checked with each) |

## Invariants

- The same answers as the Python modules: `tests/vectors.rs` reads `vectors.json`, which
  `gen_vectors.py` writes from them. Change one, change both, write the vectors again.
- One `lane_finder` runs: this one, or the learned challenger (`lane_finder_impl:=learned`).
- `lane-core` has no ROS and no OpenCV; `cargo fmt` and `cargo clippy -D warnings` clean.
- REP-103: x forward, y left, metres; the offset + when the car is left of the centre.

## Verification

```sh
cd ros/perception/aav_lane_finder && pixi run cargo test -p lane-core
pixi run python ros/perception/aav_lane_finder/gen_vectors.py   # after changing the Python
pixi run build && colcon test --packages-select aav_lane_finder
```

## The Python half: the launch file, the config and the maths

Until 13 Dec a package of its own (the Python `aav_lane_finder`, beside the Rust `aav_lane_finder_rs`); merged into this one, which installs both. The Python has no node: its modules are the Rust's yardstick in the tests.

### Overview

The lane finder's launch file, its config, and its maths in Python (classic OpenCV, no
model). The node that runs is Rust: [aav_lane_finder](../aav_lane_finder/README.md).
It publishes `/perception/lane/geometry`, which our costmap draws as lane costs
(`lane_source:=camera`, TODO 264) and `aav_lane_pose_py` reads as a sideways pose.

| Here | What |
|---|---|
| `launch/lane_finder.launch.py` | starts `lane_finder`: Rust, or the learned challenger |
| `config/lane_finder.yaml` | the node's parameters (every finder reads it) |
| `birds_eye.py`, `lane_lines.py` | the maths, no ROS: the Rust's yardstick (`aav_lane_finder`' `gen_vectors.py` and node test import them) |

The Python node (`lane_finder.py`) was removed on 22 Nov 2026 (Ben: "lets start removing
the python fall back after being tested enough times"; git tag `save/python-fallbacks-1`).

For each picture, the finder does this:

1. warp it to a bird's-eye view of a flat road (`birds_eye.py`);
2. mask the paint: brighter than the road on both sides, and narrow;
3. climb each line with sliding windows;
4. fit y = a x² + b x + c per line, in `base_link` metres;
5. work out the car's offset from the lane's centre, the lane width and each radius;
6. say each line's paint: yellow (little blue against its red and green) or white
   (`paint_of`, `yellow_ratio`). A grey camera sees every line white.

A model can replace it, behind the same topic: the learned finder,
[aav_lane_finder_learned](../aav_lane_finder_learned/README.md) (`lane_finder_impl:=learned`,
a challenger).

`lane_finder_impl:=` (this launch file, `sim.launch.py`, `car.launch.py`,
`bench.launch.py`) takes `rust` (the default since 18 Nov) or `learned`.

### Interface

#### Node `lane_finder` (in `aav_lane_finder`)

| In / out | Topic | Type |
|---|---|---|
| in | `/sensors/camera/front_left/image_raw` | `sensor_msgs/Image`, reliable, depth 1 |
| in | `/sensors/camera/front_left/camera_info` | `sensor_msgs/CameraInfo`: focal length, centre, distortion |
| out | `/perception/lane/geometry` | `aav_lane_geometry/LaneGeometry`, one per picture, `base_link`, the picture's stamp |
| out | `/perception/lane/image` (only with `debug_image`) | `sensor_msgs/Image`: the bird's-eye view and what was found |

#### Parameters

| Parameter | Default | Means |
|---|---|---|
| `camera_xyz`, `camera_rpy` | from `vehicle.yaml` (launch); without it [1.80, 0.29, 1.20], [0, 0, 0] | the camera's place on the car: m, rad |
| `wheelbase` | from `vehicle.yaml` (launch); without it 1.57 | m, for `steering_hint` |
| `yellow_ratio` | 0.75 | a line is yellow when its blue is below this share of the lower of its red and green |
| `focal_px` | 343 px | only until CameraInfo arrives |
| `use_camera_info` | true | false: always use `focal_px` |
| `x_min`, `x_max`, `y_max`, `resolution` | 4 m, 16 m, 4 m, 0.05 m | the patch of road the view covers |
| `paint_contrast`, `paint_width` | 40 grey levels, 0.30 m | what counts as paint |
| `lane_width` | 3.5 m | assumed until both lines are seen |
| `lookahead` | 3.0 m | where the offset is measured, ahead of `base_link` |
| `min_confidence` | 0.3 | below it, a line isn't detected |
| `debug_image` | false | publish `/perception/lane/image` |

Every field of `Settings` in `lane_lines.py` is also a parameter (`windows`,
`window_margin`, `min_pixels`, `min_span`, `fit_scale`, `min_lane_width`, `max_lane_width`).

#### Launch and modules

- `launch/lane_finder.launch.py [lane_finder_impl:=rust]`: the node (Rust, or learned), with
  `config/lane_finder.yaml` and the camera's place from `aav_description`'s `vehicle.yaml`.
  `bench.launch.py lane:=true` starts it with lane keeping.

| Module | No ROS? | Holds |
|---|---|---|
| `birds_eye.py` | yes | `Lens`, `Mount`, `Grid`, `BirdsEye`, `project`, `rotation` |
| `lane_lines.py` | yes | `Settings`, `Line`, `Lane`, `LaneFinder`, `paint_mask`, `follow`, `fit_line`, `lane_from`, `paint_of`, `draw` |

`test/scenes.py` draws the made-up lanes the tests (and `aav_lane_finder`'s vectors) use:
solid or dashed (`dash=`), straight or bent, either line missing, a line yellow (`yellow=`).

### Invariants

- `birds_eye.py` and `lane_lines.py` have no ROS imports, and their own tests.
- REP-103: x forward, y left, metres.
- `vehicle_offset_m` is + when the car is left of the lane's centre, measured `lookahead`
  m ahead (a PID on the offset at the rear axle weaves).
- A radius of 9999 m means straight, or not seen. Over 500 m counts as straight
  (`curve_direction` 0).
- The camera's place and the wheelbase come from `vehicle.yaml` when the launch file
  starts it. Run any other way, the node uses the fallbacks written in its code (above).
- CameraInfo is used only when it matches the picture's size; else `focal_px`.
- A bad picture is logged and skipped; it never stops the node.

### Side Effects

- The launch file starts the node, which publishes the topics above. The modules: none.

### Verification

```sh
cd ros/perception/aav_lane_finder && python3 -m pytest -q      # the logic, no ROS
pixi run build && colcon test --packages-select aav_lane_finder && colcon test-result --verbose
```

`tools/test.sh` runs the first; `pixi run test` runs everything. In Ravensim:
`pixi run virtualcar lanes:=camera`.
