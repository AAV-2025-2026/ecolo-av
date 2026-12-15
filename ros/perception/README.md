# ros/perception

## Overview

Pictures, lidar and radar become things the car can act on: objects, stop signs, lane
lines, a flat scan and obstacle points. Drivers and navigation read these; perception never
commands the car itself, except through the stop-sign lock.

## Subdirectories & Boundaries

| Package | What it does | Main output |
|---|---|---|
| [aav_detector_py](./aav_detector_py/README.md) | object detection (RF-DETR Nano; YOLO as an option), camera obstacles, and the stop-sign watcher's rules in Python (`stop_sign.py`) | `/perception/detections`, `/perception/camera_obstacles` |
| [aav_stop_sign](./aav_stop_sign/README.md) | `stop_sign_watcher` in Rust, the default since 17 Nov, the only one since 22 Nov (the Python removed): twist_mux's stop-sign lock and the sign's point | `/perception/stop_sign`, `/perception/stop_sign/distance` |
| [aav_detector](./aav_detector/README.md) | the detector in Rust, a challenger (`detector_impl:=rust`): RF-DETR's ONNX through ONNX Runtime, Core ML on a Mac | the same as `aav_detector_py`'s `detector` |
| [aav_lane_finder](./aav_lane_finder/README.md) | `lane_finder` in Rust, no OpenCV, the default since 18 Nov: the classic lane finder on the front left camera; its launch file, config and Python maths (classic OpenCV, the Rust's yardstick) | `/perception/lane/geometry` |
| [aav_lane_finder_learned](./aav_lane_finder_learned/README.md) | the learned lane finder, a challenger (`lane_finder_impl:=learned`): our UFLD-v2-style model, trained on Ravensim's pictures, through ONNX Runtime (Core ML on a Mac) | the same as `aav_lane_finder` |
| [aav_lane_geometry](./aav_lane_geometry/README.md) | the `LaneGeometry` message (the 2025-26 team's; their lane follower removed 19 Nov, TODO 264) | the message |
| [aav_voxels_py](./aav_voxels_py/README.md) | a trial (`voxels:=true`): the lidar's cloud as 0.25 m cubes over the fitted road, for the costmap instead of the scan | `/perception/voxels/cubes`, `/perception/voxels/ground` |
| [aav_voxels](./aav_voxels/README.md) | the same `voxels` node in Rust, a drop-in (`voxels_impl:=rust`): the same cubes, 8 times faster | the same as `aav_voxels_py` |
| [aav_voxel_map](./aav_voxel_map/README.md) | the simulator's default since 15 Dec, the car's challenger (TODO 22, `voxel_map:=`): the one voxel map, live in odom; its cubes feed the local costmap, never a safety lock | `/perception/voxel_map/cubes`, `/perception/voxel_map/ground` |
| [aav_lidar](./aav_lidar/README.md) | `lidar_scan` in Rust: flattens the lidar's cloud into a 720-ray scan for the costmap and the stop zone; and the flat scan's maths in Python (`scan.py`, `ground.py`), which launch files, `aav_voxels_py` and tools import | `/sensors/lidar/scan` |
| [aav_things](./aav_things/README.md) | a trial (`things:=true`): the cubes grouped into things, each tracked by a Kalman filter (the radar's speed too) and remembered a few seconds unseen; Rust (the Python removed 20 Nov) | `/world/things` |
| [aav_radar_clusters](./aav_radar_clusters/README.md) | Rust DBSCAN on the radar points | `/perception/radar/clusters` |
| [aav_lidar_group](./aav_lidar_group/README.md) | `lidar_scan`, `voxels`, `things` and `radar_clusters` in one program (`lidar_group:=true`, the default since 13 Dec): the same nodes and topics, the cloud read once, the cubes and clusters handed to `things` in memory | the four nodes' topics |

## Invariants

- Logic modules have no ROS imports and their own tests.
- The stop-sign lock (twist_mux priority 30) holds navigation, the point driver and the AI slot only, never a person.
- Camera and lidar positions come from `vehicle.yaml`, through the launch files. Run
  without its launch file, the lane finder falls back to positions written in its code.

## Side Effects

- Publishes the topics above; the detector loads a model from `models/` and uses the GPU.

## Verification

- Run: `pixi run test` (or `colcon test --packages-select <pkg>` after `pixi run build`).
