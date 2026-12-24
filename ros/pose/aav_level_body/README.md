# aav_level_body

## Overview

**The lidar levelled as the body tilts** (TODO 5c;
[the design](../../../docs/designs/2026-12-18_level-body.md)). The body pitches on its
springs when the car brakes and leans in a turn; the lidar rides it, so its picture of the
road tilts too (the 16 Dec false ground ring). `level_body` measures the body's sway with
the IMU and publishes it as two leaf frames, for `voxel_map` to level its cloud with.
**Off by default** (`level_body:=true`).

```text
 /sensors/imu/data ──┐                      ┌─► /tf  base_link → body → body_lidar
 /vehicle/odom ──────┼─► level_body ────────┤
 /localization/      │   (level-core)       └─► /localization/level_body/status
  odom/local ────────┘                            (the watchdog: WARN only; 0.8's body panel)
```

| Part | How |
|---|---|
| the body's tilt | a small Kalman filter per axis (angle, gyro bias): the gyro predicts, gravity corrects, weighed by `imu_yahboom.yaml`'s measured noise |
| the push taken out | each wheel speed step's Δv/Δt and v·r (the EKF's turn), against the IMU's mean force over that same step (`wheels_lag` back; the EKF's speed only while the wheels are silent, `odom_lag` back); the yaw's lever arms; the body's own turning × the IMU's height above its pivot. No correction while the body turns fast, the jerk is high, or the force is off g (a kerb) |
| the masts | predicted by `car-model`'s springs: the IMU's taken out, the lidar's put on `body_lidar` |
| the road's slope | the tilt's slow part (4 s), learnt only while steady: a hill is not a dipped nose |
| the cap | 3°, and twice the springs' prediction plus 1° |
| stale | no new IMU value for 0.2 s (or odometry for 0.5 s): the frames ease to level over 0.5 s, still published |
| the self-check | each still window (30-60 s): the gyro's offset, each axis's spread, the 10 Hz line, the Allan curve (`car-fit`); WARN only |

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/level-core` | the logic: `filter` (one axis), `body` (`LevelBody`), `frame` (the frames, their history, interpolated at a reading's stamp), `selfcheck`, `settings` (from `vehicle.yaml` and the IMU's model file); `examples/replay.rs`: a hard stop's `raw.json` (`tools/hard_stop.py`) replayed, a CSV of each part against the truth | no: `cargo test -p level-core`; `cargo run --example replay -- raw.json` |
| `crates/level-node` | the node, binary `level_body` | yes (rclrs 0.8, `ros-env` 0.3) |

### Node `level_body`

| Direction | Topic | Type |
|---|---|---|
| sub | `/sensors/imu/data` | `sensor_msgs/Imu`, best effort: each new value (the module repeats each about 4 times) |
| sub | `/vehicle/odom` | `nav_msgs/Odometry`: the wheels' speed, for the push (22 Dec) |
| sub | `/localization/odom/local` | `nav_msgs/Odometry`: yaw rate, yaw (the EKF's, not the raw gyro); its speed only while the wheels are silent: its control term runs it ahead of the wheels when the car is told to stop |
| pub | `/tf` | `base_link → body`, `body → body_lidar`, each new IMU value, stamped with its stamp less `imu_lag`; stale: eased to level, stamped now, 50 Hz |
| pub | `/localization/level_body/status` | `diagnostic_msgs/DiagnosticStatus`, 5 Hz, name `level_body`: the values below |

| Parameter | Default | Means |
|---|---|---|
| `vehicle_yaml`, `imu_model` | `''` | `aav_description`'s `vehicle.yaml` and `config/sensors/imu_yahboom.yaml` when empty |
| `model_checks` | true | the self-check also against the IMU's model file; false in the simulator (its IMU is another) |
| `imu_lag` | -1 | s; -1: `vehicle.yaml`'s `body_springs: imu_lag` |
| `wheels_lag` | -1 | s: how far the wheels' speed runs behind its stamp; -1: `level-core`'s 0 (Ravensim's wheels; the car's: TODO measure). Each wheel step is matched with the IMU's mean force this much earlier, so a stop's start isn't read as tilt |
| `odom_lag` | -1 | s: the same for the EKF's speed, used only while the wheels are silent; -1: `level-core`'s 0.08 (Ravensim's EKF, 18 Dec, before its control term ran) |

The status's values: `state` (WAITING, LEVEL, STALE), `roll`, `pitch` (the body's sway, rad),
`tilt_*`, `pred_*` (the springs'), `slope_*`, `yaw`, `yaw_rate`, `gyro_z`, `capped`,
`still_s`; after a hard stop `step_t`, `step_pitch`, `step_pred` (measured against the
model); after a still window `selfcheck`, `line_10hz`, `offset_x`, `offset_y`, `spread_*`,
`allan_tau`, `allan_gx`... Level WARN: a self-check warning, or STALE.

## Invariants

- **Off by default**; nothing reads its frames unless `voxel_map` is told (`level_body:=true`).
- **No safety lock depends on it**: the stop zone's readers (`lidar_scan`, `voxels`) keep
  their fixed mount; the watchdog only shows its WARN (`stop: false`).
- Never blocks a reader: stale, the frames ease to level and keep coming.
- `level-core` has no ROS; Rust API Guidelines; `cargo fmt` and `cargo clippy -D warnings`
  clean. Every car number from `vehicle.yaml` and the IMU's model file, none copied.

## Verification

```sh
cargo test -p level-core                                     # tools/test.sh runs it
pixi run build && pixi run tools/colcon_test.sh --packages-select aav_level_body
```
