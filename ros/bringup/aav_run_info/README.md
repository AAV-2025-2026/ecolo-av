# aav_run_info

## Overview

Says which algorithms this run uses, in words, for the screens. The launch knows its
choices (`planner:=`, `tracker:=`, `voxels:=`, `ndt:=`...); nothing else published them.
The developer window's **ALGORITHMS** tab shows them.

```
sim.launch.py / car.launch.py ──(parameters)──▶ run_info ──▶ /system/algorithms ──▶ cockpit
```

## Interface

### Node `run_info`

| In / out | Topic | Type |
|---|---|---|
| out | `/system/algorithms` | `diagnostic_msgs/DiagnosticStatus`, latched, again every 2 s |

The message: `name` algorithms, `level` OK, `message` one short line
(`own, mpc, voxels, NDT scored`), `hardware_id` the run (`sim world:=road`), and one
`values` row each:

| Row | Example |
|---|---|
| run | `sim world:=test_lot` |
| planner | `ours in Rust (aav_planner: the lattice, ...)` |
| path follower | `mpc (aav_mpc)` |
| obstacles | `lidar scan + radar`, or `voxels: the lidar as 0.25 m cubes (trial)` |
| local EKF, global EKF | their inputs: `wheels, IMU`, `+ NDT pose (trial)` |
| NDT, AMCL | `off`, `on, scored only`, or `on, into the global EKF` |

| Parameter | Default | Means |
|---|---|---|
| `profile` | `sim` | the run, in words |
| `nav` | true | navigation runs |
| `planner`, `tracker` | own, mpc | as `vehicle.py` names them |
| `lidar`, `radar`, `voxels` | false | what navigation sees obstacles with |
| `amcl`, `ndt`, `ndt_ekf` | false | the trial localizers |
| `period` | 2.0 s | how often it says it again |
| `watch`, `trace`, `trace_dir` | off | [aav_watch](../aav_watch/README.md): with `watch:=true`, `/system/run_info/health` (its timer's run time, what it sent) |

### Crates (Rust; the Python went on 15 Dec, git tag `save/python-fallbacks-2026-12-15`)

| Crate | ROS? | Holds |
|---|---|---|
| `crates/run-info-core` | no: `cargo test` on any laptop | `Switches` (the parameters), `Choices` (`TryFrom<Switches>`: refuses unknown names and voxels without a lidar), `Planner`, `Tracker`, `Use`, `rows()`, `summary()` |
| `crates/run-info-node` | yes (rclrs 0.8, `ros-env` 0.3) | the node, binary `run_info` |

colcon builds it through `CMakeLists.txt`: `cargo build --release --locked`.

## Invariants

- It says what the launch **asked for**, not what is alive. What actually follows shows on
  `/drivers/nav/track/status`.
- Every planner and tracker `vehicle.py` knows has words here (`run-info-core`'s
  `it_knows_the_launchs_planners_and_trackers`; change both together).
- `sim.launch.py` always starts it; `car.launch.py` where Nav2 runs.

## Side Effects

- Publishes `/system/algorithms`. Nothing else.

## Verification

```sh
cd ros/bringup/aav_run_info && cargo test -p run-info-core   # the words, no ROS (tools/test.sh)
ros2 topic echo --once /system/algorithms             # against a running sim
```
