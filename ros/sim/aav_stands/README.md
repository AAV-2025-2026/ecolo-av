# aav_stands

## Overview

**The stands model** (the digital twin, step 7, G5): the real car on its stands, thinking
it drives on the campus. Off by default: `car.launch.py stands_twin:=true`
([the design](../../../docs/designs/2026-12-03_digital-twin.md), section 8).

```text
  /vehicle/odom (rear wheels, in the air) + /ego/actuator_cmd (steering)
            │
            ▼
  stands_twin: car-model's steering + the bicycle ─▶ a pose on the campus (node clock)
            ├─▶ /vehicle/sim/imu ─▶ sim_imu ─▶ /sensors/imu/data_raw
            ├─▶ /vehicle/sim/navsat ─▶ sim_gps ─▶ /sensors/gps/fix          (STANDS)
            └─▶ /vehicle/sim/truth ─┐
  real lidar ─▶ /sensors/lidar/points_raw ─▶ lidar_merge ─▶ /sensors/lidar/points (STANDS)
                                   near: real points < 4 m, less the cut boxes
                                   far:  the campus cast from the twin at the scan's stamp
```

Everything runs on the Orin (DQ6, Ben, 3 Dec: it may run a simulation; it draws nothing).
The laptop only watches. Every topic it feeds is announced **STANDS**: the output mux
takes it only with `target:=stands`, only on the car file's stands slots, and only while
the stands interlock (`/safety/stands`, from `stands_publisher`) beats.

| Step | State |
|---|---|
| code and tests, the virtual check (the simulator's car on its stands plays the real one: `sim.launch.py stands_twin:=true`) | built |
| on the real car on its stands (CUJ 4) | **untested**: waits for the interlock (DQ1, the hardware lead's choice) |

## Interface

### Crates

| Crate | Holds | ROS? |
|---|---|---|
| `crates/stands-core` | `twin.rs`: `Twin` (the steering through `car-model`), `TwinCar` (Ravensim's `CarModel`: the wheels' speed, the bicycle), `Wheels` (silent: stand still), `PoseHistory`; `merge.rs`: `Rules`, `CutBox`, `merge`, `cast_far` (sim-core's `lidar.rs` and `scene.rs`); `sim_settings.rs`: `TwinSettings`, the Ravensim settings `stands_twin` runs, always `sensor_noise:=plain` (`tests/plain_streams.rs`: its IMU and GPS streams equal those saved before physics and sensor parts step 1) | no |
| `crates/stands-node` | binaries `stands_twin`, `lidar_merge` (rclrs) | yes |

Path dependencies: `sim-core` (`aav_simulator`), `car-model` and `cloud-view`
(`aav_description`).

### Nodes

| Node | Subscribes | Publishes |
|---|---|---|
| `stands_twin` | `/vehicle/odom`, `/ego/actuator_cmd` | `/vehicle/sim/truth` (50 Hz, `map`), `/vehicle/sim/imu` (50 Hz), `/vehicle/sim/navsat` (5 Hz), `/system/source` (imu, gps: STANDS) |
| `lidar_merge` | `/sensors/lidar/points_raw` (reliable, last 1), `/vehicle/sim/truth` | `/sensors/lidar/points` (the real scan's stamp, `lidar_link`), `/system/lidar_merge` (DiagnosticStatus), `/system/source` (lidar: STANDS) |

Each node's docstring lists its parameters. `sim_gps` runs with `source:=stands`.

### Launch: `launch/stands.launch.py`

`world:=` (empty: `config/stands.yaml`'s, else `maps/campus/campus.sdf` here),
`start_x:=`, `start_y:=`, `start_yaw:=` (empty: `place.yaml`'s start beside the world),
`use_sim_time:=false`. Starts `stands_twin`, `lidar_merge`, `sim_imu`, `sim_gps`.

### `config/stands.yaml`

| Key | Means |
|---|---|
| `near_radius` | 4.0 m, across the ground: real points inside, campus points outside |
| `max_gap` | 0.05 s: the twin's pose further than this from a real scan: near points only, and a WARN |
| `cut_boxes` | `[x, y, z low, x, y, z high]` in `lidar_link`: the garage's walls. None until measured beside the car |
| `world` | `~/aav/maps/campus/campus.sdf`: `pixi run campus --to-orin` copies it there |
| `wheel_timeout` | 0.5 s: the wheels silent this long, the twin stands still |

## Invariants

- Everything it announces is STANDS: never REAL, never SIM (`test_stands_nodes.py`).
- The twin never stops for a wall or a kerb: the real wheels keep turning.
- The near radius decides what is real: a person within 4 m is the real lidar's.
- `stands-core` has no ROS; `cargo fmt` and `cargo clippy -D warnings` clean.

## Side Effects

- Reads the campus world from disk at start-up (a few seconds).
- The far cast uses `threads` (4) cores for about 1 ms a scan (below).

## Verification

```sh
cd ros/sim/aav_stands && cargo test --locked -p stands-core   # also in tools/test.sh
cargo bench -p stands-core merge                               # the budget: under 10 ms a scan
pixi run build && colcon test --packages-select aav_stands
python3 tools/stands_check.py                                  # the virtual CUJ 4 (below)
```

| Measured (3 Dec, Ben's MacBook, M4 Max, 16 threads) | Median a scan |
|---|---|
| `merge`: 28,800 real points split, 27,440 far points added | 0.17 ms |
| `merge` with the far cast (28,800 rays in a 40-block test street) | 0.87 ms |
| the same on the Orin | **still to measure** |
