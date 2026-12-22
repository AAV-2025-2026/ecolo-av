# aav_ghost

## Overview

Ghost obstacles: a pretend person or post that only navigation sees. It tests stopping on the
real car with nothing real to hit. The full guide is `docs/ghost-obstacles.md`.

- `ghost_obstacle` (node, Rust, rclrs) publishes what a perfect 2D lidar at `base_link`
  would see of the ghost. The local costmap's `ghost_layer` and the stop zone's ghost
  source read it.
- `ghost` (command, Rust) places or removes it: `pixi run ghost ahead 10`.
- The Python twins (`aav_ghost_py`) went on 22 Dec, once the Rust node matched in
  Ravensim (tag `save/ghost-obstacle-py-2026-12-22`).

`navigation.launch.py ghost:=true` starts the node; `sim.launch.py` and `car.launch.py`
pass `ghost:=` on. Off by default.

| Crate | What | ROS? |
|---|---|---|
| `crates/ghost-core` | `Pose`, `Ghost`, `ScanShape`, `ahead_of`, `to_base`, `ranges`, `Placer` (placed, kept, resized, gone), the bumper from `vehicle.yaml`; `command`: the `ghost` command's words | no |
| `crates/ghost-node` | binaries `ghost_obstacle` (the node) and `ghost` (the command) | yes |

```text
pixi run ghost ahead 10 ──set_parameters_atomically──▶ ghost_obstacle
/tf, /tf_static (map → base_link) ─────────────────────▶ ghost_obstacle
ghost_obstacle ──/safety/ghost/scan───▶ costmap ghost_layer, stop zone
               ──/safety/ghost/marker─▶ screens, the MPC's barriers (ghost:=true only)
```

## Interface

### Node `ghost_obstacle`

| In / out | Topic | Type |
|---|---|---|
| out | `/safety/ghost/scan` | `sensor_msgs/LaserScan`, `base_link`, at `rate_hz`: 720 ranges, the ghost's near side, `inf` elsewhere; all `inf` with no ghost. Reliable, depth 10 |
| out | `/safety/ghost/marker` | `visualization_msgs/Marker`: a purple cylinder in `frame`; DELETE when it goes. Reliable, depth 10 |
| in | `/tf`, `/tf_static` | `frame → base_link`: where the car is |
| serves | its parameter services | `pixi run ghost`, `sim-check --ghost` and `barrier-watch` set them |

| Parameter | Default | Means |
|---|---|---|
| `enabled` | false | no ghost until someone asks |
| `ahead` | 10.0 m | ≥ 0: near edge this far past the front bumper, where the car is when placed. < 0: at `x`, `y` |
| `x`, `y` | 0, 0 m | in `frame`, when `ahead` is negative |
| `frame` | `map` | the ghost stands still in this frame |
| `width`, `height` | 0.5 m, 1.7 m | a person; a post is 0.3 x 1.2 (above 0) |
| `rate_hz` | 10 Hz | read only; keep well inside the stop zone's 1 s `source_timeout` |

Setting `enabled`, `ahead`, `x`, `y` or `frame` places the ghost again (even to the same
value). A new size keeps it where it stands. Defaults are in `config/ghost_obstacle.yaml`.

### Command `ghost` (`pixi run ghost ...`)

| Words | Sets |
|---|---|
| `ahead <m>` (≥ 0) | `ahead`, `enabled` true |
| `at <x> <y>` | `ahead` -1, `x`, `y`, `enabled` true |
| `size <width> <height>` (above 0) | `width`, `height` (on or off as it was) |
| `on`, `off` | `enabled` |
| `--local ...` first | Ravensim or the bench on this computer: discovery `LOCALHOST` |

It calls `/ghost_obstacle/set_parameters_atomically` (rcl_interfaces): every value at
once. rclrs has no parameter client, so it is a plain service client. Exit 0 done, 1 no
node or refused, 2 wrong words (it prints the usage).

## Invariants

- `ghost-core` has no ROS, and its own tests (the Python `ghost.py`'s cases).
- The ghost has its own costmap layer and its own stop zone source, so it only
  ever adds an obstacle. It never clears or hides a real one.
- Silent for 1 s, the ghost source stops the car, like a silent radar.
- The scan is always published, even with no ghost (all `inf`), so the layer clears itself.
- With `base_link` inside the ghost, every range reads `range_min`.
- The bumper's distance comes from `vehicle.yaml` (`body.length - body.rear_overhang`).

## Side Effects

- Publishes the two topics above.

## Verification

```sh
cd ros/sim/aav_ghost && cargo test -p ghost-core      # the maths
pixi run build && colcon test --packages-select aav_ghost && colcon test-result --verbose
```

`colcon test` runs `test/test_ghost_node.py`: the node, placed, resized and removed by
the built `ghost` command, must publish the right scan and marker; wrong words exit 2.
In Ravensim: `pixi run sim-check --ghost`.
