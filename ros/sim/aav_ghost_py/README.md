# aav_ghost_py

## Overview

The Python half of the ghost obstacles (`docs/ghost-obstacles.md`):

- `ghost` (command) places or removes the ghost: `pixi run ghost ahead 10`. It works with
  either `ghost_obstacle`.
- `ghost_obstacle` (node, Python), the fall-back to `aav_ghost`'s Rust node
  (`ghost_impl:=python`, 22 Dec), kept until a sim comparison; then it goes (tag
  `save/ghost-obstacle-py-<date>`) and the command stays.

The node's interface, parameters and invariants are `aav_ghost`'s README: both are the
same node. Both read `aav_ghost`'s `config/ghost_obstacle.yaml`.

## Interface

### Command `ghost` (`pixi run ghost ...`)

| Words | Does |
|---|---|
| `ahead <m>` | a ghost `<m>` past the bumper |
| `at <x> <y>` | a ghost at map x, y |
| `size <width> <height>` | change its size (m) |
| `on`, `off` | the last ghost again; take it away |
| `--local ...` | Ravensim or the bench on this computer (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) |

It calls `/ghost_obstacle/set_parameters_atomically`, so every value of one command lands at once.

### Modules

| Module | No ROS? | Holds |
|---|---|---|
| `ghost.py` | yes | `Pose`, `Ghost`, `ScanShape`, `ahead_of`, `to_base`, `ranges`, `command`, `USAGE` |
| `ghost_obstacle.py` | no | the node (the fall-back) |
| `ghost_cli.py` | no | the command |

## Invariants

- `ghost.py` has no ROS imports, and its own tests; `aav_ghost`'s `ghost-core` keeps the same cases.

## Side Effects

- `ghost` changes `ghost_obstacle`'s parameters over ROS. It waits up to 10 s for the node.

## Verification

```sh
cd ros/sim/aav_ghost_py && python3 -m pytest -q          # the maths and the command words
```

`tools/test.sh` runs it; `aav_ghost`'s `colcon test` runs this node beside the Rust one.
