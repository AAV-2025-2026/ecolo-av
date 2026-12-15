# aav_nav_group

## Overview

**A challenger** (`nav_group:=true`; TODO 23,
[the design](../../../docs/designs/2026-12-14_navigation-group.md)). The navigation nodes
in one program, `nav_group`, as the lidar group did for the lidar's:

```text
            ┌──────────── nav_group (one process) ────────────┐
            │ costmap   planner   navigator   velocity_smoother │  each its own thread
            │ follower: mpc or mppi (tracker:=)                  │  and executor
            └────────────────────────────────────────────────────┘
   the same node names, parameters, topics, services and actions as five programs
```

Each part is built by its own package's node library (`costmap_node::run`,
`planner_node::run`, `navigator_node::run`, `smoother_node::run`, `mpc_node::run`,
`mppi_node::run`): no maths here, none copied. They still talk over ROS; nothing is
handed over in memory yet (the design's step 5, only if measured).

The stop zone, the safety filter, behaviour and localization stay outside: a crash in
navigation must not take a lock down.

## Interface

| Crate | Is | ROS? |
|---|---|---|
| `crates/nav-group-core` | which parts run (`--nodes`), their node names, at most one follower | no |
| `crates/nav-group-node` | the program `nav_group`: one thread and executor per part; one part stopping halts them all, so launch's respawn starts the group again | yes |

`navigation.launch.py nav_group:=true` (and `sim.launch.py`) writes each part's
parameters into one file, a block per node name, and its remappings by node name
(`-r velocity_smoother:cmd_vel:=cmd_vel_nav`). The follower comes from
`part_follower.launch.py`'s `follower_spec`; left to the parts keeper, it stays its own
program.

## Invariants

- The same node names and parameters as the separate programs.
- Exactly one follower.
- No `unwrap` in library code; `cargo clippy -D warnings` clean.

## Testing

```sh
cd ros/plan/aav_nav_group && cargo test --locked -p nav-group-core   # tools/test.sh
```

The measured run (CPU, memory, processes, the course's score) is on
[the load check page](../../../docs/load-check-2026-12-13.md).
