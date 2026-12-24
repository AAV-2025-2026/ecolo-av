# aav_lidar_group

**Four perception nodes, one program.** `lidar_group` runs `lidar_scan`, `voxels`,
`things` and `radar_clusters` in one process, with the same node names, parameters,
topics and QoS as their own programs, so nothing downstream can tell
([the design](../../../docs/designs/2026-12-13_lidar-merge.md); Ben, 13 Dec: "we
certainly should merge all the lidar stuff together and fix that problem").

```text
                    ┌──────────────── lidar_group (one process) ─────────────────┐
/sensors/lidar/points ─▶ one subscription ─▶ lidar_scan ─▶ /sensors/lidar/scan    │
                    │          └───────────▶ voxels ─────▶ /perception/voxels/*   │
                    │                          │ cubes, in memory                 │
/sensors/radar/points ─▶ radar_clusters ──▶ things (its own thread) ─▶ /world/things
                    │      /perception/radar/clusters                             │
                    └─────────────────────────────────────────────────────────────┘
```

## Overview

| What changes | So that |
|---|---|
| One subscription to the cloud (on `voxels`; on `lidar_scan` without it) feeds both the scan and the cubes | the cloud (0.9 MB) is received once |
| `things` takes the cubes and the radar's clusters in memory; they are still published | one fewer trip through DDS each |
| `things` runs on a thread of its own, handed only the newest cubes (a depth-1 slot) | the scan and the cubes never wait for it |
| One process, not four | one DDS participant, one set of threads |

**No maths here.** Each node is built by its own package's node library, which its own
program uses too:

| Node | Built by | Its own program |
|---|---|---|
| `lidar_scan` | `aav_lidar`'s `lidar-scan-node` (`LidarScan`) | `aav_lidar lidar_scan` |
| `voxels` | `aav_voxels`' `voxels-node` (`Voxels`) | `aav_voxels voxels` |
| `things` | `aav_things`' `things-node` (`build`, `ThingsNode`) | `aav_things things` |
| `radar_clusters` | `aav_radar_clusters`' `clusters-node` (`RadarClusters`) | `aav_radar_clusters radar_clusters` |

`lidar-group-core` (no ROS) says which nodes run, who holds the cloud's subscription and
what goes to `things` in memory, and holds the newest-only slot.

## Interface

```sh
lidar_group [--nodes lidar_scan,voxels,things,radar_clusters] --ros-args --params-file <file>
```

| Argument | Meaning |
|---|---|
| `--nodes` | the nodes to run, by name; all four without it |
| `--params-file` | one file, a block per node name (`/voxels: ros__parameters: ...`): a `-p` would reach all four, and `lidar_scan` and `voxels` share parameter names |

`navigation.launch.py lidar_group:=true` (the default) starts it with the nodes its
switches turn on (`lidar`, `voxels`, `screen_cubes`, `kerbs`, `things`) and, where the
profile passes `radar_clusters:=true`, the radar's. `lidar_group:=false` starts the four
programs, as before.

Each node subscribes, publishes and declares what its own program does (each one's
README), except:

| Node | In the group |
|---|---|
| `lidar_scan` | no subscription of its own while `voxels` runs: `voxels`' feeds it |
| `things` | no `/perception/voxels/cubes` subscription while `voxels` runs, no `/perception/radar/clusters` while `radar_clusters` runs: both come in memory |

## Invariants

- The same answers as the four programs, to the bit (`test/test_same_answers.py`).
- No maths and no node logic here: only the wiring.
- Either thread stopping stops both; Ctrl-C, SIGTERM or SIGHUP stops cleanly.
- The safety locks, the stop zone, the watchdog, `ndt` and the lidar's driver stay
  separate programs (the design's "What stays separate").

## Side Effects

- Publishes what the four nodes publish.

## Verification

```sh
cargo test -p lidar-group-core                     # the wiring, no ROS (tools/test.sh)
pixi run build && colcon test --packages-select aav_lidar_group && colcon test-result --verbose
```

`test_same_answers.py` plays `aav_voxels`' recorded clouds (each four times) and
`aav_radar_clusters`' recorded radar points through the four programs and then through
the group, on one test domain, and compares every message: the scan, the cubes, the road,
the kerbs, the voxels' status (but its `ms`), the clusters, their boxes and the things.
