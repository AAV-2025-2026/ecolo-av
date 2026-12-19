# aav_voxel_map

## Overview

**The simulator's default since 15 Dec** (`voxel_map:=` empty: on wherever the lidar is
drawn; `false`: the scan, the baseline in `docs/trials.md`); on the car a challenger
(`navigation.launch.py voxel_map:=true`). The one voxel map (TODO 22,
[the design](../../../docs/designs/2026-12-14_one-voxel-map.md),
[its review](../../../docs/designs/2026-12-14_one-voxel-map_review.md)): the lidar fills
one map of hashed 8 x 8 x 8 blocks at seven levels, 0.125 m to 8 m; a level-6 block's
(x, y) is a RavenTiles chunk. The costmap, NDT, the bakes and the things will read it.

```text
level 6  8 m voxels, 64 m blocks (a chunk)      ▲ each cloud's level-2 sums
  ...                                           │ added upward (never recomputed)
level 2  0.5 m, filled out to 64 m              │
level 1  0.25 m, out to 32 m                    │ a point: its ring's level and up to 2
level 0  0.125 m, out to 12 m (near the car)    │
```

The safety locks never read it: they keep the raw cloud's scan and cubes.

## Interface

| Crate | Is | ROS? |
|---|---|---|
| `crates/voxel-map-core` | `Feed` (`feed.rs`): one cloud through the map as the node does it, its buffers kept from cloud to cloud, its points stored as heights above that cloud's own fitted road (so the body's lean is no obstacle, 15 Dec); a still room baked in passes, and its voxels to drop cubes on (`room.rs`: the Lab's, the things' `background_scene`); levels, keys, blocks (a bit a voxel; the sums sorted while mostly air, a dense 512 from a quarter full: `block.rs`), each voxel's sums (`Stats`: points, mean, n − 1 covariance as `ndt-core`, hits, misses, height, last seen), a cloud in by ring, rays (misses), the costmap's band, decay, forgetting | no |
| `crates/voxel-place` | the place map: `voxel-bake` (a map's `ndt/` PCD chunks into RavenTiles' `voxels/` layer, `voxels/i_j.bin`: `voxel-map-core` `file.rs`); `rebake_chunks`, `chunks_over`, `kept_level` (a few chunks made again, never through a hard link: the map joiner's `tile-join`), the chunks round the car (`ChunkedVoxels`), NDT's cubes from levels 3-5 (`aav_ndt` `cubes_from:=voxels`), `bake_room` (the Lab's passes into `voxels/`; `tests/room.rs` scores it against scene-core's cells), `ndt-replay` (NDT on a recorded drive, PCD against voxels) | no |
| `crates/voxel-map-node` | the node `voxel_map` (rclrs, its own program): the live map in `odom`, from `/sensors/lidar/points` and `/localization/odom/local`; out `/perception/voxel_map/cubes`, `ground`, `lod` (the map to look at: fine near, coarse far, x y z size level ground; z above the road, ground 1 where a voxel's points lie flat on it, `lod.rs`'s `lies_flat`, 15 Dec), `far` (the planner's coarse far view: 0.5 m cubes from 12 to 30 m, read by the global costmap), `new` (with `background:=` a baked `voxels/` folder: the cubes not on it, map subtraction), `status`; `launch/voxel_map.launch.py`: the node alone (a bench, the Lab) | yes |

Two switches, off by default (TODO 5c, [the level body](../../../docs/designs/2026-12-18_level-body.md)):

| Switch | Does | Status key |
|---|---|---|
| `level_body:=true` | reads `/tf`'s `base_link → body` and `body → body_lidar` (`aav_level_body`), keeps 1 s, and puts the lidar's mount on them at each cloud's stamp (`level.rs`); no frame within 0.5 s: the mount at rest | `level_body` (off, waiting, on), `lidar_roll`, `lidar_pitch` |
| `deskew:=true` | each point moved to the cloud's stamp by its own time (`time`, float s, or `t`, integer ns, after the stamp) and the car's motion from the odometry; no time field (Ravensim's lidar): as it is, said once a minute | `deskew` (off, no time field, on) |

`navigation.launch.py voxel_map:=true` (and `sim.launch.py`, `sim-check --voxel-map`)
starts it and points the local costmap's lidar layer at its cubes. The stop zone keeps
the scan or `voxels`' cubes.

## Invariants

- A parent's sums equal its children's, moved to its centre (the parallel-axis rule).
- Dropping a fine block never changes a coarser level.
- No `unwrap` in library code; `cargo clippy -D warnings` clean.

## Testing

`tests/golden.rs` (the design's step 2): the nine recorded clouds of `aav_voxels`'
`python_vectors.txt` through the map; its level-1 band against today's cubes: 99.8 % the
same 0.25 m cells; 2 to 3.4 ms a cloud (`-- --nocapture` prints each).

```sh
cd ros/perception/aav_voxel_map && cargo test --locked -p voxel-map-core   # tools/test.sh
```

`examples/replay.rs`: a recorded drive through `Feed`, each part's ms and the heap
(`ros/perception/aav_voxel_map/tools/clouds_from_bag.py` makes its file from a bag with the cloud and the odometry);
`examples/drive.rs`: a made-up drive. Scores: `docs/trials.md`.

```sh
pixi run tools/ros.sh python3 ros/perception/aav_voxel_map/tools/clouds_from_bag.py BAG /tmp/drive.bin
cargo run --release -p voxel-map-core --example replay -- /tmp/drive.bin
```

`test/test_voxel_map_node.py` (colcon test): a person and a wall in; both cubes out; the
person walks off and the rays to the wall clear them within 2.5 s.
