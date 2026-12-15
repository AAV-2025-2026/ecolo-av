# aav_voxel_map

## Overview

**A challenger, not yet a ROS package.** The one voxel map (TODO 22,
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
| `crates/voxel-map-core` | levels, keys, blocks, each voxel's sums (`Stats`: points, mean, n − 1 covariance as `ndt-core`, hits, misses, height, last seen), a cloud in by ring, rays (misses), the costmap's band, decay, forgetting | no |

The node `voxel_map` comes in the design's step 5.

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
