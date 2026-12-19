# Review: one voxel map

* **Design:** [2026-12-14_one-voxel-map.md](2026-12-14_one-voxel-map.md)
* **Date:** 2026-12-14
* **How:** EGM-style review: two reviewers in fresh contexts (design; codebase accuracy)
* **Verdict before the fixes:** needs revision. One blocker (the covariance), four high.
* **Verdict after the fixes:** step 1 ready to build (built the same day:
  `voxel-map-core`, 10 tests); steps 2-9 carry the rules below.

## The short version

| | |
|---|---|
| What holds | Hashed 8³ blocks; sums that add; seven levels on the chunk grid; the safety locks off the map |
| What broke | Folding up from children loses history when fine blocks are dropped; the covariance's divisor; frames between live and place maps; things reaching ego's cap through behaviour |
| Biggest change | **Every cloud's sums are added to each level above**, never recomputed from children |

## 🔴 Blocker and high

| # | Finding | From | Fix |
|---|---|---|---|
| V1 | `ndt-core` divides the covariance by n − 1, then floors the eigenvalues; the design's ss/n − mmᵀ can't equal it | codebase | `Stats::covariance` divides by n − 1 (built); `CubeMap::from_sums` will call `ndt-core`'s own floors, made public, not copied |
| V2 | Levels 0-2 filled by ring and 3-6 folded from children: a dropped fine block either wipes its parent's history or is counted twice | design | **One rule:** a point goes into its ring's level and every level up to 2; each cloud's level-2 sums are **added** to levels 3-6. Dropping a fine block never touches a parent. Tested with a car crossing every ring (built) |
| V3 | Things from the map feed behaviour's road ahead, which ego caps by: the map would reach the car's speed through a side door | design | Behaviour's **person and obstacle stops keep reading things from the raw cloud's cubes**. `things_source:=voxel_map` may only add things, never remove one (the stricter answer wins), as the P2P review's R1 |
| V4 | Step 8 (into the lidar group) puts the challenger beside the stop zone's producers | design | `voxel_map` stays its own process until a measured gate: its own thread, panics caught, and the stop zone's input age unchanged on the Orin |
| V5 | The live map in `odom` keyed on `map`'s chunk grid: blocks don't line up once `map → odom` moves; "± one voxel" is under the pose's error | design | The live map has its **own grid in `odom`**; the place check moves live centres through `map → odom`, with a tolerance from the pose's covariance (at least level 2); a test with a pose error |

## 🟡 Major

| # | Finding | From | Fix |
|---|---|---|---|
| V6 | `ndt_map:=` is already the NDT map's path; `lidar_source:=`, `things_source:=` don't exist | codebase | `ndt_cubes:=pcd\|voxels`; the costmap's swap extends today's `voxels:=true` topic swap |
| V7 | The origin is per map (`chunks.yaml`), not always (-900, -900); a chunk is a column of level-6 blocks | codebase | `Grid` takes the manifest's origin (a multiple of 8 m); z from 0 (built); the Lab gets its own grid in `base_link` |
| V8 | The planner's copy of `lidar_layer` (18 m, 2 s memory) must switch too; 18 m is past level 0's 12 m | codebase | The switch covers both layers; past 12 m the cubes come from level 1 |
| V9 | `/perception/voxels/cubes` sends each cube's point **nearest the car**, not its centre | codebase | `voxel_map/cubes` sends the mean (c + s/n); scored against today's in step 2; `interfaces.yaml`'s "centre" note corrected in that commit |
| V10 | The Lab bake is two stages (a cell in 30 % of a pass's clouds, then in every pass), from cubes | codebase | The voxel bake keeps both stages, in hits per pass |
| V11 | The Hall and Campus bakes already have a tested hit/free rule (`tools/passes.py`, `slam_map.py`) | codebase | Port those thresholds for the place map; don't invent new ones |
| V12 | Rays only at level 1 out to 15 m: level 0 never clears | design | Rays at each ring's own level; a step 2 test: a removed box is gone within N clouds |
| V13 | Memory and CPU numbers: f64 voxels are ~88 B; the campus estimate is low; 600,000 lookups a cloud for rays | design | Redo the table with both layouts; the CPU budget set on the Orin; a ray walks one block at a time; step 2's ms is a gate |
| V14 | NDT from equal Gaussians only measures noise | design | The NDT swap is scored on load time, memory and the equality check, not on driving runs |

## 🟢 Small

| # | Finding | Fix |
|---|---|---|
| V15 | Missing grids: NDT's 1 m scan thinning, NDT maps' 0.10 m thinning, map-drive's 0.25 m grid | added to §1's list when step 3 starts |
| V16 | Wrong details: voxels sorts (no hash); NDT's map holds `Cube`s; 699 campus chunks, not 625 | corrected in step 2's commit |
| V17 | The lock table: the filter is not a lock; the stop-sign lock and joystick-alive are missing | the table lists every twist_mux lock; the filter "not a lock, reads no lidar" |
| V18 | "The watchdog sees it stop": the watchdog has no voxels entry | a warn-only `node_voxel_map` entry, never a stop (Q9) |
| V19 | Occupancy from summed counts never clears a long-parked car in a place map | the place map uses `passes.py`'s rule (V11); counts only at the ring levels; the max rule above |

## What was built after the review

`ros/perception/aav_voxel_map/crates/voxel-map-core` (step 1): levels, keys, blocks,
`Stats` with the parallel-axis shift, a cloud in by ring with its sums added upward (V2),
misses up every level, decay that keeps means (V13's halving), forgetting fine blocks
behind the car, the n − 1 covariance (V1). Ten tests, among them the moving-car test V2
asks for. `cargo clippy -D warnings` clean.
