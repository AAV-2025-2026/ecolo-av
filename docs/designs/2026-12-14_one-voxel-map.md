# One voxel map: one structure, many readers

* **Author:** Ben Woodhead
* **Status:** Decided (14 Dec): Q1-Q9 take the recommended answers (Ben takes the
  recommendations). Review: [its review](2026-12-14_one-voxel-map_review.md). Building the
  challenger, step by step
* **Date:** 2026-12-14
* **Request:** TODO row 22 (Ben, 14 Dec): "**One voxel map**: the lidar fills one map of
  hashed blocks; bigger cubes are sums of smaller ones, and the level of detail grows finer
  near the car. The costmap, NDT, the bakes (Lab, Hall, Campus) and the things all read it;
  RavenTiles' chunks are its top level. Design and review first (learn from OctoMap,
  Voxblox, VDBFusion), then a challenger beside today's NDT and costmap, swapped when it
  wins. Safety locks keep the raw cloud."
* **Builds on:** [voxels](2026-10-30_voxels.md), [NDT](2026-10-29_ndt.md),
  [the three levels](2026-11-15_three-levels.md), [the lidar group](2026-12-13_lidar-merge.md),
  [the Places tab](2026-12-13_places-tab.md), [map tiles](../map-tiles.md)

---

## Overview

Today the lidar's points are cut into cubes or cells **eight times**, by eight pieces of
code, at seven sizes. This design puts **one** map in their place:

```text
                         ┌───────────── one voxel map ─────────────┐
 /sensors/lidar/points ─▶│ hashed blocks, 8 x 8 x 8 voxels each     │──▶ costmap (2D, a height band)
                         │ level 0: 0.125 m ... level 6: 8 m        │──▶ NDT (a Gaussian per voxel)
                         │ a parent = the sum of its 8 children     │──▶ things (what is new)
                         │ fine near the car, coarse far away       │──▶ bakes (Lab, Hall, Campus)
                         │ level 6's block = one RavenTiles chunk   │──▶ screens (the Monitor)
                         └──────────────────────────────────────────┘
 the safety locks ◀── the cloud's own scan, cubes and steps (as today, never the map)
```

It starts as a **challenger**: its own package, beside today's NDT map and costmap layers,
picked at launch, swapped only when it wins in the league.

## Glossary

| Word | Means |
|---|---|
| voxel | one cube of space, with its statistics |
| block | 8 x 8 x 8 voxels of one level, stored together, found by a hash of its key |
| level | a voxel size: level 0 is 0.125 m, each level up doubles it |
| ring | a distance round the car inside which a level is kept |
| live map | the map the lidar fills while driving (frame `odom`) |
| place map | a saved map of a place (frame `map`, or `base_link` for the Lab) |
| bake | turning recorded passes into a place map |

---

## 1. Today: every grid made from the lidar

| # | Producer (file) | Structure | Size | Frame | Readers |
|---|---|---|---|---|---|
| 1 | `lidar_scan` (`ros/perception/aav_lidar/crates/lidar-scan/src/lib.rs`), inside `aav_lidar_group` | 2D scan: the nearest point per direction, between two heights | per angle | `base_link` | local costmap `lidar_layer`; stop zone `lidar` source |
| 2 | `voxels` (`ros/perception/aav_voxels/crates/voxels/src/lib.rs`; Python twin `aav_voxels_py`), inside `aav_lidar_group` | a hash of `[i64; 3]` cube keys, **one cloud, no memory**; the nearest point per cube; ground squares | 0.25 m (`nav2.yaml` `voxels.size`) | `base_link` | costmap (`voxels:=true`), stop zone `voxels` source, things (in memory), debug HUD, `aav_web` views |
| 3 | `voxels` steps (`voxels/src/steps.rs`, `memory.rs`) | kerb points, **kept** in `odom` for `keep` s | 0.1 m squares | `odom` → `base_link` | costmap `kerb_layer`; stop zone `steps` source |
| 4 | costmap obstacle layers (`ros/plan/aav_costmap/crates/costmap/src/obstacle.rs`, `layered.rs`) | 2D grids: points mark, rays clear | local 0.10 m (200 x 200, rolling); global 0.25 m | `odom`; `map` | the planner, MPC, MPPI |
| 5 | costmap from chunks (`costmap/src/chunked.rs`) | `fine/`, `coarse/` `.pgm` per 64 m chunk | 0.25 m; 1 m | `map` | global costmap (`costmap_chunks:=`) |
| 6 | NDT (`ros/pose/aav_ndt/crates/ndt-core/src/map.rs`, `chunks.rs`) | `HashMap<[i32; 3], Gaussian>` built from PCD chunks | 4, 2, 1 m (`config/ndt.yaml` `cubes`) | `map` | `ndt` → `/localization/ndt/pose` |
| 7 | things background (`ros/perception/aav_things/crates/things-core/src/background.rs`) | taken cells from `/map` or the NDT chunks | the source's | `map` | `things` (drops walls) |
| 8 | Lab bake (`ros/perception/aav_things/crates/scene-core/src/lib.rs`) | `BTreeSet` of 2D cells seen in **every** pass | 0.2 m (`RESOLUTION`) | `base_link` | things (Lab), the Monitor |
| 9 | Hall bake (Places tab, `map-area`, KISS-SLAM) | NDT's points | NDT's | `map` | NDT |
| 10 | Campus `cells/` (`tools/map_cells.py`) | 1 m cubes per chunk, `u8` x, y in the chunk | 1 m | `map` | web cubes view (blue), the Monitor's grey voxels |
| 11 | `aav_web` lidar frame | one point per cell, the 20,000 nearest | 0.2 m | `base_link` | the browser |

And the frame everything chunked shares: **`map-chunks`'s grid**
(`ros/bringup/aav_description/map-chunks/src/lib.rs`): 64 m squares, origin
(-900, -900) in `map`, key `ChunkKey { i, j }`, the manifest `chunks.yaml` (`size: 64.0`).

```text
 sizes in use today:  0.10   0.125?  0.2   0.25   1   2   4   64 (m)
                      cost-  (none)  Lab,  cubes, cells, NDT  NDT  chunk
                      map            web   costmap
```

**The cost:** the same wall is found eight times, each copy disagrees a little at its
edges, and each bake has its own file format.

---

## 2. What we learn from others

We build our own, in Rust. We read these; we don't link them.

| | OctoMap | Voxblox | VDBFusion (on OpenVDB) | nvblox |
|---|---|---|---|---|
| Structure | octree, 8 children a node | hashed blocks of 8³ or 16³ voxels | VDB: a shallow sparse tree (5-4-3 bit levels), hashed root | Voxblox's blocks, on the GPU |
| Stores | occupancy as **log-odds** | **TSDF** (distance to the surface), then ESDF | TSDF | TSDF, ESDF, occupancy |
| Does well | clamping (a voxel can change its mind fast); pruning (8 equal children → 1); multi-resolution queries by stopping high in the tree | O(1) block lookup; allocate a block only where a ray ends; the "merged" integrator (bundle points by voxel, cast one ray each) | very sparse, fast to walk; mature file format | speed (on a GPU) |
| Does badly for us | pointer-chasing in a deep tree is slow; a parent is the **max** of its children, so no means or covariances | TSDF needs dense surfaces: a 16-beam lidar leaves gaps; ESDF is planning we already do in the costmap | the library is big C++; a fixed tree depth; TSDF as above | needs CUDA; the Orin's GPU is for the cameras |
| What we take | log-odds numbers, clamping, the max rule for "is anything here" | hashed 8³ blocks, block allocation, the merged integrator | the idea of a shallow tree with a hashed top | nothing more than Voxblox's |
| Licence | BSD (the `octomap` library; `octovis` is GPL) | BSD-3-Clause | MIT | Apache-2.0 |
| Underlying library | - | - | OpenVDB: MPL-2.0 (**check**: newer releases may be Apache-2.0) | - |

`docs/acknowledgements.md` already lists OctoMap (idea, TODO 175) and nvblox. Voxblox,
VDBFusion and OpenVDB get rows in the commit that builds step 1.

**What none of them gives us:** NDT's mean and covariance per voxel, and parents that are
**exact sums** of children. That is the new part here.

---

## 3. The design

### 3.1 Levels and blocks

Every level halves the one above. A block is always 8 x 8 x 8 voxels.

| Level | Voxel | Block edge | Kept (live map) | Matches today's |
|---|---|---|---|---|
| 0 | 0.125 m | 1 m | within 12 m of `base_link` | local costmap (0.10 m) |
| 1 | 0.25 m | 2 m | within 32 m | voxels' cubes, global costmap, `fine/` |
| 2 | 0.5 m | 4 m | within 64 m | - |
| 3 | 1 m | 8 m | the 3 x 3 chunks round the car | NDT's finest, `cells/`, `coarse/` |
| 4 | 2 m | 16 m | the same | NDT |
| 5 | 4 m | 32 m | the same | NDT's widest |
| 6 | 8 m | **64 m** | the same | **a RavenTiles chunk** |

```text
 level 6 block = one 64 m chunk (i, j), from map-chunks' origin (-900, -900)
 ┌───────────────────────────────┐
 │ level 5 blocks: 2 x 2 x ...   │      key = (level, x, y, z): whole blocks
 │   ┌───────┐                   │      from the grid's origin, floored
 │   │ L4 ...│                   │
 │   │  ┌──┐ │                   │      a voxel's parent: its index / 2
 │   │  │L0│ │  1 m block, 0.125 m voxels, near the car
 │   │  └──┘ │                   │
 │   └───────┘                   │
 └───────────────────────────────┘
```

* **Why 0.125, not 0.1:** with powers of two every level tiles a 64 m chunk exactly, and
  NDT's 1, 2 and 4 m cubes **are** levels 3, 4, 5. (Open question Q1.)
* **The key:** `BlockKey { level: u8, x: i32, y: i32, z: i32 }`, in blocks from the
  chunk grid's origin. Level 6's (x, y) **is** RavenTiles' `ChunkKey { i, j }`.
* **The hash:** one `HashMap<BlockKey, Block>` (a fast non-crypto hasher). No tree to walk.

### 3.2 What a voxel holds

Every field **sums** (or takes a min or max), so a parent is exact from its children.

| Field | Type | Sums as | Read by |
|---|---|---|---|
| `n`: points | `u32` | sum | everyone |
| `s`: Σ(p − c), c the voxel's centre | 3 x `f32` (`f64` at level 3+) | sum, shifted to the parent's centre | NDT mean |
| `ss`: Σ(p − c)(p − c)ᵀ, upper triangle | 6 x `f32` (`f64` at level 3+) | sum, shifted (below) | NDT covariance |
| `hits`: clouds that put a point here | `u16`, saturating | sum | occupancy |
| `misses`: rays that passed through | `u16`, saturating | sum | occupancy, clearing |
| `z_min`, `z_max`: lowest and highest point | `i16` mm from c | min, max | costmap band, ground |
| `last_seen` | `u32` ms since the map began | max | decay, things |

About **52 bytes** a voxel. The shift from a child's centre c to its parent's c′, with
d = c − c′, is exact algebra (the parallel-axis rule):

```text
 s'  = s + n·d
 ss' = ss + d·sᵀ + s·dᵀ + n·d·dᵀ
 mean = c' + s'/n          covariance = (ss' − n·m·mᵀ)/(n − 1),  m = s'/n   (ndt-core's n − 1; review V1)
```

Sums are kept **relative to the voxel's centre**, so `f32` stays precise at the fine
levels (values under 0.07 m); the coarse levels hold millions of points and use `f64`.

**Occupancy** comes from the counts, OctoMap's way:
`L = hits · 0.85 − misses · 0.41` (log-odds of 0.7 and 0.4), clamped to [−2, 3.5].
Counts sum; clamped log-odds don't. "Is anything here?" at a parent uses OctoMap's
**max rule** (any child occupied), worked out from the children's bits, not stored.

### 3.3 Inside a block

| Part | Size | Why |
|---|---|---|
| `occupied`: 1 bit a voxel | 64 B | fast "anything here?", the max rule |
| `seen`: 1 bit a voxel, set when a ray passes | 64 B | unknown is not free |
| the voxels with points: sorted `(u16 index, Voxel)` | 52 B each | most of a block is air |
| dense array, once a quarter full | 512 x 52 B = 26 KB | lookups stay O(1) |

### 3.4 One cloud in

```text
 cloud (base_link) ─▶ to the map's frame at the cloud's stamp
   ─▶ group points by their level-0/1/2 voxel (by ring)      ◀ Voxblox's merged integrator
   ─▶ add n, s, ss, z_min/max, hits, last_seen to each        (≈10,000 voxels, not 28,800 points)
   ─▶ one ray per voxel, cast at level 1, out to 15 m:
        passes an existing voxel → misses += 1;  sets `seen`
   ─▶ mark changed blocks dirty
 then this cloud's own level-2 sums are ADDED to levels 3-6 (each moved to its parent's centre)
```

* A ray only touches voxels **that already exist**; free space is the `seen` bit. No
  record is made for air (Q4).
* A point goes into its ring's level **and every level up to 2**; levels 3-6 get each
  cloud's level-2 sums **added**, never recomputed from children, so dropping a fine block
  never touches a parent and nothing is counted twice (review V2).

### 3.5 Finer near the car

```text
            level 2 (0.5 m) out to 64 m
        ┌──────────────────────────────┐
        │   level 1 (0.25 m) to 32 m   │
        │   ┌──────────────────────┐   │
        │   │  level 0 to 12 m     │   │
        │   │        ▲ car         │   │
        │   └──────────────────────┘   │
        └──────────────────────────────┘
   levels 3-6: every chunk of the 3 x 3 round the car
```

When the car drives on, a fine block that leaves its ring is **dropped**: its sums already
live on in its parents. Coming back, the fine level fills again from new clouds.

### 3.6 Forgetting and moving things

| Rule | Value (to tune) | From |
|---|---|---|
| a voxel seen through (`misses` beats `hits`) leaves the occupied bits | log-odds under 0 | OctoMap |
| all counts halve every `half_life` | 2 s live, never in a place map | clamping |
| not seen for `forget` s and outside the blind circle: dropped | 10 s | `voxels/src/memory.rs` (TODO 219) |
| under every beam (the blind circle): its clock stands still | as `Blind` | `memory.rs` |

### 3.7 Two maps, one crate

| Map | Frame | Filled by | Kept |
|---|---|---|---|
| **live** | `odom` (no jumps from GPS or NDT) | the lidar, now | rings + 3 x 3 chunks; decays |
| **place** | `map` (Lab: `base_link`) | a bake | saved in the place folder; read-only while driving |

Both use the same grid (64 m chunks from (-900, -900)), so a block from one sits on a
block of the other. NDT matches the **live cloud** against the **place map**; matching
against a live map built with NDT's own pose would be SLAM (not this design). (Q2)

### 3.8 Memory

| What | Voxels | Memory |
|---|---|---|
| level 0, 12 m ring: ground + walls | ~40,000 | ~2 MB |
| level 1, to 32 m | ~60,000 | ~3 MB |
| level 2, to 64 m | ~40,000 | ~2 MB |
| levels 3-6, 3 x 3 chunks | ~60,000 | ~4 MB |
| block overhead (bits, keys) | | ~1 MB |
| **live map** | | **~12 MB** |
| campus place map, level 1 up, on disk (625 chunks, mostly ground) | ~10 M | ~0.5 GB (≈130 MB from level 3 up) |

The AGX Orin has 32 or 64 GB (car day W7). The live map is under 1 % of either.
The CPU budget: one cloud in **under 2 ms** on a MacBook (today's voxels: 0.53 ms).

### 3.9 How each reader gets what it needs

| Reader | Asks for | Answer |
|---|---|---|
| **costmap** (local, `odom`) | a 2D grid round the car | per column at level 0/1: lethal if an occupied voxel lies between road + 0.3 m and the roof + 0.5 m (`vehicle.obstacle_heights`); the road from the lowest `z_min` |
| **costmap** (global, `map`) | the place's costs | the place map's level 1, projected the same way, per chunk (replaces `fine/`, `coarse/`) |
| **NDT** | a Gaussian per cube at 4, 2, 1 m | the place map's levels 5, 4, 3: mean and covariance from the sums, then `ndt-core`'s floors (`min_points`, `eigen_ratio`, `eigen_min`) |
| **things** | what is new near the car | live voxels at level 1, occupied in the last 0.3 s, **not** occupied in the place map (± one voxel), grouped as today (0.6 m) |
| **Lab bake** | the still room | each pass baked to its own map; keep voxels occupied in every pass (scene-core's rule), stats summed |
| **Hall, Campus bakes** | the place | the drives' clouds, placed by KISS-SLAM's poses, into one place map |
| **screens** (Monitor, web cubes view) | grey/blue cubes; orange new ones | the place map's level 3 (replaces `cells/`); things' voxels |

Saved as a new RavenTiles layer: **`voxels/i_j.bin`**, one file per chunk, the blocks of
levels 1-6. Readers from 5 Dec skip a layer they don't know (`Manifest::skipped`), so no
new manifest version is needed.

### 3.10 The safety locks keep the cloud

The voxel map **never** feeds a safety lock. These stay exactly as they are:

| Lock | Reads (today, unchanged) |
|---|---|
| `stop_zone` (`aav_stop_zone`) | `/sensors/lidar/scan`, `/perception/voxels/cubes`, `/perception/voxels/steps`, `/sensors/radar/points`, `/perception/camera_obstacles`, `/safety/ghost/scan` |
| `sensor_watchdog` (`aav_watchdog`) | `/sensors/lidar/points` itself: stale or frozen |
| `safety_filter` (`aav_safety_filter`) | no lidar: `/world/road_ahead`, the odometry |
| geofence, stop hold, goal leash (`aav_safety`) | no lidar |

Behaviour's person and obstacle stops reach ego's speed cap, so they too keep reading
things built from the raw cloud's cubes: things from the map may only **add** a thing,
never remove one (review V3).

Strictly, the stop zone reads products of **one cloud** (the scan, this cloud's cubes)
plus the kerb memory, not the raw `PointCloud2`. So **`lidar_scan` and `voxels` stay**
even after the map wins: they are the safety path's.

---

## 4. Where the code lives

```text
ros/perception/aav_voxel_map/
├── README.md, CLAUDE.md (@README.md)
├── CMakeLists.txt                 cargo build --release --locked, as aav_voxels
├── crates/
│   ├── voxel-map-core/            no ROS: keys, blocks, sums, rings, decay,
│   │                              projection, Gaussians, the voxels/ file. Uses map-chunks
│   ├── voxel-map-node/            rclrs: the node `voxel_map`
│   └── voxel-bake/                a tool, no ROS: passes or PCD chunks → voxels/ layer
└── test/                          launch test of the node
```

* Area `perception`, beside `aav_voxels` (codemap). Later the node joins `aav_lidar_group`
  as a fifth node, so the cloud is read once.
* `ndt-core` gets `CubeMap::from_sums(...)`; `things-core` a `VoxelBackground` beside
  `ChunkBackground`. No maths is copied.
* Rust API Guidelines: `Level` and `Frame` are types, not numbers; no `unwrap` in the core.

---

## 5. The challenger plan

### 5.1 New topics (all `/perception/voxel_map/...`)

| Topic | Type | Shape | For |
|---|---|---|---|
| `/perception/voxel_map/cubes` | `sensor_msgs/PointCloud2` | as `/perception/voxels/cubes`: `base_link`, x y z float32, reliable, depth 1; each occupied level-1 voxel in the band | the costmap's `lidar_layer`, by a topic switch only |
| `/perception/voxel_map/ground` | `PointCloud2` | as `/perception/voxels/ground` | the layer's clearing |
| `/perception/voxel_map/status` | `diagnostic_msgs/DiagnosticStatus` | `ms`, `voxels` per level, `blocks`, `bytes`, `clouds_dropped` | the load check, the league |

Unchanged: `/world/things`, `/localization/ndt/pose`, `/drivers/nav/costmap/*`. They come
from the same nodes; only their source switches. `docs/interfaces.yaml` gets the three new
topics first.

### 5.2 Switches

| Switch | Default | Picks |
|---|---|---|
| `voxel_map:=true` | false | start the node |
| `lidar_source:=voxel_map` | `scan` / `voxels` | the local costmap's lidar layer reads `voxel_map/cubes` (built 15 Dec as part of `voxel_map:=true`: one switch starts the node and points the layer at it) |
| `ndt_cubes:=voxels` | `pcd` | NDT builds its cubes from the `voxels/` layer (`ndt_map:=` is already the map's path: review V6) |
| `things_source:=voxel_map` | `voxels` | things takes the map's new voxels |

In `stacks.yaml`: a `costmap` challenger `voxel_map`, and a `pose` challenger
`ndt_ekf_voxels`.

### 5.3 How it is scored (`docs/league.md`, `docs/trials.md`)

| Part | Score | Wins when |
|---|---|---|
| costmap | the league's scorecard (sway first) on `lot`, `university`, `campus`; plus **phantom** cells (lethal where Ravensim's world has nothing) and **missed** cells (a body with no lethal cell), on the parked-car and kerb courses | fewer phantoms and misses by a margin, 3 runs or more, comfort no worse |
| NDT | trials.md's localizer numbers: off (mean, worst), time over 1 m off, share of clouds with a pose, match ms | the same or better off, and a smaller, faster-loading map |
| things | false things on walls (the 5 Dec walls-at-0.5 m/s), people found on the crossing course | fewer false things, no person missed |
| cost | the load check: CPU and memory, before and after | written down; scores, not gates |

The car needs its own win on the Orin. A sim win is not a car win.

### 5.4 Steps, smallest first

| # | Step | Done when |
|---|---|---|
| 0 | Review this design (EGM) | review answered |
| 1 | `voxel-map-core`: keys, blocks, sums, fold-up, rings, decay | tests: a parent equals the sums of a direct build (property test); mean and covariance equal `ndt-core`'s on the same points |
| 2 | Golden check: recorded clouds (voxels' `python_vectors`) through the core | its level-1 band projection against today's cubes; ms per cloud written |
| 3 | `voxel-bake` on the campus's `ndt/` chunks → `voxels/` layer; `ndt-core` `from_sums` | NDT's cubes from `voxels/` equal those from PCD (to float rounding) |
| 4 | NDT challenger `ndt_map:=voxels` | trials.md's scores, 3 runs, beside `pcd` |
| 5 | The node `voxel_map` (own process), the three topics, `lidar_source:=voxel_map` | the costmap challenger scored in the league |
| 6 | things from the map, the place map as background | the things scores |
| 7 | Lab and Hall bakes through `voxel-bake`; the Monitor and web cubes read `voxels/` | the Lab page shows the room from the new layer |
| 8 | Into `aav_lidar_group` (in memory, one cloud read) | the load check |
| 9 | Swap each part that won; strip what it replaced (a `save/` tag first): `cells/`, scene-core's cells, the PCD chunks | each win recorded in `stacks.yaml` |

`lidar_scan` and `voxels` are never stripped: the safety locks read them.

---

## 6. Alternatives

| Alternative | Why not |
|---|---|
| Link OctoMap or OpenVDB | C++; our rule is Rust and no C++ of our own; neither holds NDT's sums |
| A true octree | pointer-chasing; the hash finds any block at any level in one lookup |
| TSDF (Voxblox, VDBFusion) | a 16-beam lidar is too sparse for clean surfaces; we need occupancy and Gaussians, not meshes |
| One map in `map` only | a GPS or NDT jump smears the live map; `odom` doesn't jump |
| Keep eight grids | the request; eight copies disagree at their edges |

## 7. Risks

| Risk | What we do |
|---|---|
| Ray casting is too slow (28,800 rays, 10 Hz) | one ray per voxel, not per point; cast at level 1, to 15 m; measure in step 2 |
| `f32` sums lose precision in big voxels | relative to the centre; `f64` from level 3 |
| A crash takes the costmap's lidar input away | own process first (step 5); `respawn`; the watchdog sees the topic stop |
| The map remembers a person who left | `misses` and `half_life`; things uses only the last 0.3 s |
| NDT on summed cubes differs from NDT on points | step 3 checks they are the same cubes |

---

## 8. Open questions (decided 14 Dec: the recommended answer each)

| # | Question | Options | Recommended |
|---|---|---|---|
| Q1 | Finest voxel | a) 0.1 m (as asked); b) **0.125 m** (powers of two) | **b**: every level tiles a 64 m chunk, and NDT's 1, 2, 4 m are levels 3-5 |
| Q2 | Which frame | a) one map in `map`; b) **live in `odom`, place in `map`**, one crate | **b**: no jumps in the live map; NDT matches against the place map |
| Q3 | Occupancy | a) clamped log-odds (OctoMap); b) **hit and miss counts**, log-odds worked out | **b**: counts sum to the parent, clamped log-odds don't |
| Q4 | Free space | a) a record for every voxel a ray crosses; b) **rays only touch existing voxels, plus a `seen` bit** | **b**: no records for air; Nav2's clearing works the same way |
| Q5 | Where it runs first | a) inside `aav_lidar_group`; b) **its own process, then the group (step 8)** | **b**: measured and crash-isolated while it is a trial |
| Q6 | How the costmap reads it | a) **cubes as PointCloud2 (today's layer, a topic switch)**; b) a new grid layer | **a** first; b only if the cubes' ray clearing fights the map's own |
| Q7 | The Lab bake's 0.2 m cells | a) keep 0.2; b) **0.25 m (level 1)** | **b**: one size; a desk is still a desk |
| Q8 | Old layers (`cells/`, `ndt/`) once `voxels/` lands | a) delete at once; b) **keep until each reader has won, then make them from `voxels/` or strip them** | **b**: don't cut early (19 Nov) |
| Q9 | May a safety lock ever read the map (e.g. kerbs it remembers) | a) yes, later; b) **no** | **b**: the request says so; the kerb memory stays in `voxels` |
