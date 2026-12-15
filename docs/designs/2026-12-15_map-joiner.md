# The map joiner: drives baked into the campus tiles

* **Author:** Ben Woodhead
* **Status:** Proposed (15 Dec). Not reviewed yet. Nothing built.
* **Date:** 2026-12-15
* **Request:** TODO row 13: "Map joiner: bake drives (NDT, cells, kerbs) into the campus
  tiles, design first". Ben, 9 Dec: OpenStreetMap is the input; drives add detail, drive by drive.
* **Builds on:** [map tiles](../map-tiles.md) (RavenTiles), [maps from drives](../maps-from-drives.md)
  (`map-drive`, `map-area`), [the map editor](../map-editor.md), [the Places tab](2026-12-13_places-tab.md)
  (the Hall bake, the Campus page's areas), [one voxel map](2026-12-14_one-voxel-map.md),
  [the lane map](2026-12-03_lane-map.md), [kerbs](../kerbs.md)

---

## Overview

Today the campus tiles are a **guess** made from OpenStreetMap (`pixi run campus`). A
recorded drive becomes its **own** map folder (`map-area`), beside the campus, never in it.
The joiner puts a drive's detail **into** the campus tiles, one area at a time, and only
after a person approves it.

```text
 OpenStreetMap ──▶ pixi run campus ──▶ maps/campus/chunks/      (the guess: every layer)
                                              │
 drives of one area ──▶ map-area ──▶ the area's map               (NDT, 2D map, labels)
   (Campus page:          (the Hall bake,     + kerb-bake ──▶ kerbs
    RECORD THE DRIVE)      bigger)                 │
                                                   ▼
                              tile-join ──▶ maps/campus/chunks-<n>/   (a NEW folder)
                                                   │
                              map editor: the change, drawn ──▶ Approve
                                                   │
                              maps/campus/current ──▶ the newest approved folder
                                                   │
                              Campus page: that area ✓
```

| Ben's idea | This design |
|---|---|
| "OpenStreetMap is the input" | `pixi run campus` stays the first layer of every chunk; nothing is lost if no one drives |
| "drives add detail, drive by drive" | one **area** at a time; each join is a new folder, and its record says which drives made it |
| "the same bake code as the Places bakes" | the Hall's bake (`map-area`) is the campus's bake; `tile-join` only cuts it into chunks |
| "with editor approval" | the editor shows what changes; nothing reaches a car until **Approve** |
| "the Campus page's areas ✓ come from it" | ✓ means **joined and approved**, not just driven past |

---

## Glossary

| Word | Means |
|---|---|
| **area** | one road stretch between two junctions, or one parking lot (`tools/campus_areas.py`) |
| **footprint** | an area's outline, widened by 12 m (the lidar's useful reach): the only place a join may change |
| **area map** | what `map-area` writes for one area from its drives: `ndt.pcd`, `map2d.pgm`, `chunks/`, `labels.yaml` |
| **join** | putting one area map into a copy of the campus tiles, inside its footprint |
| **approve** | a named person checks the join in the editor and accepts it |
| **the guess** | the tiles made from OpenStreetMap alone |
| **current** | the tiles folder every reader on the car opens (`maps/campus/current`) |

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| The campus NDT map and cells are **made up** from OpenStreetMap's buildings and trees | NDT matches real walls against guessed walls: the GPS drift fix (TODO 5) leans on a guess |
| A drive's map is its **own** folder (`maps/<area>/`) | the car can load the campus **or** a drive's map, never both |
| Kerbs are only seen live (the step finder and its memory) | the planner learns a kerb only when it is 8 m away |
| The Campus page's ✓ says "a drive passed within 12 m of 70 % of it" | driven is not mapped: nobody checked the result |
| Every Places bake writes its own folder shape (`maps/scenes/<place>/`) | two shapes for one idea |

---

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **One map** | the car loads one tiles folder: the guess where nobody drove, the drives where they did |
| G2 | **Area by area** | joining area B never changes a chunk outside B's footprint (a test compares every other file byte for byte) |
| G3 | **Approved before used** | no reader on the car opens a join that is not approved; `current` moves only on **Approve** |
| G4 | **Kerbs from drives** | a `kerbs/` layer: each kerb a line, from 2 drives or more |
| G5 | **One bake code** | the Hall and the campus run the same `map-area`; the joiner adds only the cut |
| G6 | **✓ from the join** | the Campus page shows ✗ not driven, ◐ driven, ✓ joined and approved |
| G7 | **Undo** | every join is a new folder; going back is pointing `current` at the one before |

## Non-Goals

* **Joining while the car drives.** A map is read once at start-up (the lane map's rule).
* **Lanes from drives.** The lane layer's own plan ([lane layer plan](2026-12-15_lane-layer-plan.md))
  reads the kerbs this design writes; it does not draw lanes from paint.
* **A new SLAM.** `map-drive` (KISS-SLAM) and `map-area` stay as they are.
* **The voxels/ layer now.** The one voxel map has not won yet (below).
* **Running on the Orin.** The bake needs the `slam` environment: a laptop does it.

---

## Critical User Journeys (CUJs)

### CUJ 1: Map lot P4

1. On the Campus page, P4 shows ◐ (driven once). The team drives it twice more: **RECORD THE DRIVE**.
2. P4 shows ◐ with "3 drives". A laptop on the car's network presses **BAKE P4**.
3. The laptop runs `map-area`, then `kerb-bake`, then `tile-join` into `maps/campus/chunks-7/`.
4. The page says "ready to check". A person opens it in the editor: P4's new walls in blue,
   removed guessed points in red, 14 kerbs in yellow, the footprint outlined.
5. They press **Approve and save**, with their name. `current` now points at `chunks-7`. P4 shows ✓.

### CUJ 2: A join that doesn't line up

The drives' GPS was poor. `tile-join` lines the area map up on the tiles' NDT points round
it; the move it needs is 3.4 m. Over the 2 m gate: the join is refused, the page says why,
and nothing is written.

### CUJ 3: Undo

The car drives P4 badly the next day. Someone runs `pixi run map-current chunks-6`. The next
start-up reads the tiles from before P4's join. P4 goes back to ◐.

### CUJ 4: A virtual car on the joined campus

`pixi run virtualcar world:=campus` reads `current` too. Ravensim's world is still drawn
from the scene layer (OpenStreetMap); its NDT and costmap layers now hold the real P4. The
virtual car localizes against the real walls (as the real car would) in a world drawn from
the guess: a gap the league shows.

---

## Technical Plan

### 1. The pieces, and what is new

| Step | Code | New? |
|---|---|---|
| record | the Campus page's RECORD THE DRIVE (`bags/*_campus*`) | exists |
| coverage | `tools/campus_areas.py` (`maps/campus/coverage.json`) | exists; gains ✓ from the joins |
| bake an area | `tools/map_area.py` (KISS-SLAM, ICP, passes) | exists: the Hall's bake (`web-app` `places.rs`) |
| kerbs | `kerb-bake`: the step finder (`aav_voxels` `voxels` crate) run on the area's clouds | **new** bin, no ROS |
| cut into tiles | `tile-join` in `map-tiles` | **new** bin, Rust, no ROS |
| check and approve | the map editor opens a tiles folder (exists); a **join view** | **new** view |
| point readers at it | `maps/campus/current` | **new** link |

### 2. `tile-join`: what changes inside the footprint

```text
   chunk 3_2, inside P4's footprint (shaded)
   ┌──────────────────────┐
   │ guess   ░░░░░░░░░░░░ │   ndt/:    guessed points in ░ out; the drives' points in
   │ guess   ░░ P4 ░░░░░░ │   cells/:  made again from the new ndt/ (map_cells.py --points)
   │ guess   ░░░░░░░░░░░░ │   fine/, coarse/: the area's 2D map in ░; the guess outside
   └──────────────────────┘   kerbs/:  the area's kerbs (new layer)
                              objects/: the drives' labels added (source: passes)
                              lanes, lanemap, stops, scene, lamps: untouched
```

| Layer | Inside the footprint | Outside |
|---|---|---|
| `ndt/` | the area map's points | the guess's (or an older join's) |
| `cells/` | remade from the new `ndt/` by `map_cells.py --points` | unchanged |
| `fine/`, `coarse/` | the area's 2D map (0.25 m; 1 m by the same rule `chunk-map` uses) | unchanged |
| `kerbs/` (new) | the area's kerbs | none |
| `objects/` | OpenStreetMap's kept; the drives' `labels.yaml` added, `source: passes` | unchanged |
| `lanes/`, `lanemap/`, `stops/`, `scene/`, `lamps/` | **unchanged**: a person edits them | unchanged |

* A chunk half in the footprint is cut by the footprint's outline, not at its edge.
* Points in a 1 m seam each side of the outline are kept from both, so NDT has no hole.
* A second join of the same area replaces the first one's points there (the newest drives win).

### 3. Lining up

The drives are fitted to GPS by `map-drive`. GPS can be metres off. So before the cut:

| Check | Rule | If it fails |
|---|---|---|
| move | ICP of the area's NDT map onto the tiles' NDT points in a 30 m ring **outside** the footprint (the parts nobody re-drove: the guess's buildings, or older joins) | over **2 m** or **3°**: refused |
| fit | ICP's mean point distance after the move | over 0.3 m: refused |
| nothing to fit | under 500 points in the ring (an open field) | the GPS fit alone, and a yellow warning in the join view |

The move is written in the join's record, never applied silently (the editor's rule).

### 4. Kerbs

```text
 the area's clouds, on map-area's poses ──▶ the step finder (voxels::steps) ──▶ steps per drive
        ──▶ kept if 2 drives or more saw a step within 0.2 m ──▶ joined into lines ──▶ kerbs/i_j.yaml
```

```yaml
# kerbs/3_2.yaml
version: 1
kerbs:
- id: 5004                    # from chunks.yaml's next_id (the lane map's one id space; added by its step 2)
  height_m: 0.14              # median step
  drives: 3                   # how many saw it
  points: [[-708.0, -768.2], [-660.0, -768.3]]
```

| Reader | Uses |
|---|---|
| our costmap (later, a switch) | a kerb line as `kerb` cost, before the lidar sees it |
| the lane map's validator (lane layer plan) | warns when a lane's `kerb` line is over 0.3 m from a measured kerb |
| the map editor | draws them; "snap a lane line to this kerb" |
| the safety locks | **never**: the live step finder and its memory stay theirs |

### 5. The record in `chunks.yaml`

```yaml
version: 3
layers: {..., kerbs: 12}
joined:
- area: lot-P4
  drives: [2026-12-20_campus_1, 2026-12-20_campus_2, 2026-12-21_campus_1]
  moved: {x_m: 0.41, y_m: -0.22, yaw_deg: 0.3}
  baked: 2026-12-21T15:02
  approved_by: Ben Woodhead          # empty until approved
  from: chunks-6                     # the folder it was joined into
```

* `kerbs` is a new layer name: readers since 5 Dec skip it (`Manifest::skipped`), so no new version.
* `joined:` is a new key. The manifest reader ignores keys it doesn't know (serde's default; no
  `deny_unknown_fields` in `manifest.rs`), but its writer drops them: `tile-layers` and `map-edit`'s
  save must carry `joined:` over (step 1).

### 6. Approval

| Rule | Why |
|---|---|
| `tile-join` always writes `chunks-<n+1>/`, never over a folder | the editor's rule: the map opened is never written over |
| the join view draws the footprint, points added (blue) and removed (red), kerbs (yellow), the move | a person sees the change, not the whole campus |
| **Approve and save** writes `approved_by`, then points `maps/campus/current` at the folder | one act; `current` is a symlink on Linux and macOS |
| readers open `current` once at start-up | a running car never sees a map change |
| an unapproved folder is never opened by a launch file (a test) | G3 |
| copying to the Orin: `pixi run campus --to-orin` copies `current` | the car gets only approved maps |

### 7. The Campus page's areas

| Mark | Means | From |
|---|---|---|
| ✗ | no drive | `coverage.json` |
| ◐ n | driven, n drives, not joined | `coverage.json` |
| ⏳ | baked, waiting for approval | the newest folder's `joined:` |
| ✓ | joined and approved in `current` | `current`'s `joined:` |

A lot's **Real** test on the Tests tab waits for ✓ (today it waits for "driven").

### 8. One bake code, honestly

| Place | Bake today | After this design |
|---|---|---|
| Lab (on stands) | `scene-core`'s still passes | the same |
| Hall | `map-area`, then `scene-core` bakes the 2D walls | the same |
| Campus area | none | `map-area`, then `kerb-bake`, then `tile-join` |

So the Hall and the campus share the bake (`map-area`); the Lab keeps `scene-core` because
the car doesn't move. When the one voxel map wins as NDT's map, `voxel-bake` takes all
three, and the joiner writes `voxels/` in the same footprint (the voxel design's step 7).
Today it has **not** won: as the costmap's lidar input it drove the s-course 5 of 5 but
slower, nearer the cones, at 320-430 MB ([trials](../trials.md#the-one-voxel-map-feeds-the-costmap-15-dec)).
NDT from `voxels/` is not scored yet. So the joiner writes `ndt/` and `cells/`, and stays
ready for `voxels/`.

---

## Alternatives Considered

| Alternative | Why not |
|---|---|
| Join chunk by chunk | a chunk holds parts of several areas; nobody drives "a chunk" |
| Join a whole drive at once | one bad drive spoils many areas; approval gets too big to check |
| Write into `maps/campus/chunks/` in place | no undo; a car could read a half-written folder |
| SLAM the whole campus in one run (all drives) | hours each time; one bad drive moves everything |
| Approve in the web page, not the editor | the editor already draws NDT, cells and labels; the page shows only the result |
| Drop OpenStreetMap once areas are driven | Ravensim still draws from it, and the areas nobody drove still need it |

---

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| A seam: NDT jumps where the guess meets a drive | the 1 m seam keeps both; the league drives across an area's edge |
| Guess and drive disagree by metres near the edge | the lining-up gate (2 m); the yellow warning in an open field |
| A parked car baked in as a wall | `map-area` removes what another drive saw through; 3 drives at different times |
| Kerbs from the step finder see grass edges | 2 drives must agree; heights 0.05-0.3 m only; the editor deletes |
| `current` points at a deleted folder | `map-current` refuses to delete the folder `current` names; readers refuse to start, and say so |
| Disk: one campus folder per join (about 400 MB) | `pixi run map-current --prune 5` keeps the newest 5 and `current` |

---

## Open questions

Numbered DQ1-DQ9, apart from the design doc's Q1-Q34. Each has a recommended answer.

| # | Question | Options | Recommended |
|---|---|---|---|
| DQ1 | What does one join cover? | a) a chunk; b) **an area**; c) a drive | **b**: the Campus page already speaks in areas |
| DQ2 | Where does a join write? | a) in place; b) **a new folder, `current` points at the approved one** | **b**: undo for free; the editor's rule |
| DQ3 | When a drive and OpenStreetMap disagree | a) **the drive wins for NDT, cells, costmap; OpenStreetMap keeps lanes, stops, scene until a person edits** ; b) the drive wins everywhere | **a**: geometry from the lidar, meaning (lanes, rules) from people |
| DQ4 | How many drives before an area may be joined? | a) 1; b) **2 at least, 3 asked for**; c) 3 a must | **b**: removing parked cars needs 2; the page asks for 3, as the Hall's 3+ passes both ways |
| DQ5 | The lining-up gate | a) none; b) **2 m and 3°, 0.3 m fit**; c) tighter | **b**: GPS without RTK is within about 2 m; tighten once RTK (TODO 11) is on |
| DQ6 | Kerbs: their own layer, or kerb lines in the lane map? | a) **their own `kerbs/` layer, measured**; b) into `lanemap/` | **a**: measured kerbs and drawn lanes stay apart; the editor snaps one to the other |
| DQ7 | Who approves? | a) anyone; b) **a named person, written in `approved_by`**; c) only Ben | **b**: the record says who; no gate on one person |
| DQ8 | Where does the bake run? | a) the Orin; b) **a laptop with the `slam` environment, as the Hall's** | **b**: KISS-SLAM may not run on the Orin (Places risks) |
| DQ9 | `voxels/` in the join? | a) now; b) **when the voxel map wins as NDT's map** | **b**: it hasn't won yet; don't build for a loser |

---

## Detailed Implementation Plan

Each step merges alone. Steps 1-4 need no car: they run on Ravensim drives of the campus
(`pixi run virtualcar`, then `pixi run record-drive`). Run `tools/test.sh`; steps 6-7 touch
launch files and the web page: `pixi run test`.

| Step | What | Files | Done when |
|---|---|---|---|
| 0 | Two Ravensim drives of lot P4, recorded | `bags/` (not in git) | `map-area` makes P4's map from them |
| 1 | `tile-join`: footprint, cut, seam, the record; `joined:` read and kept | `map-tiles/src/join.rs`, `bin/tile-join.rs`, `manifest.rs` | tests: chunks outside the footprint byte for byte; a second join replaces the first; old readers skip `kerbs` and `joined` |
| 2 | Lining up | `map-tiles/src/join.rs` (ICP from `ndt-core`) | tests: a 1 m move found; a 3 m move refused |
| 3 | `kerb-bake` | `aav_voxels/crates/voxels/src/bin/kerb-bake.rs` | on the Ravensim drives, the lot's kerbs within 0.2 m of the world's |
| 4 | `map-current` (point, list, prune) | `tools/map_current.py`, `pixi.toml`, README's "Every command" | tests: refuses to prune `current` |
| 5 | The editor's join view and **Approve** | `map-edit/src/tiles.rs`, `aav_dev_window/src/map_edit/main.rs`, `docs/map-editor.md` | `map-edit/tests/folders.rs`: approve writes `approved_by` and moves `current` |
| 6 | Readers open `current`; launches refuse an unapproved folder | `campus_world.py`, the launch files that name `maps/campus/chunks` | launch tests |
| 7 | Campus page: ◐ ⏳ ✓, **BAKE** per area | `tools/campus_areas.py`, `web-app/src/places.rs` | the page's tests; P4 ✓ on the virtual car |
| 8 | The first real area | car day | a lot ✓; NDT's score on it beside the guess's, in `docs/trials.md` |

`docs/features.md` gets a row (World: the map joiner) in step 1's commit; `docs/map-tiles.md`
gains the `kerbs/` layer and the `joined:` key in steps 1 and 3.

---

## Self-review (15 Dec)

| Check | Result |
|---|---|
| Structure: Glossary, Problem, Goals, Non-goals, CUJs, Plan, Alternatives, Risks, DQs, steps | present |
| Paths named that exist | `tools/campus_areas.py`, `tools/map_area.py`, `tools/map_cells.py`, `tools/campus_world.py`, `map-tiles/src/manifest.rs`, `aav_voxels/crates/voxels` (`memory.rs`, steps), `web-app/src/places.rs`, `map-edit/src/tiles.rs` |
| New, marked new | `tile-join`, `kerb-bake`, `map-current`, `kerbs/`, `joined:`, `maps/campus/current` |
| Checked against the code | `manifest.rs` has no `deny_unknown_fields` (old readers read `joined:`); its writer would drop it: step 1 carries it. `next_id` does not exist yet: the lane map's step 2 adds it; until then `kerb-bake` numbers from 1 per folder |
| Scores quoted | the voxel map's 15 Dec costmap trial (`docs/trials.md`) |
