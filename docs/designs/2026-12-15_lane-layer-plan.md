# The lane layer in RavenTiles: a build plan

* **Author:** Ben Woodhead
* **Status:** Proposed (15 Dec). A build plan for the accepted design, not a new design.
* **Date:** 2026-12-15
* **Request:** TODO row 14: "Lane layer in RavenTiles (lane-map design)". Our own lane layer;
  Lanelet2 only as an `.osm` importer; who reads it; how drives fix lanes.
* **Builds on:** [the lane map](2026-12-03_lane-map.md) (reviewed; L2, L3, L6 decided by Ben,
  3 Dec), [map tiles](../map-tiles.md), [the map joiner](2026-12-15_map-joiner.md)

---

## Why a plan, not a design

The lane-map design already settles the hard parts:

| Settled there | Section |
|---|---|
| what a lane, a line and a stop line hold; one id space | §2 |
| one YAML file per tile, `lanemap/`, loaded whole at start-up | §3, §4 |
| one reader, `lanelet-map` (renamed `map-lanes` later) | §5 |
| OpenStreetMap → first guess → the editor fixes it | §6 |
| the validator; gate 1 (format) and gate 2 (quality, sway ≤ 10 % worse) | §7 |
| what goes, when, after a `save/` tag | §8 |
| 11 build steps | its plan |

This page adds only what changed since 3 Dec, and the order to build it in.

**Nothing is built yet** (15 Dec): `lanelet-map/src/` holds `lib.rs`, `routing.rs`,
`tests.rs` and `bin/lanelet-route.rs`; no `yaml.rs`, `validate.rs` or `lanemap-json`.

---

## Glossary

| Word | Means |
|---|---|
| **lane layer** | the tiles' `lanemap/` layer: our own YAML lanes, lines and stop lines |
| **importer** | a tool that reads a Lanelet2 `.osm` once and writes a lane layer |
| **measured kerb** | a kerb line in the joiner's `kerbs/` layer, seen by 2 drives or more |
| **road ahead** | `/world/road_ahead`: behaviour's line and stops for the next 40 m |

---

## What changed since the lane-map design

| # | Then (3 Dec) | Now (15 Dec) | Change to the plan |
|---|---|---|---|
| C1 | `lanemap/` comes with **manifest version 3** | version 3 already went to the `scene` layer (5 Dec); since then a reader skips a layer it doesn't know (`Manifest::skipped`) | **no new version**: `lanemap/` is a new layer name, as `cells/` was |
| C2 | step 10 removes the XML reader (`from_osm`, `roxmltree`) | Ben, 14 Dec: Lanelet2 stays **as an `.osm` importer only** | keep `from_osm` behind a bin, `lanemap-import`; no node reads `.osm` at run time |
| C3 | "fixing the map by driving" is a later design (§12) | the [map joiner](2026-12-15_map-joiner.md) writes measured **`kerbs/`** | the validator and the editor use them (below) |
| C4 | the trajectory line not mentioned | the trajectory line is built (TODO 16): `look_ahead` reads `/world/road_ahead` | no new reader: it gets stop lines through behaviour (below) |
| C5 | `next_id` in `chunks.yaml` | the joiner's kerbs share the same id space | `next_id` comes in step 2, before the joiner's `kerb-bake` |

---

## Who reads the lane layer

```text
 lanemap/*.yaml ──▶ lanelet-map: load all, validate ──┬─▶ planner (route on lanes, lane centre, pass)
                                                      ├─▶ behaviour ──▶ /world/road_ahead ──┬─▶ ego, MPC, MPPI
                                                      │   (stop lines, lane bounds)          └─▶ look_ahead ─▶ the trajectory line
                                                      ├─▶ costmap (lane bounds)
                                                      ├─▶ map editor, web views (draw)
                                                      └─▶ lanemap-json ─▶ Python (lane pose, tools)
```

| Reader | Reads it how | Notes |
|---|---|---|
| **Route** (which roads) | `street_router` (`router: campus`) keeps OpenStreetMap's **road** graph | a road route is enough for "which roads"; lanes start at the planner |
| **Planner** (which lane, its centre) | `LaneRouter::from_lanemap`, `lane_graph:=lanemap` | the design's step 3 |
| **Behaviour** (stops, lane bounds) | the same loader, a `lanemap:=` folder parameter | the design's step 4; its stops go out on `/world/road_ahead` |
| **The trajectory line** | **not directly**: `look_ahead` already reads `/world/road_ahead`, whose stops include `stop_line` | once behaviour reads the lane layer, `road_why` can say `stop_line`; `/ego/ahead`'s note "no stop lines yet" is updated in that step |
| **Costmap** | lane bounds: soft (`solid`, `dashed`, `none`), hard (`kerb`) | the design's step 4 |
| **Screens** | the web views and the map editor draw lanes from the tiles | the views read `lanes/` today; `lanemap/` after step 2 |
| **Safety locks** | **never** | they read the raw sensors, not maps |

---

## How drives fix lanes

Three ways, smallest first. None changes a lane without a person.

| Way | What | When |
|---|---|---|
| 1. Draw over the drive | the editor draws the joined NDT points and the measured kerbs under the lanes; a person drags the lines | the design's step 8 + the joiner's step 5 |
| 2. Kerb check | the validator warns when a lane's `kerb` line is over **0.3 m** from a measured kerb in the same tile, or a measured kerb crosses a lane | after the joiner's step 3 |
| 3. Snap | in the editor, pick a lane line and a measured kerb: the line's points move onto it (one edit, undoable) | with way 2 |
| later | a paint picture from lidar intensity; lines snapped to paint | the design's §12; our NDT points keep x, y, z only |

```text
   kerb line (drawn)  ─────────────────────    ◀ 0.6 m off: a warning, drawn amber
   measured kerb      ═════════════════════      [Snap] moves the drawn line onto it
```

---

## The build order

The design's steps, with this page's changes. Each merges alone.

| # | Step (lane-map design) | Change here | Needs |
|---|---|---|---|
| 1 | Format and reader, validator, `lanemap-json` | none | - |
| 2 | Generator: `tile-layers --lanemap`, `next_id` | no version bump (C1) | 1 |
| 2b | `lanemap-import --osm F`: any Lanelet2 map to a lane layer | **new** (C2): `campus_lanelet.py`'s `.osm` goes through it | 1 |
| 3 | Planner challenger `lane_graph:=lanemap` | none | 2 |
| 4 | Behaviour and costmap | + `/ego/ahead`'s note (C4) | 2 |
| 5 | `mpc_lag`'s corridor from `/world/road_ahead` | none | - |
| 6 | Python tools, the road world | none | 1 |
| 7 | League, gate 1 | none | 3, 4 |
| 8 | The editor edits lanes | + draw measured kerbs; snap (C3) | 2, joiner step 3 |
| 8b | Kerb check in the validator | **new** (C3) | joiner step 3 |
| 9 | The default | none | gate 2 |
| 10 | Clean-up 1 | keep `from_osm` in `lanemap-import` only (C2); remove `lanes/`, `lanes_from:=`, the run-time `.osm` reads | gate 1 |
| 11 | Clean-up 2 | none | gate 2 |

Steps 1, 5 and 6 can start now; nothing waits on the car.

---

## Open questions

| # | Question | Options | Recommended |
|---|---|---|---|
| DQ1 | A new manifest version for `lanemap/`? | a) bump to 4; b) **no: a new layer name** | **b**: readers since 5 Dec skip it; the lane map's own file has `version: 1` |
| DQ2 | Keep the Lanelet2 reader after step 10? | a) delete it; b) **keep it as `lanemap-import` only** | **b**: Ben's "importer only"; other teams' maps come as `.osm` |
| DQ3 | Should the route level (`street_router`) read lanes? | a) yes; b) **no: roads for the route, lanes from the planner down** | **b**: one change at a time; revisit when one-way lanes on a two-way road matter |
| DQ4 | Does the trajectory line read the lane layer itself? | a) yes; b) **no: through `/world/road_ahead`** | **b**: one writer of "where the car must stop" (behaviour) |
| DQ5 | The kerb check's distance | a) 0.15 m; b) **0.3 m**; c) 0.5 m | **b**: about the joiner's fit (0.3 m) |
| DQ6 | May a drive change a lane by itself? | a) yes, snap automatically; b) **no: a warning, then a person snaps** | **b**: lanes carry rules; a person owns them (the joiner's DQ3) |

---

## Self-review (15 Dec)

| Check | Result |
|---|---|
| Overlap with the lane-map design | none repeated: this page lists changes and the order |
| Paths and names checked | `lanelet-map/src/` contents; `map-tiles/src/manifest.rs` version 3 = scene; `/world/road_ahead` (pub behaviour, sub ego, look_ahead, mppi, mpc...); `/ego/ahead`'s "No stop lines yet"; `street_router` `router: campus` |
| New names, marked new | `lanemap-import`, step 2b, step 8b |
