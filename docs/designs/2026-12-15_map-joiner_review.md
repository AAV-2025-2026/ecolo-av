# Review: the map joiner

* **Design:** [2026-12-15_map-joiner.md](2026-12-15_map-joiner.md)
* **Date:** 2026-12-17
* **How:** EGM review: two reviewers in fresh contexts (design and scope; codebase accuracy
  and readiness), then the author's pass applying the fixes
* **Verdict before the fixes:** needs changes. Two blockers (no ICP in `ndt-core`; step 0 can't
  record campus drives), many majors.
* **Verdict after the fixes:** steps 0-2 and 4 ready to build; step 3 waits on DQ11; step 5
  needs the Approve action's screen drawn; kerbs moved out (step 9, later).

## The short version

| | |
|---|---|
| What holds | One area at a time, a named person approves, a new folder each join (undo for free); drives give shapes, people give meaning (DQ3); the voxel map waits until it wins |
| What broke | A new `current` link no reader opens; the manifest writer already drops layers; no ICP to call; lining up on the OpenStreetMap guess; approval written into a folder that is never written over |
| Biggest change | `maps/campus/chunks` **is** the link (no reader changes); kerbs become a later step |

## 🔴 Blockers

| # | Finding | From | Fix in the design |
|---|---|---|---|
| R1 | `ndt-core` has no ICP, only the NDT matcher (`matcher.rs` `align`); the only ICP is open3d's, in Python (`map_drive.py`) | codebase | §3: the NDT matcher does the fit; the 0.3 m check is the mean nearest-point distance worked out after it |
| R2 | Step 0 can't make campus drives: `record-drive --sim` always records `world:=test_lot`, and its real-car folders aren't `*_campus*`, which `campus_areas.py` counts | codebase | Step 0: `virtualcar world:=campus places:=true`, the Campus page's RECORD THE DRIVE, lot P4 from `lots.yaml` |

## 🟡 Major

| # | Finding | Fix in the design |
|---|---|---|
| M1 | Every reader names `maps/campus/chunks` (sim, navigation, things, costmap, NDT, the editor, the web page's `maps.rs`); a new `current` link is invisible to all of them | the link **is** `maps/campus/chunks`; the first join moves today's folder to `chunks-0/` |
| M2 | Things' background and the chunk loaders re-read chunks as the car moves; a link flipped mid-run mixes two folders | readers resolve the link once at start-up and keep that path |
| M3 | Two joins baked from the same folder: approving the second drops the first | Approve refuses unless `from:` is the folder the link names now |
| M4 | Removing every guessed point in the footprint leaves holes where the drives saw nothing | the guess goes only where the drives saw (points, or free space seen through) |
| M5 | Lining up on the OpenStreetMap guess pulls real walls onto guessed ones | fit only to joined areas; for the first areas, the GPS fit, the move recorded and not applied, a yellow warning |
| M6 | `Manifest::write` drops every layer it skips: `cells`, `lamps` and `voxels` are already lost on a rewrite | step 1: the writer keeps skipped layers and unknown keys, with a test |
| M7 | Approval written into `chunks.yaml` breaks "never written over"; the editor's save writes a new drive-shaped folder, not tiles | Approve is its own action: `approval.yaml` beside the tiles, then the link moves |
| M8 | Kerbs have no reader yet; `kerb-bake`'s inputs (bag topics, poses, MCAP without ROS) are undefined | kerbs moved to step 9, later; the inputs listed as what it needs first |
| M9 | `map_cells.py` hardcodes `<map>/chunks` and remakes a whole folder | `--out` and a chunk list; only touched chunks remade |
| M10 | `map-area`'s `chunks/` are cut on its own origin, not the campus grid | `tile-join` cuts from `ndt.pcd` and `map2d.pgm` |
| M11 | `labels.yaml` holds "seen by one drive" cells, `class: other`, boxes, ids from 1 | only labels a person relabelled; renumbered from the folder's highest id |
| M12 | Campus folders already hold `voxels/`; a join would leave them the guess | step 3 remakes them in the footprint (DQ11) |
| M13 | BAKE on the car's page would run on the Orin (`places.rs`), against DQ8 | the Orin's page has no BAKE; the bake is on a laptop's page |
| M14 | Whole-campus files (`campus.pgm`, `maps/ndt/campus.pcd`) and the web's `.gz`/`.br` copies would serve the old guess | stale `.gz`/`.br` deleted; the whole-campus files' readers listed in step 6 |

## 🟢 Nits

| # | Finding | Fix |
|---|---|---|
| N1 | Double walls in the seam when the fit is 0.3 m | keep both only under 0.1 m; otherwise a hard cut |
| N2 | A full 400 MB copy per join | hard links for unchanged chunk files (DQ12) |
| N3 | The "two folder shapes" problem row had no goal | moved to a non-goal |
| N4 | "A second join replaces the first" said only for points | objects from passes too; OpenStreetMap's stay |
| N5 | `ndt_chunks` defaults to empty on the car | G1 names the new default; G3 limited to the defaults |
| N6 | Area ids are `lot:P4`, `road:<name>:<n>`; roads are lines | the glossary says so, and how a road's footprint is buffered |
| N7 | Kerb heights 0.05-0.3 m can't happen (the finder: 0.10-0.5 m); "8 m" is 4.7-8.6 m | fixed |
| N8 | `--to-orin` copies a hard-coded `chunks`; `scp -r` follows a link | the Orin gets a real folder named `chunks`, no link |

## Confirmed by the codebase reviewer

`manifest.rs` has no `deny_unknown_fields` and lists skipped layers; `Layer` has `fine`,
`coarse`, `ndt`, `lanes`, `stops`, `objects`, `scene`; `ObjectSource::Passes`;
`campus_areas.py`'s `SEEN_WITHIN` 12 m, `MAPPED` 0.7 and `coverage.json`; `map_area.py`'s
outputs; `voxels::steps` and `StepMemory`; the editor's `folders.rs` tests and `tile-layers`.

## Questions for Ben

Applied as recommended; say if you want otherwise.

| # | Question | Recommended |
|---|---|---|
| DQ2 | The link: `maps/campus/chunks` itself, not a new `current`? | **yes**: no reader changes |
| DQ5 | Line up only on joined areas; the first areas on GPS with a warning? | **yes**, until RTK |
| DQ10 | Kerbs in this design or a follow-up? | **follow-up** (step 9) |
| DQ11 | A join's `voxels/`: remade, marked stale, or left? | **remade** in the footprint |
| DQ12 | Hard links or full copies? | **hard links** |

EGM's one re-audit has not been used: a further change gets a fresh review.
