# Review: the lane layer plan

* **Design:** [2026-12-15_lane-layer-plan.md](2026-12-15_lane-layer-plan.md)
* **Date:** 2026-12-17
* **How:** EGM review: two reviewers in fresh contexts (design and scope; codebase accuracy
  and readiness), then the author's pass applying the fixes
* **Verdict before the fixes:** needs changes before step 2. No blockers; the "no version bump"
  claim and the folder model broke, and several rows were out of date.
* **Verdict after the fixes:** steps 1 and 6 ready to build; step 2 after the joiner's step 1
  (writers keep layers); the kerb parts wait for the joiner's step 9.

## The short version

| | |
|---|---|
| What holds | A plan, not a redesign; the order respects the gates; one writer of stops (behaviour, DQ4); only a person changes a lane (DQ6); the safety locks never read maps |
| What broke | Old writers drop the new layer; the "under version 3" refusal; two folder writers with no shared history; kerbs in the lane id space; two generation paths; MPPI and the Python lane pose still listed |
| Biggest change | One folder history (every writer from the linked folder, only Approve moves it); step 2 and 2b joined into one path through `lanemap-import` |

## 🟡 Major

| # | Finding | From | Fix in the plan |
|---|---|---|---|
| M1 | Old **writers** drop skipped layers and unknown keys (`manifest.rs:146`): `lanemap` and `next_id` lost on any rewrite | design | C1: every writer keeps them (the joiner's step 1) before step 2; a test with an old writer's folder |
| M2 | "Refuse under version 3" now passes a version-3 folder with no `lanemap/` | design | refuse when `layers.lanemap` is missing or 0 |
| M3 | The editor's lane save and `tile-join` fork separately: a lane edit lost beside a join, or clashing ids | design | "One history": both start from the linked folder, write `chunks-<n+1>/`; only Approve moves the link |
| M4 | Kerbs in the lane id space: coupling with no gain (kerbs remade each join; nothing refers to one by id) | design | C5 removed; kerbs keep their own ids (DQ7) |
| M5 | Two generation paths (`campus_lanelet.py` writing YAML, and its `.osm` through `lanemap-import`) | design | one: through `lanemap-import`; 2b joined into 2 |
| M6 | The kerb check "in the same tile" misses the next tile; `lanelet-map` can't read `kerbs/` through `map-tiles` (wrong dependency direction) | design | from any tile; the check in `map-tiles`; does nothing with no `kerbs/` |
| M7 | MPPI went on 15 Dec; lane pose is Rust (`lane-fix`) | design | out of the diagram; lane pose reads `lanelet-map` directly |
| M8 | Road route and lanes can disagree (a closed or one-way lane) | design | a failure table: a validator warning; "no lane path for road route", behaviour stops; a test |
| M9 | `/ego/ahead`'s "No stop lines yet" is already stale: behaviour sends `stop_line` today | codebase | fixed in step 1, in `interfaces.yaml` first |
| M10 | Step 5's "corridor from `/world/road_ahead`" goes against `aav_mpc`'s README (why the lane map) and names `mpc_lag` | codebase | the corridor loads `lanemap/` through `lanelet-map`, in `aav_mpc` |
| M11 | No files, tests or done-when for the changed steps | codebase | a table for steps 1, 2, 5, 6, 8, 8b, 10 |
| M12 | "Steps 1, 5 and 6 can start now": 6 needs 1, 5 now needs 2 | codebase | "1 and 6 now; 5 after 2" |
| M13 | Which joiner step way 1 and step 8 need disagreed (3 or 5) | codebase | the editor view is the joiner's step 5; kerbs its step 9 |

## 🟢 Nits

| # | Finding | Fix |
|---|---|---|
| N1 | The screens row said "after step 2" with no step doing it | step 8 |
| N2 | Step 8b needs step 1 too | "1, the joiner's step 9" |
| N3 | `lanemap-import`'s features row and README row | in step 2's done-when |
| N4 | DQ5's reason: 0.3 m is the joiner's fit limit, not its kerb agreement (0.2 m) | reason restated |
| N5 | The planner's third lane source (`Graph::Tiled`, `tiled.rs`, `--tiles=`) not in the clean-up | listed in step 10 |
| N6 | Which steps need `pixi run test` | 3, 4, 5, 9 |

## Confirmed by the codebase reviewer

`lanelet-map/src/` holds `lib.rs`, `routing.rs`, `tests.rs`, `bin/lanelet-route.rs`;
`Manifest::VERSION` 3, unknown layers in `skipped`; `tile-layers` has no `--lanemap` yet;
`/world/road_ahead` is 40 m (`road.rs` `LENGTH`), `look_ahead` reads it; `StopPoint` reasons
include `stop_line`; `LANE_GRAPHS` is `lanes_yaml`, `lanelet2`; `campus_lanelet.py`,
`lane_score.py`, `lane_data.py` exist; behaviour, the costmap and the MPC each read `lanes.yaml` today.

## Questions for Ben

Applied as recommended; say if you want otherwise.

| # | Question | Recommended |
|---|---|---|
| Q-a | Build `lanemap-import` now? | **yes**, as the campus's one generation path; nothing more until a foreign `.osm` turns up |
| DQ7 | Kerbs in the lane id space? | **no** |
| DQ8 | One folder history for lane edits and joins? | **yes** |
| DQ5 | The kerb check at 0.3 m? | **yes, a warning**; revisit with RTK |
| DQ3 | The route stays on roads, given the failure rows? | **yes** |

EGM's one re-audit has not been used: a further change gets a fresh review.
