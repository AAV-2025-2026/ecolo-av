# Review: one stack for every car (the digital twin)

* **Design:** [2026-12-03_digital-twin.md](2026-12-03_digital-twin.md)
* **Date:** 2026-12-03
* **How:** EGM consolidated review, stages 5-9, nine reviewers in fresh contexts
* **Verdict:** **not ready to build.** The direction holds; the contracts and the safety-lock
  changes don't yet.

## The short version

| | |
|---|---|
| What holds | One domain per car, reuse of Ravensim per car, the world sim as a viewer, steps that merge alone |
| What breaks | Almost every 🔴 comes from **step 3** (live swaps change the safety locks) or **steps 6-7** (STANDS) |
| Biggest idea from the review | Approve steps 1, 4, 5 (G1, G2) now; give live swaps and STANDS their own designs |

## 🔴 Blockers

| # | Finding | Stages | Fix |
|---|---|---|---|
| B1 | **The swap grace is shorter than the swap** (1 s grace, 5 s for the new part's first message): a slow part trips STOP. And the io_mux README says two publishers get **no** grace: the grace weakens a safety lock, and `/system/parts` becomes its input | 5, 6, 7, 8, 9 | **Stop-then-start, no grace** (8): the silence is a WAIT that reopens by itself; G3 becomes "pauses, then resumes". Or a grace until live/failed, capped, never for `target:=car` |
| B2 | **STANDS can't pass today's gate**: it compares every sensor to one expected kind; unannounced real lidar/camera are REAL, the fakes STANDS → STOP either way | 7 | `target:=stands` with allowed kinds per sensor, or STANDS required on exactly the faked slots |
| B3 | **No message or service schemas**: CarInfo, PartSlot, Parts, SwapPart: fields, types, states, QoS, service name | 6, 9 | Write each `.msg`/`.srv` in the design |
| B4 | **The car file has no layout**, no precedence beside `stack:=` and `setup:=`; only 2 of 7 slots mapped | 5, 6, 9 | A full `real.yaml`; typed > car file > setup > stack; or `allowed:` lists in `stacks.yaml` |
| B5 | **Two publishers on `/sensors/lidar/points` on stands** | 7, 9 | The driver → `/sensors/lidar/points_raw` with `stands_twin` |
| B6 | **Simulator changes missing from step 5**: `set_entity_state` keeps a model moving at its twist; the entities list is re-sent whole; no `real_time_factor` launch argument | 5, 9 | Rows for `sim-node/src/main.rs`, `sim-core/src/node.rs`, `ravensim.launch.py`; reuse `camera_lockstep:=` |
| B7 | **The readers of source kinds are incomplete** (step 6): the stands test's own gate (`aav_actuator_tests/safety.py`), `car_test*.py`, hud-app, map-app, `camera_stream.py`, `sensor_mux.rs`, `replay.launch.py` | 9 | Add them; a test that fails on any unhandled kind |
| B8 | **Step 4's fallback is undesigned** (one link process per domain, if discovery leaks) | 9 | Measure first, as Q5; design the fallback only if needed |
| B9 | **No Risks & Mitigations section** | 7 | Add one (risk, failure, mitigation, step) |
| B10 | **"Twin" has four meanings; "car file" and "parts file" both used**; "virtual car" already means ego | 6, 7 | A glossary after the Overview; one word each |

## 🟡 Major

| # | Finding | Fix |
|---|---|---|
| M1 | The real-car swap guard can be met by software: `/safety/estop` has 8 publishers, one is the web page | The spine's hardware e-stop state; odom under 0.2 s old |
| M2 | `/world/others` into domain 42 serves no goal or user journey; stale poses can cause phantom braking | Add a goal ("the real car brakes for a virtual car") or keep 42 read-only |
| M3 | Casting the campus on the Orin breaks "the Orin runs no simulator" | Record the exception, with Ben's OK |
| M4 | Virtual cars drift apart in time under camera lockstep (breaks G2) | Real time whenever more than one car runs; drop `realtime:=auto` |
| M5 | Discovery: virtual cars LOCALHOST, domain 42 SUBNET; two laptops on 101 collide | Virtual cars LOCALHOST only; the world sim SUBNET only for 42 |
| M6 | "1.5 cores, 3 cars" unmeasured; three GPU camera renderers | Measure one car on a MacBook first; `--no-cameras` fallback |
| M7 | A Rust keeper starting Python launch descriptions | Each part one `ros2 launch` process group; defaults launch as today, the keeper takes a slot on its first swap |
| M8 | Rollback states (restoring, dead) and a failed rollback | Simpler: a failed swap leaves the slot empty, WAIT, a person picks |
| M9 | CUJ 4: a person beyond 4 m is replaced by cast points | Say "within 4 m" |
| M10 | The Bevy scene is in `aav_dev_window/src/main.rs` and `panels.rs`, not `scene.rs`; `debug-app` is raylib | Name the right code |
| M11 | Build and test registration: `aav_world` its own Cargo workspace; new launch tests in `aav_bringup/CMakeLists.txt`; `package.xml`, `Cargo.lock`, `rust_style`; message READMEs; `srv/` in rosidl | Add the rows |
| M12 | The web port and `--parts` aren't passed through `sim.launch.py` / `web.launch.py` | `web_port:=`, `web_parts:=` |
| M13 | Domain range vs `docs/platforms.md` ("0-101 safe on Linux"); `virtualcar` already ran on 117 | Reconcile in step 1; reuse `free_domain`, `in_use()` |
| M14 | Every step "behind a switch, off by default" isn't true (step 4 none, `--parts`, `realtime:=auto`) | Name each step's switch and default |
| M15 | Test names vague; paths without a root; a cell with 11 paths; shifted table columns | Full paths, `cargo test -p <crate> <name>`, sub-tables |

## 🟢 Nits (selected)

Q3, Q4 answered but listed open; D2-D6 not linked to the brief; Q-numbers clash with the
project's Q1-Q34; "commercial grade" unverifiable; acronyms (EKF, NDT, MPPI) in a glossary;
Future Improvements as its own section; "Not checked on the real car until then" in place of
"untested".

## Stage 8: what the review says to cut

| Cut | Saves |
|---|---|
| The swap grace (stop-then-start) | mux and watchdog changes, their vectors, a new input to a safety lock |
| Auto-rollback | the restoring/dead states |
| `/world/others` into domain 42 | the things-node change, a staleness filter, phantom braking, the write guard (one test: no publishers in 42) |
| `realtime:=auto` | detection logic |
| Live swaps on the real car (ask again: virtual cars only?) | the hardware e-stop source, odom freshness, typing the part's name |

Note: stage 8 also suggests reusing the tracker's live swap (`/track/set_parameters`); that was
removed with `aav_track` on 3 Dec (TODO 3.3b), so it no longer exists.

## Traceability

Stage reports (outside git): `~/aav-tests/egm-digital-twin/review/` —
`zoom_out_report.md` (5), `comprehension_report.md` (6), `critic_design.md`,
`critic_structural.md`, `critic_style.md` (7), `intermediate_zoom_out_report.md` (8),
`ir_readiness.md`, `ir_codebase.md`, `ir_style.md` (9).

| Item | From |
|---|---|
| B1 | 5 (grace vs README), 6, 7 design, 8, 9 readiness |
| B2 | 7 design |
| B3 | 6, 9 readiness |
| B4 | 5, 6, 9 readiness |
| B5 | 7 design, 9 readiness |
| B6 | 5, 9 codebase |
| B7 | 9 codebase, 9 readiness |
| B8 | 8, 9 readiness |
| B9 | 7 structural |
| B10 | 6, 7 style, 7 structural |
| M1, M3-M6, M9 | 7 design |
| M2 | 5, 7 design, 8 |
| M7 | 5, 6 |
| M8 | 6, 8 |
| M10-M13 | 9 codebase |
| M14-M15 | 9 style |

## Re-audit after the revision (the one EGM allows)

The design was revised with Ben's answers (3 Dec): all 7 steps kept; swaps on virtual cars only,
pause and resume (no grace); domain 42 watch-only. Two reviewers re-audited it.

| | |
|---|---|
| Resolved | B1, B3, B5, B8, B9, B10, M1-M15 (M2 and M1 by becoming non-goals) |
| Fixed after the re-audit | N1 (the pause is the watchdog's STALE hold, not the gate; the keeper waits for the new part's announcement; no JUMP between GPS parts); N2 (each target a set of kinds; `stands_topics`; `/safety/stands` a heartbeat from one named node, 0.3 s); a full car file with `launch:` per part and `stands:`; part launch files; `gps_part:=` (not `gps:=`); `camera_lockstep:=false`; `entity_poses` as a `PoseArray`; wrong paths; one publisher on `/system/parts`; domain 42 with rosout and parameter services off, best-effort reads; the real IMU and GPS drivers off on stands; the near/far rule (4 m radius, cut boxes) |

### Left open, on purpose

| Item | Why |
|---|---|
| DQ1: the interlock's hardware | the hardware lead's call; the topic is fixed |
| DQ5: one process for 42 and 61-80 | measured in step 4; the fallback is sketched |
| DQ6: casting on the Orin | needs Ben's OK |
| One virtual car's CPU | measured before step 5 |

Checked after the re-audit: a silent GPS is the watchdog's `LOST`, which clears by itself
(`aav_safety/README.md`); JUMP allows 5 m more than the car can drive (`sensor_watchdog.yaml`),
the geofence 2 m, both well over `sim_gps`'s 0.5 m noise. So the swap's pause clears by itself.

**Verdict after the fixes:** steps 1, 2, 3 and 4 are ready to build; 5
after the CPU measurement; 6 and 7 after DQ1 (and DQ6 for 7). EGM's one re-audit is used: any
further change gets a fresh review.

## Step 8 (added 3 Dec): its own short review

Ben asked for the three views in a browser (WebAssembly) as step 8. One reviewer
(implementation readiness) found 4 🔴, 5 🟡, 3 🟢; all fixed in the design: the WebSocket's
frames and rates; the map chunks, lanes and meshes served as files; built on a laptop, copied to
the Orin, not in git; the Views tab an iframe of `/views/`; the dependencies (axum `ws`,
`tower-http`, Bevy `webgl2`, `ewebsock`, `getrandom`, pinned `wasm-bindgen`/`wasm-opt`); one
thread, no file reads in the `web` feature; the fallback's files; voxels at 5 Hz and 3,000 cubes;
the Origin check; 10 MB gzipped; G7 measurable (10 s, 300 ms, 5 % of a core).

**Step 8 is ready to build after step 4 and its spike** (several canvases on one WebGL2 page).
