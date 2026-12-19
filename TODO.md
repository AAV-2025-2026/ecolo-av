# TODO

Only what is left (Ben, 17 Dec). Finished work is in git and in
[features](docs/features.md); the list as it was before is in
[todo-done](docs/history/todo-done.md#the-whole-list-as-it-was-on-17-dec-before-only-what-is-left).
What we tried and removed: [lessons learned](docs/history/lessons-learned.md).

- Ben's messages, word for word: `docs/history/messages-*.md`.
- Status: ⬜ not started · 🔧 started · 🟡 built, not yet proven · ✅ done (then the row goes).

## 0.6: feature complete, or close to it

One 0.6 PR, after #83 merges (Ben: not smaller PRs).

| # | What | Status |
|---|---|---|
| 1 | **Timing fixes**: the start-up race (`car-test --sim`'s "no /vehicle/odom for 0.5 s"); the navigator drops a goal on a 1.2 s old pose; waits behind a pacing walker; `course_run`'s cone spawn reply lost; the costmap's "2.0 s old (limit 2.0 s)" | ✅ 17 Dec, 12 of 12 runs ([scores](docs/trials.md#the-06-timing-fixes-17-dec)); the odometry stop not reproduced: its words now say which clock stalled |
| 2 | **Python off the real car**: `street_router`, the Victron battery, the radar's `pcl_pub`, `camera_stream`, the legacy bridge; the detector after the Rust detector runs on the Orin | 🟡 17 Dec: battery, radar, `street_router`, the encoder over UDP and `steering_limits` in Rust, their Python removed (tags `save/*-py-2026-12-17`). `camera_stream` and the detector (2a). 2b ✅ 17 Dec. Left: 2a on the Orin |
| 2a | **`aav_camera_stream_py` off the car**: on the car it hosted the Python detector in the same process, so it went with the detector ([the upgrade runbook](docs/car-computer-upgrade.md#the-last-python-off-the-car-todo-2a)) | 🟡 17 Dec: the Orin's `orin.yaml` runs the Rust streams and the Rust detector on their pictures (`detector_impl:=rust`, the only one); on Linux the detector opens ONNX Runtime at start (TensorRT, then CUDA, then the CPU); `aav_camera_stream_py` and `aav_detector_py` deleted (tag `save/camera-stream-detector-py-2026-12-17`). Left: build the Jetson ONNX Runtime on the Orin after the reflash (no download exists for JetPack 7.2: [steps](docs/onnx.md#the-jetson-build-jetpack-72-no-download-yet)), then run it there; the laptop's detector needs JPEG in the Rust detector |
| 2b | **`aav_legacy_py` into `aav_legacy`**: `legacy.launch.py`, `legacy.yaml` and the Python bridge modules (the Rust's yardstick in `gen_vectors.py` and the chain tests; the library `tools/esp32_qemu` uses). No Python node of it runs on the car now. About a day: many tools and tests import it, and the HUD reads `legacy.yaml` (`include_str!`). `aav_spine_py`'s CAN codec contract and launch files stay where they are | ✅ 17 Dec: `aav_legacy` holds `legacy.launch.py`, `legacy.yaml` and the Python modules as the Rust's yardstick (`aav_legacy/`, never installed) with their tests; the chain tests run the Rust bridge only; `aav_legacy_py` and its Python node deleted (tag `save/legacy-py-2026-12-17b`) |
| 3 | **EGM reviews** of the three designs ([map joiner](docs/designs/2026-12-15_map-joiner.md), [lane layer](docs/designs/2026-12-15_lane-layer-plan.md), [RavenBody](docs/designs/2026-12-15_raven-body.md)), and the **car-computer upgrade runbook** (Orin JetPack 7.2, the Pis) | ✅ 17 Dec: the three reviews, fixes in the designs, questions for Ben in each `_review.md`; the runbook: [car-computer upgrade](docs/car-computer-upgrade.md) |
| 4 | **Core ML direct** in the Rust detector on Macs (ort's Core ML route costs 3-5x the CPU: [detector test](docs/detector-test.md)) | ✅ 17 Dec: `backend:=auto` runs the `.mlpackage` through Core ML itself on a Mac (objc2-core-ml); same boxes (parity test); 7 ms, 46-53 % CPU, 0.26 GB against ort's Core ML 9 ms, 77 %, 1.7 GB ([numbers](docs/detector-test.md#the-rust-detector-on-core-ml-itself-17-dec)) |
| 5 | **The simulator's Python to Rust** | 🟡 17 Dec: `sim_adapter`, `sim_imu`, `sim_gps`, `sim_radar`, `sim_lidar_relay`, `sim_camera_relay`, `scripted_driver` and `mock_battery` in Rust, their Python removed (tags `save/*-py-2026-12-17`); the sim drives the same ([scores](docs/trials.md#the-simulators-nodes-in-rust-17-dec)). Left: 5a. Stays Python: the launch files and what they import (`faults.py`, `sources.py`, `worlds.py`), and `truth_localizer` (a test only, `truth_pose:=true`) |
| 5a | **`sim_esp32` to Rust**: the 2025-26 C++ ESP32 standing in behind the real `legacy_uart_bridge` (`esp32:=true`): its firmware logic (`esp32_firmware.py`, 120 lines), the TCP link where the newest connection wins (`esp32_link.py`, 75), the node (102) and its status page, HTTP and WebSocket (`esp32_page.py`, 329), with `test_esp32_*` and `test_legacy_chain`. About a day, mostly the page. Or make `esp32_impl:=rust` (`virtual_esp32`, the Rust firmware) the default and drop the C++ stand-in: Ben's call, as it changes which firmware the sim models | ✅ 17 Dec (Ben: "Rust ESP32 default"): `virtual_esp32` is the only stand-in (`esp32_impl:=` takes only rust); the Python `sim_esp32`, its page, `tools/esp32_status_sim.py` and the C++ chain test removed (`save/sim-esp32-py-2026-12-17`) |
| 6 | **Safari**: clicks don't reach the egui panels in the views | ✅ 17 Dec: not Safari's own: the loading card, once gone, was only see-through and lay over the ATTACH panel (its boxes, its folded header) in every browser; now hidden, and the small card lets clicks through. `web-views-check --browser webkit --click-attach` (and Chromium) PASS, every window and the debug one alone. Safari on screen: Ben's eyes |
| 7 | **Camera + lidar box match** (the parked car named in 3 of 4 runs), then score P5's car boxes | ✅ 17 Dec: the match far off was fine (5 of 5 named, IoU 0.8-0.9); the name was lost near it (0 % of the looks within 6 m), so the 4.5 m box never showed while passing. A still thing now keeps its name 30 s, a new car-sized thing in its place takes it, vehicle boxes match a car-sized still thing on its bearing, boxes turned into base_link: 100 % within 6 m in 4 of 5 runs ([scores](docs/trials.md#the-parked-car-keeps-its-name-17-dec)). Left: 7a |
| 7a | **OVERSPEED at the stop line** in one parked-car run: after going round, the sensor watchdog latched (asked 0.23 m/s, did 0.46 for 2 s) at the road world's stop line, so the goal was never reached | ✅ 17 Dec: the speed loop braked only on what was past its 0.2 m/s coast band, so a car 0.2-0.3 m/s too fast slowed under the watchdog's 0.3 m/s². Past the band it now brakes on the whole overspeed (spine-core, the car model, the MPC's model); the watchdog unchanged. Parked car 3 of 3, no OVER warnings ([scores](docs/trials.md#the-rust-esp32-stand-in-and-overspeed-at-the-stop-line-17-dec)) |
| 8 | **Voxels**: `/perception/voxel_map/new` cubes drawn orange, and one reader of them | ✅ 17 Dec: the voxel map's cubes holding a `/new` cube go out `new` and draw orange in the Views; `things` reads `/new` with `cubes_from:=voxel_map` (the Lab with a bake); unit and launch tests; never seen live (no baked room run) |
| 9 | **First-drive safety checklist**: e-stop, RC override, speed cap, the watchdogs on stands; signed off ([test card](docs/test-card.md)) | 🟡 17 Dec: written, [first-drive checklist](docs/first-drive-checklist.md); signed on stands at rung 2a |
| 10 | **Nightly driving scores**: s-course, parked car, walker, 3 runs each on the Mac; a score graph; scores, not gates | ✅ 17 Dec: `pixi run nightly`, a row a run in `~/aav-tests/nightly/scores.csv`, the graph `scores.png`; a launchd example ([nightly](docs/nightly.md)), not installed. First night: the parked car 3 of 3, both courses 0 of 3 (10a) |
| 10a | **The courses fail with the Rust ESP32 stand-in**: since `virtual_esp32` became the only one (17 Dec), `course s-course` (`setup:=car`, `esp32:=true`) wanders in loops, 0 of 5 gates in 6 of 6 runs; with `--launch esp32:=false` it passes (5 of 5, 119 s). Find what the Rust stand-in does differently from the Python one (`save/sim-esp32-py-2026-12-17`): steering, speed or the wheels' count | ✅ 17 Dec: it steered the other way. The bridge's `steering_sign` -1 against the firmware's calibration (3500 = left); `virtual_esp32` now takes the bridge's sign; golden vectors from the Python. s-course 3 of 3, walker 3 of 3. The real car drives as before, but its two configs disagree on left: Q2 ([scores](docs/trials.md#the-rust-esp32-stand-in-and-overspeed-at-the-stop-line-17-dec)) |
| 11 | **Status in pictures**: one page | ✅ 17 Dec: [status in pictures](docs/status-pictures.md) |
| 12 | Profiling: see [Profiling (down the road)](#profiling-down-the-road), 0.7 | - |
| 13 | **Reword the "error bars under 20 %" card** in [team tasks](docs/team-tasks.md): the localizer's stated uncertainty within 20 % of its real error | ✅ 17 Dec: the localizer target on card 10 (NEES 2.1 to 4.7); card 21's error bars, which are the car's fitted numbers, said plainly; a "Pick a card" note at the top |

## The real-car testing ladder

Each rung on the virtual car first, then the real one ([try the car](docs/try-the-car.md),
[test card](docs/test-card.md)). Record every drive.

| Rung | Where | What | Status |
|---|---|---|---|
| 1 | **The Lab, on a Mac** | the real lidar and a USB camera on a Mac, no Orin: record, bake the room, walk in front ([Lab on the Mac](docs/lab-on-the-mac.md)) | 🟡 tried 16 Dec |
| 2a | **The first-drive checklist, on stands** | every stop proved and signed before the car drives itself: e-stops, RC and joystick, speed cap, watchdogs, one backend, link loss ([first-drive checklist](docs/first-drive-checklist.md)) | ⬜ |
| 2b | **The car on stands** | wheels off the ground: the pedals, the steering's ends, every stop, the watchdogs; needs 2a signed | ⬜ |
| 3 | **The Hall** | point to point indoors, no GPS: learn the hall, NDT with AMCL as a check, slow | ⬜ |
| 4 | **The Lot** | a test course (`pixi run course s-course`) on a closed parking lot; the stop at B; three hard stops from 3 m/s and a step steer each way, recorded, for the body's springs (`tools/fit_springs.py`) | ⬜ |
| 5 | **The campus** | record a drive with the lidar and cameras; the campus map in time | ⬜ |

## The hardware lead's items

Hardware choices are the hardware lead's ([hardware layer](docs/hardware-layer.md)).

| What | Status |
|---|---|
| The Orin on JetPack 7.2, after every car computer is backed up and a restore proven ([the runbook](docs/car-computer-upgrade.md)) | ⬜ |
| The ESP32 on a fixed address on the router | ⬜ |
| What each stop cuts; the brake on power loss; the e-stop input (B3, B4, Q3, Q6) | ⬜ |
| CAN: U7 fitted, the actuators' wire counts, the rotors ([CAN plan](docs/can-plan.md)) | ⬜ |
| Power: 5 V for the Pis, the 12 V rail, the Orin's supply, a wiring diagram, a 1 h soak | ⬜ |
| A speed sensor on the driven wheels; steering and brake position sensors | ⬜ |
| Weigh the car; the wheel diameter; the tracks; the sensors' positions on tape ([car numbers](docs/car_measurements.md)) | ⬜ |
| The steering actuator's ends and centre; then brake and throttle | ⬜ |
| Cameras on the Orin and the Pi, and their calibration | ⬜ |
| An RTK receiver (ZED-F9P or F9R), if wanted: the NEO-M9N is not one | ⬜ |
| A big SSD for recording (87 GB an hour) | ⬜ |
| The people named for car days: e-stop person, safety driver | ⬜ |

## 0.8

Ben, 18 Dec: "lets move some of this to version 0.8".

| # | Work | Status |
|---|---|---|
| 1 | [Places as the home](docs/designs/2026-12-18_places-home.md): pick a place (Lab, Hall, Test track, Campus), each with ① Map ② Watch ③ Test ④ Record ⑤ Process. The record strip (REC, MARK, the last 60 s kept, tags) on the Orin; Map live (passes, gaps); Watch (walk in front: the pill, the camera's name; noise; the body; speed, braking, turning); Process on the Orin while parked, or a laptop, through Approve; the tabs regrouped | 🔧 18 Dec: step 1 (the [review](docs/designs/2026-12-18_places-home_review.md), folded in), step 2 (the record strip, tried on this Mac), step 3 (① Map, live), step 4 (② Watch: the layouts, the Body panel; seen in Ravensim with the walker), step 5 (⑤ Process: `car-fit` reads bags in Rust, the jobs, parked-only), 5b (RUN ALL in Ravensim: a hidden steering lag 0.30 s found 0.304, dead time 0.06 found 0.07); 19 Dec: step 6 (the tabs grouped: Home, Driving, After, Inside), step 7 (the Test track place; the s-course run from the page PASSED); leftovers: `car-fit` reads zstd bags (a mapping drive's; `ruzstd`); Betsi's Allan report and picture in Rust (`car-fit allan`, `pixi run allan`), matched to her Python on 4 inputs (every number equal), the Python removed (tag `save/allan-python-2026-12-19`); the walker named in Watch: Ravensim's person a figure, not a post, and on the ground (it floated 0.9 m up): person named on perception's course 0 % → 93 %, the s-course's walker in front 0 % → 66 % |
| 2 | The level body's fits from a real drive: τ, the pivots, the springs (`car-fit`, rung 4's hard stops) | ⬜ needs the car |
| 3 | RUN ALL and sim against real ([the car is what it is](docs/designs/2026-12-18_places-home.md#the-car-is-what-it-is)): each place's tests run by the scripted driver, fitted, replayed in Ravensim, the numbers taken by the data's checks; tried first on a virtual car with hidden numbers | 🟡 19 Dec: the steering on a virtual car with hidden numbers (`pixi run run-all`): lag 0.300 → 0.304 s, dead time 0.060 → 0.070 s, all 5 checks PASS, taken into a copy. 19 Dec (later): the brake (lag 0.350 → 0.352) and the springs (pitch 1.40 Hz → 1.41, roll 2.60 → 2.57, the delays 0.080 → 0.074 and 0.030 → 0.029 s), every check PASS ([hidden against found](docs/designs/2026-12-18_places-home.md#sim-against-real)); the stop check turned the right way (a quicker brake is refused, a slower one taken). Left: the pivots, the replay through the whole `car-model` (today the lag model), NEXT between tests on the real car, the springs' drive by the scripted driver (today `/drivers/tests/cmd_vel` from `run_all.py`), the wheel node's window (the pitch needs a better speed than the measured-wheels guess) |
| 4 | Left from 0.7: the lane layer's gate 2, then its steps 9 and 11; the map joiner's step 8 (real drives) and 9 (kerbs); RavenBody's walls as colliders, people, pushed cones, a robot's sensor nodes (PQ6) | 🟡 19 Dec: gate 2 run, 3 runs a leg ([scores](docs/trials.md#the-lane-layer-gate-2-19-dec)): **not passed**, the default stays `lanes.yaml`. Lot tie, campus +9 % (inside the spread), University +29 %. Fixed on the way: the lot started nothing on `lane_graph:=lanemap`; a "detour" the lattice drove anyway (campus: 71 % over the centre line → 2 %); lane centres 0.25 m toward the kerb; a full-lock corner every metre. Afternoon: lots left to the lattice (a lane's `kind: parking_aisle`, kept in the map), gate 2 again ([scores](docs/trials.md#the-lane-layer-gate-2-again-19-dec-afternoon)): **still not passed**, out of P4 ties, University +29 %, campus +18 %. Ben: `pixi run get campus-osm`, `pixi run campus`, then `tile-layers` into `chunks-1` (the trials page says how) to give the tiles the kinds. 19 Dec, RavenBody's leftovers ([built](docs/designs/2026-12-15_raven-body.md#built-in-08-19-dec)), our own physics, no engine: walls stop the car (never through), a person touched is a hit (the course fails in a big red line), a cone touched slides away (the course counts it and how far); `/vehicle/sim/contacts`; a robot in its own namespace with its lidar, IMU and TF tree (`pixi run robot`: PASS, 7 of 7 links). The scores unchanged: s-course PASS (109 s), nightly 3 of 3 (s-course 110.9 s, the walker 143.0 s, the parked car named). Left: the turns (onto University Drive, the campus's long legs), gate 2 again, then steps 9 and 11; the joiner's 8 and 9; a partner's own robot (PQ6) |
| 5 | Perception: a parked car's box turned once (the first direction kept), the car seen from behind never named, long walls drift, a roof piece named truck, map → odom jumps | ✅ 19 Dec ([scores](docs/trials.md#the-perception-course-19-dec)): the box's way revisable on a longer side (turned 0 in 3 runs); Ravensim's car drawn as a car (from behind: named 0 % to 100 %); a thing coming into view gets no speed (tested; no wall on the course); a vehicle's name only for a thing 0.9 m across; the score puts things on the true pose and counts turned boxes and moving statics. Left: 5a |
| 5a | Moving statics: 1-2 cube pieces of a parked car's side, 22-30 m off, hit in a new place each look, move 1-5 m/s for under a second (4-8 a run). Grouping, not tracking; and Ravensim's parked car is 2.1 m long, so its 4.5 m box sits 1 m off | ⬜ |
| 5c | The level body reads 14-27 % high at a hard stop's peak in Ravensim (`pixi run hard-stop`, 19 Dec; 45 % before the 18 Dec fix; target under 10 %); find what is left (the push still late or too small, the springs model's lever arm, the filter's gravity weight) | ⬜ |
| 5b | Flaky tests: `aav_ntrip` `test_frames_out_login_and_position_back` ("no RTCM published", passes 4 of 6 alone). rclrs 0.8's `executor.spin` sometimes returns RCL_RET_TIMEOUT with no timeout asked: `parts_keeper` died of it in a busy test run and now spins again (19 Dec), as `pose_check` and `panel-feed` do; the other Rust nodes still call `spin` once and would end the same way | ⬜ |
| 6 | On the Orin, after the JetPack 7.2 reflash: the Jetson ONNX Runtime build, the Rust detector on TensorRT, P3's `perf` flame graphs | ⬜ needs the Orin |

## 0.7

### The order (Ben, 17 Dec)

All the work first, then one round of tests, then into the one pull request (#84).
Each step still runs its own unit tests as it goes.

| # | Work | Status |
|---|---|---|
| 1 | Perception: the things tracker's fixes (ghost pieces off parked cars, a car's box turned 90°, naming); then the Rust detector on the Orin (2a above) | 🔧 17 Dec: the Rust detector and streams are the car's, built and untested on the Orin; waits for the Jetson ONNX Runtime build |
| 2 | `aav_legacy_py` into `aav_legacy` (2b above) | ✅ 17 Dec |
| 3 | [RavenBody](docs/designs/2026-12-15_raven-body.md), with the [physics and sensor parts](docs/designs/2026-12-06_physics-and-sensor-parts.md) steps left | 🟡 17 Dec: steps 0-9 built on `next-07` ([what](docs/designs/2026-12-15_raven-body.md#built-17-dec)): gravity 9.81, the `Vehicle` enum, the lidar, radar, wheels and cameras as slots, `body:` and `physics:`, [join the world](docs/join-the-world.md), a URDF robot (`pixi run robot`), a drone (`pixi run drone`). Rapier removed 18 Dec (tag `save/rapier-2026-12-18`); the body on springs built (5b). Left: walls as colliders, people, pushed cones; a robot's sensor nodes and TF; PQ6 (a partner team) |
| 4 | [The lane layer](docs/designs/2026-12-15_lane-layer-plan.md): steps 1-8b and 10 (9 and 11 once its scores win) | ✅ 18 Dec: steps 1-8b and 10; gate 1 passed ([Trials](docs/trials.md#the-lane-layer-gate-1-18-dec)). Left: gate 2 (0.8 row 4: run 19 Dec, not passed), then steps 9 and 11 |
| 5 | [The map joiner](docs/designs/2026-12-15_map-joiner.md): steps 3-7 (8 needs real drives; 9, kerbs, later) | ✅ 18 Dec: `voxels/`, the link and `map-current`, Approve in the map editor, the readers resolve the link, the Campus page's ✗ ◐ ⏳ ✓ and BAKE; tested on made-up tiles, not yet on real drives |
| 5b | Rapier out (Ben, 18 Dec: "do the work ourselves"), and the body on springs in its place: pitch, roll and heave as spring-dampers, a mast's swing, the sim's sensors on the moving body (`body_springs:=`), a fitting tool | ✅ 18 Dec: Rapier removed (tag `save/rapier-2026-12-18`, [lessons learned](docs/history/lessons-learned.md)); [the body on springs](docs/vehicle-model.md#the-body-on-springs) (`car-model` `springs.rs`, `body_springs:=true`, off by default; `tools/fit_springs.py`). Left: measure the springs (rung 4's hard stops); heave from a kerb |
| 5c | The level body (Ben, 18 Dec: "we need to counter too to get flat readings"): a design first (EGM), then: an attitude estimator in Rust (gyro and gravity, weighed by [the IMU's measured noise](docs/imu-noise.md), the springs as its prediction); a `body` frame between `base_link` and the sensors, so every sensor is levelled through tf; lidar deskew; (the Body tab moved to 0.8, 5d: its topics are published here); the IMU self-check while standing (offset, noise, the 10 Hz shake; a warning only); Betsi's Allan maths and `fit_springs` in one Rust crate, `car-fit` (her method and first tool credited) || ✅ 18 Dec: steps 1-6 and 8 ([design](docs/designs/2026-12-18_level-body.md)): `car-fit` (Betsi's Allan maths, the springs fit), `aav_level_body` (`level_body:=`, `deskew:=`, off by default), `voxel_map` levelled; s-course PASS on and off. The 45 % overshoot fixed (e19d3a472: the odometry's acceleration was 0.17 s late): a hard stop 1.20° against the true 1.26°. Left: 0.3° low for a few seconds after standing; deskew untested on a real bag; the fits need a drive (0.8) |
| 5d | [Places as the home](docs/designs/2026-12-18_places-home.md) (Ben, 18 Dec): the design only in 0.7; its build is 0.8 (below). The level body's Body tab (its step 7) moves into it | 🔧 18 Dec: drafted; PH1-PH3 decided by Ben |
| 6 | The tests: `pixi run rust-lint` (Clippy), `lint`, `test`, `profile`, `latency`, `nightly`, `perception`; the `aav_io_mux` domain tests that fail beside others (pass alone); the one OVER warning in an s-course run (the bridge's own speed loop) | ✅ 18 Dec: all green (2146 tests); the io_mux flake fixed; OVER fixed. Again after 5c (18 Dec): build, Clippy, lint clean; `pixi run test` 2154, only `aav_ntrip`'s flaky RTCM test failing (4 of 6 alone); nightly all pass; perception all found, kept 100 %; latency: the car turns at 1.15 s (was 1.36) |
| 7 | The car kit again (0.6's last item): the Rust detector and a Jetson ONNX Runtime in it; `maps/osm` | ✅ 18 Dec: built and checked (2.2 GB, the models in, checksums OK); the Jetson ONNX Runtime still to build on the Orin after the reflash (0.8, 6) |
| 8 | Into #84; its description says what 0.7 adds | ✅ 18 Dec: next-07 is #84's branch; its title and description say what 0.7 adds |

### Designs to build

| Design | What | Status |
|---|---|---|
| [RavenBody](docs/designs/2026-12-15_raven-body.md) | the virtual vehicle's body kit, in this order: the physics plug-in wrapping today's car model; sensors as parts; vehicle files; a first drone last | 🟡 steps 0-9 built 17 Dec; Rapier removed 18 Dec; the body on springs built (5b) |
| [The map joiner](docs/designs/2026-12-15_map-joiner.md) | drives baked into the campus tiles | 🟡 steps 1-7 built 17-18 Dec ([how](docs/map-tiles.md#joining-a-driven-area-tile-join)); 8 (real drives) and 9 (kerbs) left |
| [The lane layer](docs/designs/2026-12-15_lane-layer-plan.md) | the lane layer in RavenTiles | steps 1-8b and 10 built 18 Dec; gate 2 not passed 19 Dec, nor again with lots left to the lattice (the turns); 9 and 11 wait |

### Profiling (down the road)

Goal (Ben): find the parts that are overdoing it, for a quality release.

| # | What | Status |
|---|---|---|
| P1 | `pixi run profile`: drive a fixed route in the sim, sample every node's CPU % and memory each second, write one table (the top 3 heaviest programs) | ✅ 17 Dec: `pixi run profile`. The s-course: the simulator 45 % of a core, nav_group 11 %, aav_web 7 %; all 42 programs 132 %, 2.2 GB |
| P2 | Latency chain: one lidar sweep's stamp through cubes → costmap → plan → command; where the delay builds up | ✅ 17 Dec: `pixi run latency`: a post 8 m ahead of the rolling car; lidar, cubes, costmap, plan, steering, the car, in sim time; 17 Dec, global costmap 4 Hz: plan 1.25 → 0.50, the car turning 2.29 → 1.41 s |
| P3 | Flame graphs of the heaviest Rust programs: samply (Mac and Linux), perf on the Orin, Apple Instruments on a Mac | 🟡 17 Dec: `pixi run benchmark --flame` on the Mac (samply, the five hot paths); a running node: `perf record -g -p PID` on Linux and the Orin, still to try (macOS won't let samply attach) |
| P4 | criterion benchmarks on the no-ROS cores (voxel-map-core, ndt-core, the MPC), so a slowdown shows the day it lands | ✅ 17 Dec: `pixi run benchmark` (all five; new: a voxel-map cloud 1.5 ms, an MPC tick 0.4 ms, 1.9 ms with a post beside it) |
| P5 | ros2_tracing (LTTng, Linux and the Orin only): every callback's and message's real timing | ⬜ |
| P6 | The Orin: tegrastats and jtop for CPU, GPU, memory and power during a drive; Nsight Systems for the detector on the GPU (TensorRT) | ⬜ |
| P7 | Perception quality: in the sim, precision and recall per kind of object against the truth; on the real car, a few hundred hand-labelled recorded frames | 🟡 17 Dec, the sim half: `pixi run perception`. First run: 2 of 2 cars, people and cones found, kept 99-100 %, 0.1-0.6 m off; cars named 51 % (one as a truck, the other from behind never); 3 made up (bits split off the parked cars, coasting 3 s). The car's half (labelled frames) later |
| P8 | The car's own performance: step tests on stands (steering delay and rate, braking), then tracking error and stopping distance on the Lot | ⬜ |
