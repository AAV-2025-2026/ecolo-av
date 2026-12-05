# One stack for every car, real or virtual (the digital twin)

* **Author:** Ben Woodhead
* **Status:** Proposed (revised after the [review](2026-12-03_digital-twin_review.md))
* **Date:** 2026-12-03
* **Brief:** [2026-12-03_digital-twin_brief.md](2026-12-03_digital-twin_brief.md) (decisions D1-D6)

---

## Overview

Every car, real or virtual, runs the same stack in **its own ROS domain**. A car is a **brain**
(ego) plus **parts**. A part is one or more ROS nodes that fill one **slot**:

| Slot kind | Examples of parts |
|---|---|
| sensor | `gps: real`, `gps: world` (position from the world sim), `gps: off` |
| algorithm | `follower: mppi_lag`, `follower: mpc_lag_rs` |

A **virtual car** can swap a part while it drives. The **real car** changes parts by restarting
with another car file. The safety locks are never parts.

A **world sim** on the laptop holds the campus model. It joins every car's domain, draws every
car in its own colour, and places each virtual car in the other virtual cars' worlds. It only
**watches** the real car. Its screens stay dark until you attach them to one car.

```text
          laptop: world sim (the campus model, every car)
         /  (watch only)  |                 \
   domain 42          domain 61           domain 62
   the real car       virtual car 1       virtual car 2
   (Orin)             (MPPI)              (the MPC)
```

---

## Glossary

| Word | Means | Not to be confused with |
|---|---|---|
| **car** | one stack in one ROS domain: the real car or a virtual car | |
| **virtual car** | a car on the laptop, fed by its own Ravensim | ego's old nickname "the virtual car" (`ros/README.md`): retired in step 1 |
| **brain** | ego (`aav_ego_rs`) | |
| **part** | the nodes that fill a slot (a sensor driver, a fake sensor, an algorithm) | `PARTS` in `car.launch.py` (the nodes on one computer) |
| **slot** | one job with one part at a time: `gps`, `imu`, `lidar`, `follower`... | |
| **car file** | `config/cars/<name>.yaml`: a car's name, colour, slots and parts | `stack:=` (`stacks.yaml`) and `setup:=` (`setups.py`), which it feeds |
| **campus model** | the shared world: Ravensim's campus world, map chunks, NDT map, lanes | |
| **world sim** | `aav_world`, the laptop program that shows every car | Ravensim (`aav_simulator`), one virtual car's physics |
| **stands model** | `stands_twin`: a pose on the campus moved by the real car's wheels while it's on stands | `stands:=true` (turns the geofence off) |
| **source kind** | where a sensor's data comes from: `REAL`, `SIM`, `BENCH`, `REPLAY`, new `STANDS` | |
| **safety locks** | the sensor mux, output mux, watchdog, e-stop and spine: never parts | |
| **the interlock** | the hardware's "the car is on stands" signal, on `/safety/stands` | |

Acronyms: EKF (the position filter), NDT (matching the lidar to a map), MPPI and MPC (the two
followers), CUJ (a user journey).

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| Ravensim is one program: the world, one car, its sensors and three screens | Two algorithms can't drive side by side; the real car can't appear in the sim |
| A car's parts are launch switches (`tracker:=`, `*_impl:=`) | Nobody sees on screen what a car is running, or what's fake |
| The real car and the sim are separate worlds | You can't watch the real car on the campus model, or test its brain on stands with fake position |
| Algorithms are compared one after another (the league) | No head-to-head on the same road at the same time |

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **The real car in the world sim** | The world sim shows the real car within 0.5 m of its EKF pose, under 200 ms late |
| G2 | **Virtual cars side by side** | Two virtual cars (MPPI, the MPC) drive the University route at once; each brakes for the other |
| G3 | **Swap a virtual car's part while it drives** | Swap its GPS to `world` mid-drive: it stops (the watchdog's LOST hold) for a few seconds, goes on by itself, and the swap is logged |
| G4 | **Every screen says what's real** | Each car's name, domain, colour and each slot's part and source kind on the web page, the HUD and the world sim |
| G5 | **The real car on stands, mixed** | On stands: real camera, lidar (within 4 m), motors; `STANDS` position, IMU, GPS; a person walks in front within 4 m and it brakes |
| G6 | **Nothing gets less safe** | The real car moves on `REAL` data, or on `STANDS` data only while the interlock says "on stands". No safety lock gets a new grace. Nothing is written into domain 42 |
| G7 | **The three views in a browser**, served by the Orin | The Views tab live within 10 s of opening, at most 300 ms behind ROS; `aav_web` under 5 % of one Orin core with one browser; the Orin draws nothing |

## Non-Goals

* **Live swaps on the real car** (D3, revised 3 Dec): it restarts with another car file.
* **Writing into the real car's domain** (D4, revised 3 Dec): the world sim only watches it.
* **The campus model learning as you drive.**
* **More than 4 cars at once.**
* **Namespaces**: domains keep cars apart; topic names stay.
* **Changing an algorithm's maths.**

## Open Questions

| # | Question | Status |
|---|---|---|
| DQ1 | Proof the car is on stands: a stand switch, a firmware speed cap, or both | **Open: the hardware lead's call.** The topic is fixed now (`/safety/stands`); only its publisher waits |
| DQ2 | The words | Answered: the Glossary |
| DQ3 | Does the world sim replace Ravensim? | Answered: no; Ravensim is one virtual car's physics |
| DQ4 | Where do virtual cars run? | Answered: all on the laptop |
| DQ5 | Can one process watch domain 42 over WiFi and 61-80 on the laptop only? | **Answered (measured 3 Dec, step 4): yes, no link process.** rcl reads `ROS_AUTOMATIC_DISCOVERY_RANGE` as each context starts, and Cyclone DDS makes one DDS domain per id with that range. In one process: domain 61 LOCALHOST (`AllowMulticast false`, `Peer localhost`, no multicast ports), 62 SUBNET (multicast on, ports 22900-22901), from Cyclone's own log and `lsof`. Also found: a **best-effort** reader never gets a latched message kept from before it joined, so `car_announcer` repeats `/system/car` and `/system/parts` every 2 s. SUBNET traffic between two processes could not be shown on this Mac's WiFi (multicast blocked, two plain `ros2` processes too); not checked on the real car (`ros/hud/aav_world/README.md`) |
| DQ6 | Casting the campus on the Orin (step 7) breaks "the Orin runs no simulator" | **Answered (Ben, 3 Dec): yes, the Orin may run a simulation: "it needs to know what's around it".** It still draws nothing |

## Critical User Journeys (CUJs)

### CUJ 1: Watch the real car on the campus model

* **Given:** the real car on domain 42, driving; the laptop on the car's network.
* **When:** `pixi run world`, then pick "the real car".
* **Then:** it's drawn on the campus model in its colour; the follow camera tracks it; its lidar,
  camera and position screens light up. The world sim publishes nothing into domain 42.

### CUJ 2: Two algorithms, head to head

* **Given:** the world sim; the University route.
* **When:** `pixi run virtualcars mppi_lag mpc_lag_rs`, then the same goal to both.
* **Then:** both drive; each one's lidar and cameras see the other car's body; each brakes for
  the other; the league scores each from its own domain.

### CUJ 3: Swap a virtual car's part

* **Given:** a virtual car driving, `gps: real`.
* **When:** on its web page, Parts tab, swap `gps` to `world`.
* **Then:** the old part stops; the sensor watchdog sees a silent GPS and holds the car (LOST, which clears by itself);
  the new part starts, announces and sends; the hold clears by itself; the car goes on. The Parts tab shows
  `gps: world (SIM)`; the swap is logged. The same tab on the real car shows the parts but has no
  swap buttons.

### CUJ 4: The real car on stands, thinking it's on the campus

* **Given:** the car on stands; the interlock says "on stands"; `pixi run car-test --stands-twin`.
* **When:** it drives a route on the campus model.
* **Then:** the wheels spin and steer; a person walking in front **within 4 m** is seen by the
  real lidar and the car brakes; lift it off the stands and the gate stops it, latched.

---

## Technical Plan (Architecture)

### 1. The pieces

| Piece | Runs on | What it is | New or reused |
|---|---|---|---|
| A car | the Orin or the laptop | today's stack, its own `ROS_DOMAIN_ID`, a car file | reused: `car.launch.py`, `sim.launch.py` |
| A virtual car's physics | the laptop | one Ravensim (`simulator` + cameras) per virtual car, on the shared campus world | reused, one per car |
| The car announcer | each car | publishes `/system/car` | **new** (`aav_parts`, step 1) |
| The parts keeper | each virtual car | swaps a slot's part on request; says what runs | **new** (`aav_parts`, step 3) |
| The world sim | the laptop | watches every domain; draws every car; places virtual cars in each other's Ravensim | **new** (`aav_world`, Bevy, from `aav_dev_window`'s scene in `src/main.rs` and `src/panels.rs`, moved into a library first) |
| The stands model | the Orin | `stands_twin` and `lidar_merge` | **new** (`aav_stands`, step 7) |

### 2. Domains

| Domain | Who | Why |
|---|---|---|
| **42** | the real car | unchanged: runbooks, `doctor`, car-screens use it |
| **61-80** | virtual cars | inside "0-101 is safe on Linux" (`docs/platforms.md`), away from 42 |
| **150-230** | tests | unchanged (`free_domain`); Fast DDS breaks above 232 |

* A real car may only use 42; a virtual car only 61-80. Everything else is refused.
* **Discovery:** virtual cars run `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (through
  `tools/ros.sh --local`). The world sim reaches 42 over the network (DQ5).
* **Time:** whenever more than one car runs, every virtual car runs at real time with camera
  lockstep off (`camera_lockstep:=false`, `real_time_factor` 1). One car alone keeps today's clock.

### 3. Who's who: `/system/car`

Each car publishes `aav_interfaces/msg/CarInfo` on `/system/car`, transient-local, depth 1:

```text
string name          # 'orin', 'mppi-1'
string colour        # '#e6194b', fixed per name in the car file
uint8  kind          # REAL_CAR=0, VIRTUAL_CAR=1
uint8  domain
string car_file      # the file it started from
```

Before starting, the launch listens on the domain for 1.5 s (`domains.py` `in_use()`, as
`free_domain` does). A car already there: refuse, "domain 61 already has car 'mppi-1'". Two cars
starting at the same moment can both pass; the second `/system/car` heard makes both log an
error and the world sim marks the domain red.

### 4. The car file

`ros/bringup/aav_description/config/cars/real.yaml`, `virtual.yaml`:

```yaml
name: mppi-1
colour: '#3cb44b'
kind: virtual                 # real | virtual
slots:
  follower:
    part: mppi_lag            # the default
    allowed: [mppi_lag, mpc_lag_rs]
    switch: tracker           # the launch switch it sets
    launch: aav_navigation/part_follower.launch.py
    topics: [/drivers/nav/follower/cmd_vel]
    ready_topic: /drivers/nav/follower/cmd_vel
  gps:
    part: real                # virtual: real = sim_gps with noise; world = no noise
    allowed: [real, world, off]
    switch: gps_part
    launch: aav_sim_models/part_gps.launch.py
    topics: [/sensors/gps/fix]
    ready_topic: /sensors/gps/fix
  localization:
    part: auto                # NDT where a map exists (3 Dec default)
    allowed: [auto, gps_ekf]
    switch: ndt_ekf           # auto | false
    launch: aav_localization/part_localization.launch.py
    topics: [/localization/odom/global]
    ready_topic: /localization/odom/global
# the real car's file (real.yaml) adds the stands slots:
#  imu:   {part: real, allowed: [real, stands], stands: true, topics: [/sensors/imu/data_raw]}
#  gps:   {part: real, allowed: [real, stands], stands: true, topics: [/sensors/gps/fix]}
#  lidar: {part: real, allowed: [real, stands], stands: true, topics: [/sensors/lidar/points]}
```

* **Which wins**, highest first: a switch typed by hand > the car file > `setup:=` > `stack:=`.
  The machine files (`config/machines/*.yaml`) are a separate axis: they say which computer runs
  a node, and the car file never changes that.
* `stands: true` marks a slot that may carry `STANDS` data (§7); `car.launch.py` passes the
  marked slots' topics to the output mux as its `stands_topics` parameter.
* Each part has a small launch file (`launch:`) that starts that slot's nodes alone, with its
  switch. Today's big launches include these files, so nothing runs twice.
* A slot may not name a safety lock (`sensor_mux`, `output_mux`, `watchdog`, `estop`,
  `spine_bridge`): the file is refused.

### 5. Swaps (virtual cars only)

```text
  web page: "swap gps -> world"
        |  /system/swap_part (SwapPart.srv)
        v
   parts_keeper --stops/starts--> the slot's part (one `ros2 launch` process group)
        |
        +--> /system/parts  (Parts.msg, transient-local: each slot, part, source kind, state, last swap)
```

1. The keeper checks: the car file says `kind: virtual`; the part is in `allowed`. Else it refuses,
   with the reason.
2. It publishes the slot as `SWAPPING`.
3. It stops the old part's process group: SIGINT, 3 s, SIGTERM, 2 s, SIGKILL.
4. It waits until the old part's nodes leave the ROS graph (no second publisher ever), at most
   5 s; still there: `FAILED`, "the old gps part didn't leave".
5. It starts the new part (`ros2 launch <its launch:>` with its switch) as its own process group.
6. **The pause:** the sensor gate skips a topic with no publisher, so it stays open; the
   **sensor watchdog** sees the slot's topic go silent past its `max_age` and its LOST lock (it clears by itself) holds
   the car (through twist_mux), as for any silent sensor today.
7. When the new part's **announcement** (`/system/source`) and its first message on
   `ready_topic` have both arrived, the slot is `LIVE`; the watchdog's lock clears by itself.
8. Not both in 10 s: the slot is `FAILED` and stays empty; the car stays held; the page says
   "gps: failed (no message in 10 s)" and a person picks a part.

* **A position jump:** `gps: real` and `gps: world` read the same truth (`/vehicle/sim/truth`), so
  they differ by the noise only (`sim_gps`'s `gps_stddev`, 0.5 m). The watchdog's JUMP limit stays
  above that; a test swaps `real` → `world` and checks no JUMP.

* With `keeper:=false` (the default) a car starts as today. With `keeper:=true`,
  `sim.launch.py` leaves the swappable slots out and the keeper starts their defaults from the
  car file, so it owns every slot's process group from the start.
* **No safety lock changes**: no grace, no new input.
* The **real car** runs no keeper. `/system/parts` comes from the car announcer when
  `keeper:=false`, and from the keeper when it runs: one publisher, never two.

Messages:

```text
PartSlot.msg:  string slot, string part, uint8 source_kind,
               uint8 state (LIVE=0, SWAPPING=1, FAILED=2), string why,
               string swapped_by, builtin_interfaces/Time swapped_at
Parts.msg:     PartSlot[] slots
SwapPart.srv:  string slot, string part, string who  ---  bool accepted, string why
```

### 6. The world sim

```text
  aav_world (laptop)
    one rclrs context per domain (InitOptions::with_domain_id): 42 and 61-80
    discovers cars by /system/car on each
    reads:   /system/car, /system/parts, /localization/odom/global, /ego/actuator_cmd
             and, for the attached car only: /sensors/lidar/points, a camera, /perception/voxels/cubes
    writes:  virtual cars only: the other virtual cars' bodies, through each one's Ravensim
             (spawn_entity once, then set_entity_state at 10 Hz)
    domain 42: no publishers of ours; rosout and parameter services off; every subscription
               best-effort (a slow WiFi reader never holds back the car's publishers); a test
               counts the context's publishers
```

* **Pose:** the last two poses, extrapolated to now; under 0.5 m off at 200 ms.
* **Screens:** the 3D world, the lidar view (voxels: still grey, moving orange) and the map are
  Bevy plug-ins; dark until attached; then that car's data and a follow camera.
* **If DQ5 had failed** (it didn't: one process holds both ranges): `aav_world_link`, one small Rust process per domain, each with its own
  discovery range, sending poses to the world sim over a local socket.

### 7. Sources and the gate

* Every part announces its topics on `/system/source`, as today. Fake parts announce `SIM`.
* A new source kind **`STANDS = 4`**, and a new target **`target:=stands`**.
* **The gate's change:** today each target expects one kind (`TARGETS`, `Gate.expected`,
  `foreign()`, `choose()`). Each target becomes a **set of accepted kinds**: `car` → {REAL},
  `sim` → {SIM}, `stands` → {REAL, STANDS}. And a **per-topic rule** for stands: `STANDS` only on
  the topics in the output mux's `stands_topics` parameter (from the car file's `stands: true`
  slots). Unannounced drivers count as REAL, as today, so they pass on stands.
* `target:=stands` sends to the car's backend: `command_topic('stands')` is
  `/control/car/actuator_cmd`, the topic `spine_bridge` reads.
* **The interlock** `/safety/stands` (`std_msgs/Bool`) is a **heartbeat**, 10 Hz, from **one named
  node** (the hardware's, after DQ1). Valid only under 0.3 s old and from that node. Before it is
  first heard: WAIT. A `false`, a silence, or a second publisher: STOP, latched, "STANDS data while
  off the stands".
* `target:=car` is unchanged: `REAL` only.

### 8. The stands model (step 7)

```text
  /vehicle/odom (rear wheels) + /ego/actuator_cmd (steering)
            |
            v
  stands_twin (Orin): car-model -> a pose on the campus (wall time)
            |-> /vehicle/sim/imu, /vehicle/sim/navsat, /vehicle/sim/truth  (announced STANDS)
            |-> far cast: the campus from that pose, at each real scan's stamp (sim-core lidar.rs)
            v
  real lidar driver -> /sensors/lidar/points_raw
  lidar_merge: real points under 4 m, less the cut boxes (the garage walls)
               + far points from 4 m
            -> /sensors/lidar/points  (announced STANDS)
  real IMU and GPS drivers: not started; sim_imu and sim_gps on the Orin turn
            /vehicle/sim/imu, /vehicle/sim/navsat into /sensors/imu/data_raw, /sensors/gps/fix
```

* Everything runs on the Orin (DQ6: Ben's OK, 3 Dec); the laptop only watches.
* Far points missing or over 50 ms from the real scan: near points only, and a WARN.
* `/system/lidar_merge`: cut distance, near and far counts, the age gap.
* **Near and far:** the 4 m radius decides which points are real. Inside it, the **cut boxes**
  (`config/stands.yaml`, `cut_boxes`, in `lidar_link`, metres; the garage walls) remove real points.
  Both are parameters.
* The campus world (built by `pixi run campus`, not in git) is copied to the Orin by
  `pixi run campus --to-orin`.
* NDT and lidar odometry are off with `stands_twin:=true`.

### 9. What each screen shows (G4)

| Where | Shows |
|---|---|
| world sim | each car in its colour, name and domain over it; a red outline on any car with a `SIM` or `STANDS` part |
| a car's web page | a **Parts** tab: each slot, its part, source kind, state, last swap; swap buttons on virtual cars only |
| the HUD | the car's name and domain; a `STANDS` banner |

### 10. The views in a browser (step 8, Ben, 3 Dec)

```text
  Orin: aav_web --views (axum, today's page server)
     reads ROS (domain 42)  ──> GET /ws/views  (one WebSocket, read only, Origin checked)
     serves files           ──> GET /views/          the built wasm app (gzip, cached)
                                GET /views/assets/   map chunks, lanes, the campus model
                    │
  laptop browser: the Views tab = an iframe of /views/
     one Bevy app (wasm32, WebGL2, one thread): one canvas #views, three viewports (the spike)
```

* **ROS stays on the Orin.** The browser has no DDS; `aav_web` is the only reader. Today the page
  polls `/api/snapshot` 5 times a second; `/ws/views` is new and only for the views.
* **Messages on `/ws/views`** (a new client first gets the latest of each):

| Frame | Contents | Rate |
|---|---|---|
| text `{"t":"pose","x","y","yaw","v","stamp"}` | the car in `map` (metres, radians, m/s) | 10 Hz |
| text `{"t":"plan","xy":[[x,y],...]}` | `/plan` in `map`, every 0.5 m | on change |
| text `{"t":"things","list":[{"id","kind","x","y","l","w","yaw"}]}` | `/world/things`, moved into `map` | 10 Hz |
| binary `[u8 kind=1][u32 n][n × (f32 x, f32 y, f32 z, u8 band)]` | `/perception/voxels/cubes`, moved into `map`; band 0 still, 1 moving | 5 Hz (the latest every 200 ms; the rest dropped), at most 3,000 cubes, nearest first |

* **Files, not ROS, for the big things:** `aav_web --views-assets DIR` serves the map chunks
  (`chunks/*.pgm`), the lanes (`campus.osm`) and the campus model's meshes (the `.obj` files Ravensim
  loads). The app fetches them over HTTP once.
* **Built on a laptop, never on the car** (Bevy isn't compiled on the Orin): `pixi run web-views`
  builds `ros/hud/aav_web_views/dist/`; `pixi run web-views --to-orin` copies it to the Orin's
  `~/aav/web-views/`. Not in git (generated).
* ~~**WebGL2**, not WebGPU: Safari's WebGPU is newer and less tested with Bevy.~~ **WebGPU first,
  WebGL2 the fallback** (Ben, 5 Dec; built 5 Dec): two builds of one app, the page's loader picks
  ([screens in the browser](2026-12-05_screens-in-the-browser.md), section 1, step 1).
* **One thread:** in its `web` feature, `world-view` reads no files and uses no `rayon`; no
  `SharedArrayBuffer`, so no special page headers.
* ~~One app, three canvases~~ **One app, one canvas `#views`, three cameras on three viewports**
  (the spike's answer, below).

**The spike (3 Dec):** one Bevy 0.20.1 app, a spinning cube, built for `wasm32-unknown-unknown`
(Rust 1.98, wasm-bindgen 0.2.130), served locally.

| Try | Safari 27.2 (macOS, Metal) | Chrome 158 (headless shell, ANGLE on Metal) |
|---|---|---|
| one window on canvas `#a` | draws | draws |
| a second `Window` entity on canvas `#b`, its own camera | **panics** as the second window is made: `bevy_render` `view/window/mod.rs:503`, "Fallback system failed to choose present mode ... Options: []" | the same panic |
| the fallback: one canvas, two cameras on two viewports | draws both | draws both |

Why: wgpu's WebGL2 backend ties the adapter to the first canvas's GL context, so a second
canvas's surface offers no present modes. It is wgpu's, not a browser's. **Decided: the fallback**,
one canvas `#views` with three viewports (world, lidar, map); built so in step 8. Pictures:
`~/aav-tests/2026-12-twin-8/spike-*.png` (Ben's MacBook, not in git). Safari draws only while its
window is in front (a background window gets no animation frames).
* Read only, like the page today; the views send nothing back.

---

## Alternatives Considered

| Option | Main cost | Why not |
|---|---|---|
| A. Launch switches only, no keeper | a virtual car restarts to change a part | G3 needs a keeper; the car file still starts from today's switches |
| B. Namespaces, not domains | every topic, frame, launch and test changes | domains keep the stack untouched |
| C. `domain_bridge` relays, the sim never joins | C++, can't announce, writes needed anyway | joining is simpler; a Rust relay is a Future Improvement |
| D. A grace in the gate for swaps | a safety lock gets a new input | pause and resume costs about 2 s and changes no lock (Ben, 3 Dec) |
| E. Crop the real lidar and use ghosts on stands | the car sees no campus | Ben chose the merge (D5) |
| F. One Ravensim with N cars | a rewrite of Ravensim | one Ravensim per virtual car reuses everything |
| G. Live swaps on the real car | hardware e-stop source, typed confirmation, swap races | restart with a car file this round (Ben, 3 Dec) |
| I. Lichtblick in the browser for the views | none to build | it can't show our campus model, our colours, or every car at once; it stays the stock yardstick |
| H. `/world/others` into domain 42 | phantom braking on a stale pose; writes into the real car | no goal needs it yet (Ben, 3 Dec) |

---

## Risks & Mitigations

| Risk | What goes wrong | Mitigation | Step |
|---|---|---|---|
| The interlock isn't ready (DQ1) | Step 7 can't run on the car | Steps 1-6 don't need it; the topic is fixed now | 6, 7 |
| A world sim bug writes into 42 | The real car gets a stray message | Domain 42's context creates no publishers; a test | 4 |
| Discovery leaks (DQ5) | A teammate's virtual car joins mine | Virtual cars LOCALHOST; measure; the link-process fallback | 4 |
| The laptop runs out of CPU | Cars miss ticks; scores lie | Measure one car first; `--no-cameras`; at most 4 cars | 5 |
| A swap never finishes | A virtual car stands in WAIT | `FAILED` after 10 s, shown on the page | 3 |
| The lidar merge's two clocks drift | Old far points beside new near points | Far cast at each real scan's stamp; over 50 ms: near only | 7 |
| A person beyond 4 m on stands | Not seen (cast points there) | CUJ 4 says within 4 m; the cut is a parameter | 7 |
| Several Bevy windows on one web page don't work | Step 8 stalls | A spike first; fallback one canvas, three viewports | 8 |
| The wasm app is large (Bevy) | A slow first load over the car's WiFi | `wasm-opt`, only the features used; under 10 MB gzipped; `Cache-Control` so it loads once | 8 |
| WiFi too slow for the attached car's lidar | The world sim's lidar view lags | Only the attached car's lidar crosses; voxels instead of points if slow | 4 |

## Non-Functional Requirements

| Concern | Requirement |
|---|---|
| Safety: the real car | Moves on `REAL` data, or `STANDS` with the interlock; no grace added to any lock |
| Safety: domain 42 | Nothing written into it |
| Security | Swap buttons exist only on virtual cars' pages, behind `--parts`; every swap logged with who |
| Performance: the Orin's page | `aav_web --views` under 5 % of one core with one browser |
| Performance | Each virtual car measured before step 5 (estimated 1.5 cores with cameras). **Measured 3 Dec**, one virtual car standing on the campus (`setup:=car`, 60 s, M4 Max, 16 cores): **6.3 cores, 4.0 GB with cameras**; **4.0 cores, 2.6 GB with `--no-cameras`**. Two cars with cameras and the world sim were too much (MPPI's first plan timed out in CUJ 2). **Cut 4 Dec**: every node on sim time woke for each `/clock`, 1000 a second (each Python node about 0.17 core standing, Ravensim 0.7); virtual cars now run `clock_hz:=200` (timers step in 5 ms; the single car and the real car unchanged). One car standing, 30 s, per process from `ps`: **with `--no-cameras` 3.8 to 1.5 cores, 2.3 GB** (Ravensim 0.71 to 0.32, `sim_adapter` 0.28 to 0.12, `sim_lidar_relay` 0.21 to 0.10, each other Python node 0.15-0.18 to 0.04-0.06, each Rust node 0.05 to 0.02); **with cameras 6.3 to 2.8 cores, 3.5 GB** (`sim_cameras` 1.07 and 960 MB, the rest as without). Driving in CUJ 2: 3.4 and 3.7 cores a car, the world sim 1.2 cores and 0.3 GB (over its 1-core target): about 8.3 of 16 cores, so **two cars with cameras and the world sim run** (CUJ 2, 4 Dec). Still seen under that load: a TF or costmap a moment too old (1.6 s, 0.84 s) now and then, which ends a goal (the navigator, as Nav2, does not retry a TF or follower time-out); the stands merge under 10 ms a scan on the Orin |
| Network | Only the attached car's lidar and camera cross WiFi; the rest is poses at 10 Hz |
| Rollout | Each step merges alone, with a `save/` tag; no car file = exactly today |

## Future Improvements

* **Live swaps on the real car** (Alternative G), with a hardware e-stop state and typed
  confirmation.
* **The real car seeing virtual cars** (`/world/others` into 42, Alternative H), with a staleness
  limit and a switch on the car.
* **Relays between domains** (the real lidar into a virtual car): a Rust relay that announces a
  `via_domain`; learning from `domain_bridge` (Apache-2.0; credit in `docs/acknowledgements.md`).
* **The campus model learning as you drive.**

---

## Detailed Implementation Plan

### Shorthand

| Short | Path |
|---|---|
| `desc/` | `ros/bringup/aav_description/` |
| `bringup/` | `ros/bringup/aav_bringup/` |
| `mux/` | `ros/io_mux/aav_io_mux/aav_io_mux/` |
| `mux_rs/` | `ros/io_mux/aav_io_mux_rs/` |
| `msgs/` | `ros/ecolo_msgs/aav_interfaces/` |
| `hud/` | `ros/hud/aav_hud/crates/` |
| `sim/` | `ros/sim/` |

### Every step also

* A `save/` tag before it; it merges alone; its switch (named in its heading) defaults to today.
* A new package: `README.md`, `CLAUDE.md`, `package.xml`, `CMakeLists.txt` (tests listed),
  `Cargo.lock`; its crates in `tools/test.sh` (`cargo test --locked`) and `rust_style`;
  `exec_depend` in `bringup/package.xml`.
* A new launch test: listed in `bringup/CMakeLists.txt` (`tools/tests/test_colcon_runs_the_tests.py`
  checks).
* A contract change: `docs/interfaces.yaml` first, then `tools/gen_interfaces_md.py > docs/interfaces.md`.
* A new message: `msgs/CMakeLists.txt`, `msgs/README.md` (the table), `ros/ecolo_msgs/README.md`
  (the counts).
* `docs/features.md` row; `docs/codemap.md` regenerated (`tools/codemap.py`); a new pixi task gets a
  README "Every command" row.

### Step 1: who's who (switch `car_file:=`, default empty = today)

| File | Change |
|---|---|
| `docs/glossary.md` (exists: add the rows); `ros/README.md` | the Glossary; ego's "virtual car" nickname retired |
| `docs/platforms.md` | the domain table (42, 61-80, 150-230) |
| `msgs/msg/CarInfo.msg` (new) | §3's fields |
| `desc/aav_description/cars.py` (new, no ROS) | the domain rule per kind; the refusal text |
| `mux/domains.py` | `car_on(domain)`: `in_use()` plus the name from `/system/car` |
| `ros/bringup/aav_parts/` (new Rust package): `crates/parts-core/src/{lib,car}.rs`, `crates/parts-node/src/bin/car_announcer.rs` | announces `/system/car`; with `keeper:=false`, a read-only `/system/parts` from the car file |
| `bringup/launch/car.launch.py`, `sim.launch.py` | `car_file:=`: check the domain, start `car_announcer` |
| `docs/interfaces.yaml` | `/system/car`, `/system/parts` |

**Tests:**
* `desc/test/test_cars.py`: a real car only on 42; a virtual car only on 61-80; others refused, with the text.
* `ros/io_mux/aav_io_mux/test/test_domains.py`: `car_on` finds a car announced on a free domain.
* `cargo test -p parts-core`: CarInfo from a car file.
* `bringup/test/test_car_launch.py`, `test_sim_launch.py`: no `car_file`, no announcer.

**Check:** `tools/test.sh`, `pixi run test`.

### Step 2: the car file (switch `car_file:=`)

| File | Change |
|---|---|
| `desc/config/cars/real.yaml`, `virtual.yaml` (new) | §4's layout, every slot mapped to its switch |
| `desc/aav_description/car_file.py` (new, no ROS) | read and check a car file; give launch arguments; the precedence; refuse a lock as a slot |
| `desc/aav_description/stacks.py` | takes the car file's arguments under typed ones (no defaults kept twice) |
| `bringup/launch/car.launch.py`, `sim.launch.py` | apply the car file's arguments; include the part launch files |
| `ros/drivers/aav_navigation/launch/part_follower.launch.py`, `ros/sim/aav_sim_models/launch/part_gps.launch.py`, `ros/localization/aav_localization/launch/part_localization.launch.py` (new) | one slot's nodes alone, moved out of today's launches (which include them) |

**Tests:**
* `desc/test/test_car_file.py`: the default files give exactly today's defaults; a part not in `allowed` refused; a lock as a slot refused; typed beats file beats setup beats stack.
* `bringup/test/test_car_file_launch.py` (new): the same nodes (package, executable, name) with and without the default car file, for `car.launch.py` (orin) and `sim.launch.py`.

**Check:** `pixi run test`.

### Step 3: swaps on virtual cars (switch `keeper:=false`; web page `--parts`)

| File | Change |
|---|---|
| `msgs/msg/PartSlot.msg`, `msgs/msg/Parts.msg`, `msgs/srv/SwapPart.srv` (new; the first `srv/`, added to `rosidl_generate_interfaces`) | §5's fields |
| `ros/bringup/aav_parts/crates/parts-core/src/{slots,swap}.rs` | the swap's states and order (§5 steps 1-7) |
| `ros/bringup/aav_parts/crates/parts-node/src/bin/parts_keeper.rs` | process groups; `/system/parts`; `/system/swap_part` |
| `bringup/launch/sim.launch.py` | `keeper:=` (with it, the swappable slots are left to the keeper); `gps_part:=real\|world\|off` (`world`: `sim_gps` with `gps_stddev:=0.0`, `gps_speed_stddev:=0.0`; not `gps:=`, which is localization's fusion switch) |
| `ros/hud/aav_hud/launch/web.launch.py` | a `parts` argument |
| `bringup/launch/sim.launch.py` | passes `web_port:=` (to `web.launch.py`'s `port`) and `web_parts:=` |
| `hud/web-app/src/parts.rs` (new, like `drive.rs`), `hud/web-app/src/main.rs`, `hud/web-app/web/index.html` | the Parts tab; buttons only with `--parts` on a virtual car |
| `ros/hud/aav_hud/README.md`, `docs/interfaces.yaml` | the tab, the service |

**Tests:**
* `cargo test -p parts-core`: refused on a real car; refused for a part not allowed; `FAILED` after 10 s with no first message or no announcement; `FAILED` if the old part doesn't leave in 5 s; never two publishers.
* `ros/bringup/aav_parts/test/test_parts_keeper.py` (launch test, a free domain): swap `gps` `real` → `world` in the sim; `/system/parts` goes `SWAPPING` → `LIVE`; the watchdog goes LOST → OK; no JUMP; a part whose announcement comes late is `FAILED`, never a latched STOP.
* `cargo test -p web-app parts`: no buttons without `--parts` or on a real car.

**Check:** `tools/test.sh`, `pixi run test`, then CUJ 3 in `pixi run virtualcar keeper:=true`.

### Step 4: the world sim (G1) (no switch: a new program, `pixi run world`)

| File | Change |
|---|---|
| `ros/hud/aav_dev_window/crates/world-view` (new library): the scene from `src/main.rs`, the panels from `src/panels.rs`, `chunks.rs`, `feed.rs` | shared by the developer window and the world sim |
| `ros/hud/aav_dev_window/src/main.rs` | uses `world-view` (no change on screen) |
| `ros/hud/aav_world/` (new, its own Cargo workspace, no `package.xml`, a `ros` feature like `aav_dev_window`): `crates/world-core/src/{cars,pose,guard}.rs`, `crates/world-app/src/main.rs` | the registry, extrapolation, "no publishers in 42"; the Bevy app |
| `pixi.toml` (`world`), `README.md`, `tools/test.sh` (`cargo test -p world-core -p world-view`), `rust_style` | the task and the checks (not on the `--local` list: it reaches 42) |

**First:** measure DQ5 (one process: 42 over WiFi, 61-80 local). If it leaks, add
`ros/hud/aav_world/crates/world-link` (§6).

**Tests:**
* `cargo test -p world-core`: the context for a `REAL_CAR` has no publishers (rosout and parameter services off) and only best-effort subscriptions; a pose extrapolated 200 ms stays under 0.5 m on a 3 m/s arc; a car found only by its `/system/car`.

**Check:** `pixi run test`; CUJ 1 on the real car. Not checked on the real car until then.

### Step 5: virtual cars side by side (G2) (switch: `pixi run virtualcars`)

| File | Change |
|---|---|
| `tools/virtual_cars.py` (new): `virtual_cars.py <follower> [<follower>...] [--world campus] [--no-cameras]` | one `sim.launch.py` per car on 61+ (`free_domain(61, 80)`), each its own car file, web port 8780+n, `camera_lockstep:=false`; through `tools/ros.sh --local` |
| `pixi.toml` (`virtualcars`), `README.md` | the task |
| `sim/aav_sim_models/models/car/model.sdf` (new) | another car's body |
| `sim/aav_simulator/crates/sim-core/src/node.rs`, `crates/sim-node/src/main.rs` | `set_entity_state` on a placed model: a pose with zero twist holds it there; the entities list re-sent only on spawn and delete, poses on a new `/vehicle/sim/entity_poses` (`geometry_msgs/PoseArray`, in the entities list's order) |
| `sim/aav_sim_cameras/src/ros.rs`, `src/main.rs` (today's `/vehicle/sim/entities` reader) | also reads `/vehicle/sim/entity_poses` |
| `sim/aav_sim_models/launch/ravensim.launch.py` | a `real_time_factor` argument |
| `ros/hud/aav_world/crates/world-core/src/others.rs` | spawn once, place at 10 Hz in every other virtual car |
| `docs/interfaces.yaml` | `set_entity_state`'s note; `/vehicle/sim/entity_poses` |

**First:** measure one virtual car on a MacBook (with and without cameras).

**Tests:**
* `tools/tests/test_virtual_cars.py`: domains 61-80 only; ports unique; `--local`.
* `cargo test -p sim-core`: a placed model with zero twist stays put; a delete removes it.
* `bringup/test/test_sim_launch.py`: `real_time_factor` and `camera_lockstep:=false` reach the simulator.

**Check:** `pixi run test`; CUJ 2 (MPPI and the MPC on University at once).

### Step 6: STANDS in the gate (switch `target:=stands`; the topic fixed now, its publisher after DQ1)

| File | Change |
|---|---|
| `msgs/msg/SensorSource.msg` (and its comment) | `STANDS = 4` |
| `mux/provenance.py`, `mux/muxes.py` (`OutputMuxLogic`) | `TARGETS` → a set of kinds per target; `Gate.expected`, `foreign()`, `choose()` take the set; `stands_topics`; the `/safety/stands` heartbeat (0.3 s, one named node) |
| `mux_rs/crates/io-mux-core/src/provenance.rs`, `muxes.rs`; `mux_rs/crates/io-mux-node/src/bin/output_mux.rs`, `sensor_mux.rs`; `mux_rs/gen_vectors.py` → `tests/vectors.json` | the same in Rust |
| `docs/interfaces.yaml` | `/safety/stands` (`std_msgs/Bool`, 10 Hz heartbeat) |
| `bringup/launch/car.launch.py` | `target:=stands`; `stands_topics` from the car file |

Every reader of source kinds shows `STANDS` and never treats it as `REAL`:

| File |
|---|
| `ros/drivers/aav_actuator_tests/aav_actuator_tests/safety.py` (the stands test's own gate) |
| `ros/drivers/aav_actuator_tests/aav_actuator_tests/car_test.py`, `car_test_node.py` |
| `hud/hud-core/src/theme.rs`, `origin.rs`; `hud/hud-app/src/ros.rs`, `ui.rs` |
| `hud/panel-core/src/rules.rs`, `gate.rs`, `controls.rs` |
| `hud/map-core/src/debug.rs`; `hud/map-app/src/ui.rs` |
| `ros/drivers/aav_drive_to_point_rs/crates/point-core/src/rules.rs`; `ros/drivers/aav_drive_to_point/aav_drive_to_point/rules.py` |
| `ros/sources/aav_camera_stream_rs/crates/stream-node/src/main.rs`; `ros/sources/aav_camera_stream/aav_camera_stream/camera_stream.py` |
| `hud/web-app/src/snapshot.rs`, `drive.rs` |
| `bringup/launch/replay.launch.py`; `tools/jacks.py`; `tools/rung_things.py` |

**Tests:**
* `ros/io_mux/aav_io_mux/test/test_provenance.py`: `target:=stands` before the heartbeat WAITs; with it opens; the heartbeat silent 0.3 s, `false`, or from a second node latches; a `SIM` entry latches; `STANDS` on a topic not in `stands_topics` latches; an unannounced driver passes; `target:=car` and `sim` unchanged.
* `mux_rs` `cargo test -p io-mux-core --test vectors`: the vectors match.
* `ros/drivers/aav_actuator_tests/test/test_safety.py`: `STANDS` handled.
* `tools/tests/test_source_kinds.py` (new): every file matching `REPLAY` also handles `STANDS`.
* `ros/io_mux/aav_io_mux/test/test_real_backend_guard.py`: the `STANDS` case.

**Check:** `tools/test.sh`, `pixi run test`.

### Step 7: the stands model (G5) (switch `stands_twin:=false`; needs step 6, DQ1 and DQ6)

| File | Change |
|---|---|
| `ros/sim/aav_stands/` (new Rust package): `crates/stands-core/src/{twin,merge}.rs` | the pose from `car-model`; the merge rules (§8) |
| `crates/stands-core/Cargo.toml` | path dependencies on `sim-core` (`lidar.rs`, `scene.rs`) and `car-model` |
| `crates/stands-node/src/bin/stands_twin.rs`, `lidar_merge.rs` | §8; announce `STANDS` |
| `ros/sim/aav_stands/config/stands.yaml` | the 4 m radius, the cut boxes, the 50 ms limit, the campus world's path |
| `bringup/launch/car.launch.py` | `stands_twin:=`: the lidar driver to `/sensors/lidar/points_raw`; the real IMU and GPS drivers not started, `sim_imu` and `sim_gps` started instead; NDT and lidar odometry off; `target:=stands` |
| `tools/campus_world.py` | `--to-orin` copies the campus world |
| `docs/interfaces.yaml` | `/system/lidar_merge`, `/sensors/lidar/points_raw` |

**Tests:**
* `cargo test -p stands-core`: the pose follows a straight and an arc against `car-model`; a far cast over 50 ms old gives near points and a WARN; a real point at 3.9 m kept, at 4.1 m replaced; a real point inside a cut box removed.
* `ros/sim/aav_stands/test/test_stands_nodes.py`: everything announced is `STANDS`.
* `bringup/test/test_car_launch.py`: off by default; with it, exactly one publisher each on `/sensors/lidar/points`, `/sensors/imu/data_raw`, `/sensors/gps/fix`.
* `cargo bench -p stands-core merge`: under 10 ms a scan (on the Orin).

**Check:** `pixi run test`; CUJ 4 on the stands once DQ1 exists. Not checked on the real car until then.

### Step 8: the views in a browser (G7) (switch: `aav_web --views`, off by default; needs step 4)

| File | Change |
|---|---|
| `ros/hud/aav_dev_window/crates/world-view/Cargo.toml`, `src/lib.rs` | a `web` feature: no rclrs, no file reads, no `rayon`; data from a `ViewFeed` trait (the desktop's ROS feed, or the browser's WebSocket and HTTP) |
| `ros/hud/aav_web_views/` (new, its own Cargo workspace like `aav_dev_window`, no `package.xml`): `src/main.rs`, `src/ws_feed.rs`, `src/assets.rs`, `index.html` | the wasm app: three windows on `#world`, `#lidar`, `#map`; `/ws/views` and `/views/assets/` |
| `ros/hud/aav_web_views/Cargo.toml` | Bevy with `webgl2`; `ewebsock` (the WebSocket); `getrandom` with `wasm_js`; versions pinned to Bevy 0.20's |
| `hud/web-app/Cargo.toml` | axum's `ws` feature; `tower-http` (`ServeDir`, gzip, `Cache-Control`) |
| `hud/web-app/src/views.rs` (new), `hud/web-app/src/main.rs` | `--views`, `--views-assets DIR`: the `/ws/views` WebSocket (§10's frames, Origin checked as `/api/drive` is), `/views/` and `/views/assets/` |
| `hud/web-app/web/index.html` | a Views tab: an iframe of `/views/` |
| `pixi.toml` (`web-views`: `cargo build --target wasm32-unknown-unknown`, `wasm-bindgen` and `wasm-opt` pinned in the environment; `--to-orin` copies `dist/`), `README.md` | the build on a laptop |
| `ros/hud/aav_hud/README.md`, `docs/interfaces.yaml` (a note on `/ws/views`), `docs/acknowledgements.md` (`wasm-bindgen`, `ewebsock`: MIT/Apache-2.0) | docs, credit |

**First:** the spike: one Bevy 0.20 app, two windows on two canvases, WebGL2, in Safari and
Chrome on a MacBook. If it fails: one canvas `#views`, three viewports (only `main.rs` and
`index.html` change).

**Tests:**
* `cargo test -p world-view --features web`: the scene builds from a recorded `ViewFeed`, with no file reads.
* `cargo test -p web-app views`: each frame's shape; a new client gets the latest of each; voxels at most 5 Hz and 3,000 cubes; a wrong Origin refused; off without `--views`; never writes to ROS.
* `tools/tests/test_web_views.py` (new): the built `dist/` is under 10 MB gzipped.

**Check:** `pixi run test`; `pixi run virtualcar` with `aav_web --views`, in Safari and Chrome;
then the Orin (G7's 10 s, 300 ms and 5 %). Not checked on the real car until then.

### Verification Plan

| Kind | Command |
|---|---|
| Build | `pixi run build` |
| Unit and logic | `tools/test.sh` |
| Full | `pixi run test` |
| Lint | `pixi run lint`; `cargo fmt --check`; `cargo clippy` |
| End to end | CUJ 3 (step 3), CUJ 1 (step 4), CUJ 2 (step 5), CUJ 4 (step 7), the Views tab (step 8) |
| Measured | G1: `world-core`'s pose test, then the real car; one car's CPU: `pixi run measure controllers` CPU rows; the merge: `cargo bench -p stands-core` |

---

*Drafted with EGM*
