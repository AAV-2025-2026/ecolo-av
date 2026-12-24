# RavenBody: a virtual vehicle's body kit

* **Author:** Ben Woodhead
* **Status:** Proposed (15 Dec). Reviewed 17 Dec ([review](2026-12-15_raven-body_review.md)); its fixes are in. **Steps 0-9 built 17 Dec** ([what was built](#built-17-dec)); Rapier removed 18 Dec (tag `save/rapier-2026-12-18`): the ride is our own [body on springs](../vehicle-model.md#the-body-on-springs) (18 Dec). **Steps 10-13 built 19 Dec** (0.8: [walls, people, pushed cones, a robot's sensors and TF](#built-in-08-19-dec)), our own simple physics; 22 Dec, a pushed cone stops at walls and knocks other cones; step 14 (a robot's GPS, odom and own command; PQ6) planned.
  **Being built in 0.7 (17 Dec):** what each step built is in [Built](#built-17-dec) at the end.
* **Date:** 2026-12-15
* **Name:** RavenVirtual, then RavenBody (Ben, 14 Dec; how-it-fits since then). Built in 0.7.
* **Request:** TODO row 15 (Ben, 14 Dec): "RavenVirtual (was 'RavenSim'): a virtual vehicle's
  body kit under its own `ego`: physics (the car model now, Rapier later, drones), sensors as
  components, URDF vehicle files. The design follows the P2P design; first step the IMU's
  gravity and noise. Names: RavenState = one vehicle's belief (a word, not a part); ego stays
  in RavenControl."
* **Builds on:** [physics and sensor parts](2026-12-06_physics-and-sensor-parts.md) (steps 1, 2
  built), [the P2P world](2026-12-14_p2p-world.md) (bodies, owners, `BodyPhysics`),
  [our own simulator](2026-11-05_own-simulator.md) (the drop-in rule), [how it fits](../how-it-fits.md)

---

## Overview

```text
        THE REAL CAR                                 A VIRTUAL CAR
 ┌──────────────────────────────┐          ┌──────────────────────────────┐
 │ the stack (Perception, Pose, │   same   │ the stack (Perception, Pose, │
 │ World, Plan, Control, Safety)│ ◀──────▶ │ World, Plan, Control, Safety)│
 │            ego               │   code   │            ego               │
 └──────┬───────────────▲───────┘          └──────┬───────────────▲───────┘
        │ /control/car/ │ /sensors/*              │ /control/sim/ │ /sensors/*
        │ actuator_cmd  │ /vehicle/odom           │ actuator_cmd  │ /vehicle/odom
 ┌──────▼───────────────┴───────┐          ┌──────▼───────────────┴───────┐
 │ RavenSpine + real sensors    │          │ RavenBody: the body kit   │
 │ spine bridge, ESP32, CAN,    │          │ actuators (car model),       │
 │ the motors; the world itself │          │ physics plugin, sensor       │
 │ is the physics               │          │ components, the world's map  │
 └──────────────────────────────┘          └──────────────────────────────┘
       real car = ego + spine               virtual car = ego + RavenBody
```

**RavenBody** is everything **below** ego that a virtual vehicle needs to be a vehicle:
its actuators, its physics, its sensors. Everything **above** is the same stack the real car
runs, on the same topics (`docs/interfaces.yaml`). This is the drop-in rule, drawn.

It is today's Ravensim (`aav_simulator`, `aav_sim_models`) under its new name, plus three
things this page settles: **where physics plugs in**, **every sensor a component**, and
**a vehicle file and contract** so other teams can bring their own vehicle.

---

## Glossary

| Word | Means | Not |
|---|---|---|
| **RavenBody** | one virtual vehicle's body kit: actuators, physics, sensors | the world (RavenWorld), the screens (RavenView) |
| **RavenState** | one vehicle's **belief**: its pose, speed, the things it sees, its plan. A word, not a part: no package, no topic | the truth (what RavenBody knows) |
| **truth** | where a virtual vehicle really is; only RavenBody and the scorers read it | RavenState |
| **body kit** | what replaces RavenSpine and the real sensors for a virtual car | |
| **physics plugin** | the code that moves one vehicle each step from its command | the whole loop |
| **sensor component** | one sensor on one vehicle: model, mount, rate, noise, seed | the sensor's driver on the real car |
| **vehicle file** | one vehicle: its body, its physics plugin, its sensor slots | `vehicle.yaml` (our car's measurements) |
| **vehicle contract** | the topics, frames and clock a vehicle must speak to join | the P2P world contract (bodies on domain 101) |
| **RavenView** | the screens; they **only watch** | |

Acronyms: URDF (ROS's robot description file), SDF (Gazebo's), P2P (peer to peer), IMU, GPS.

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| "RavenSim" in the docs means the simulator, the world and sometimes the twin | the 9 Raven parts get muddled: the world is RavenWorld, the screens RavenView |
| Two ways to move a thing: `sim-core`'s `CarModel` trait (`car.rs`), and `peer-core`'s `BodyPhysics` (walkers, cones) | fine for now; a drone or a partner's robot would need a way to plug in |
| The actuator model is Python (`sim_adapter.py`), the car model Rust (`car-model`, `sim-core` feature `shared`) | two languages for one job; Rust first (16 Nov) |
| The IMU and GPS are components (`sensor_noise:=measured`, 6 Dec); the lidar, wheels, radar and cameras are not | a vehicle can't say "my lidar is noisier" |
| A partner's vehicle has no file and no written contract (physics PQ6 open) | another team can't join without reading our code |
| The physics design's contract (§9: `/robots/<name>/...` inside **our** Ravensim) came before P2P | since 14 Dec every vehicle owns its own body kit in its own domain |

---

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **One cut** | every topic the stack above ego subscribes is published under both `check virtual` and `check car`, with the same type (checked from `interfaces.yaml`); `pixi run check virtual` passes |
| G2 | **One physics interface per kind** | vehicles behind `sim-core`'s existing `CarModel` trait; bodies (walkers, cones) behind `peer-core`'s `BodyPhysics`; a second vehicle kind joins when it has a user |
| G3 | **Gravity at rest** | a vehicle standing still reads +g up on its IMU (g per DQ4): within three standard errors under `measured`, within 1e-6 m/s² under `plain` |
| G4 | **Every sensor a component** | IMU, GPS, lidar, wheels, radar: each a slot with model, mount error, rate, noise, seed; cameras later (mount and rate only) |
| G5 | **Seeded** | the same seed gives the same noise (physics design G8, kept) |
| G6 | **Vehicle files** | our car and a URDF robot each start from one vehicle file |
| G7 | **A contract others can read** | `docs/join-the-world.md` (new) says what a vehicle must speak, at two levels |
| G8 | **The real car unchanged** | the stands model and every node on the Orin give today's output (physics design G9, kept). The stands model keeps its own gravity value, so step 1 doesn't change it |

## Non-Goals

* **Renaming packages now.** Folders stay `ros/sim/`, packages `aav_simulator`, `aav_sim_models`
  (DQ1).
* **A general simulator for everyone.** Our car and named partners only (physics design).
* **Physics replacing the car model.** The car model moves the car in the plane: the MPC plans with it.
* **Rapier.** Built 17 Dec behind `physics:=false`, removed 18 Dec ("do the work ourselves"; tag `save/rapier-2026-12-18`).
* **Sharing physics between vehicles.** A pushed cone is pushed in one vehicle's world only (P2P non-goal).
* **Anything on the safety locks.**

---

## Critical User Journeys (CUJs)

### CUJ 1: A newcomer asks "what is a virtual car?"

They read the architecture page: "the real car = ego + spine; a virtual car = ego + RavenBody".
The picture above. They run `pixi run virtualcar` and `pixi run check virtual`: it passes, and every topic the
stack reads is the same as on the car.

### CUJ 2: A noisier lidar

A student copies `config/cars/virtual.yaml` to `noisy-lidar.yaml`, sets the lidar slot's
`noise: {range_white: 0.06}`, and runs `pixi run virtualcar car_file:=noisy-lidar.yaml sensor_noise:=measured`.
The league scores it beside the plain car.

### CUJ 3: The IMU at rest

`cargo test -p sim-core --test measured_imu`: the car stands on flat ground for 10 s; the mean
of its IMU's z reading is g within three standard errors under `measured` (today's
`at_rest_it_reads_g_up_within_its_noise`), and within 1e-6 m/s² under `plain` (new:
`at_rest_plain_reads_g_up`).

### CUJ 4: A partner team's delivery robot (after PQ6)

They write a vehicle file: `body: {urdf: robot.urdf}`, `physics: diff_drive`, sensor slots read
from the URDF's `<sensor>` blocks. Their stack runs in its own domain on their laptop and
speaks the contract's level B topics. Their robot appears in our cars' lidar through P2P (level A).

### CUJ 5: A drone (after P2P DQ8)

A `drone` physics plugin (a point mass, path or twist in x, y, z). It joins as a P2P body of
kind `DRONE`; our cars' Ravensims draw it. A URDF with two sensors of one kind is refused at
import, with a clear message (`Settings` holds one of each).

---

## Technical Plan

### 1. Where the cut is

```text
 ego ──/ego/actuator_cmd──▶ output_mux ──/control/sim/actuator_cmd──▶ ┌ RavenBody ────────────┐
                                                                     │ actuators (car model)    │
                                                                     │   ▼                      │
                                                                     │ physics plugin           │
                                                                     │   ▼ truth                │
                                                                     │ sensor components ───────┼─▶ /sensors/*, /vehicle/odom
                                                                     └──────────────────────────┘
```

| Test level | What stands in for the car | Exists |
|---|---|---|
| plain | RavenBody takes `/control/sim/actuator_cmd` | yes: `sim_adapter` |
| with the spine | `spine_sim` stands in for the spine's boards (`spine:=true`) | yes |
| with the ESP32 | the real `legacy_uart_bridge` talks to `sim_esp32` (`esp32:=true`) | yes |

So the cut can sit at ego (plain) or lower, with our own spine code above it. Each level
is the same RavenBody underneath.

### 2. One physics interface per kind: the ones we have

Two traits already exist, and they stay apart (review, 17 Dec):

| Trait | Where | Moves | Implemented by |
|---|---|---|---|
| `CarModel` (exists) | `sim-core/src/car.rs` | a vehicle, from `sim_core::car::Command` (`Twist` or `Drive`); also `state`, `reset`, `hold`, `pin`, `actuators` (the stands and walls need them) | `TwistFollower`, `ActuatorCar` (`sim-core`), `SharedCar` (`car-model`, feature `shared`) |
| `BodyPhysics` (exists) | `peer-core/src/physics.rs` | a body with **no** command: `step(dt) -> Option<State>` | `Walker`, `Still` |

* **No new trait now.** A trait with one user earns nothing. When a second vehicle kind has a
  named user (`DiffDrive` with PQ6, `Drone` with P2P DQ8), it joins as a `Vehicle` enum
  (`Car(…)`, `DiffDrive(…)`, `Drone(…)`) read from the car file's `physics:`, not an
  associated `Command` type (which can't be used as `dyn`).
* **Physics stays in `sim-core`.** `peer-core` has no dependencies and is about sharing bodies;
  ground, contacts and commands are the simulator's.
* **No vehicle is a `BodyPhysics`.** Ravensim owns the car's body and sends its pose to P2P
  (`world_link`), as it does today; nothing steps it twice.
* `Ground` is `sim-core`'s `ground.rs` struct (wheel heights cast against the scene; `settle`
  returns `Blocked` at a kerb). It stays as it is.
* The IMU's acceleration: the car's own state gives the body's acceleration; `sim.rs` still
  works out the lever arm at the mount (a + α×r + ω×(ω×r)).
* Gravity is `World::gravity`: one value, read by every plugin and every IMU (built 6 Dec).

| Plugin | Moves | Command | Where | When |
|---|---|---|---|---|
| car model | our car in the plane (the MPC's model: speed loop, dead times, steering motor, bicycle) | `sim_core::car::Command` | `sim-core` (`TwistFollower`, `ActuatorCar`), `car-model` (`SharedCar`) | today |
| `Walker`, `Still` | people, cones | none | `peer-core` | built (P2P step 4) |
| car model + body on springs | + roll, pitch, heave, a mast's swing | the same | `car-model` `springs.rs`, `sim-core` `springs.rs`, `body_springs:=` | built 18 Dec (Rapier removed) |
| `DiffDrive` | a partner's robot (CUJ 4) | a twist | `sim-core`, the `Vehicle` enum | with PQ6 |
| `Drone` | a point mass in x, y, z | a twist | `sim-core`, the `Vehicle` enum | with P2P DQ8 |

### 3. The actuators in Rust

Today `sim_adapter.py` (Python) turns ego's command into a twist for `simulator`. The
`car-model` crate already holds the same maths in Rust (`SharedCar`, the MPC's own model:
the one to use).

**Everything `sim_adapter` does**, all of which the Rust side must do:

| Duty | Topic or rule |
|---|---|
| ego's command in | `/control/sim/actuator_cmd` |
| odometry and status out | `/vehicle/odom`, `/vehicle/status`, `/vehicle/steering` |
| the actuators out | `/vehicle/throttle`, `/vehicle/brake`, `/vehicle/wheels` |
| what this car is | `/system/source` = SIM, latched (the output mux's check depends on it, §7) |
| a stale command stops | no command for 0.2 s: brake to a stop |
| the jacks and joint states | as today |

| Step | What |
|---|---|
| a | `simulator` subscribes `/control/sim/actuator_cmd` itself, behind `actuators:=rust` (a challenger). With `actuators:=rust` the launch **never** starts `sim_adapter` too: two `/vehicle/odom` publishers would break the one-backend rule |
| b | every topic above checked against `sim_adapter`'s on the same recorded commands (a fixture in `sim-node/tests/fixtures/`, the test `actuators_match_python`): within 1e-3 (spine-core's f32 speed loop matches Python's `SpeedLoop` to 1e-3, `car-model/gen_vectors.py`); `/system/source` exact |
| c | the league, one run a leg, both; then the default; `sim_adapter` kept as `actuators:=python` until a `save/` tag strips it |

`spine:=true` and `esp32:=true` keep `sim_adapter`'s other inputs until step c.

### 4. Sensors as components

The physics design's §5 and §6 stand. What is built and what is left:

| Sensor | Slot in `virtual.yaml` | Noise model | Status |
|---|---|---|---|
| IMU | `imu` | white, bias once, walk, Gauss-Markov, mount error, gravity | ✅ step 1 (6 Dec), `sensor_noise:=measured` |
| GPS | `gps` (`neo_m9n.yaml`, `zed_f9r.yaml`) | drift, sky rays, multipath, dropout | ✅ step 2 (6 Dec) |
| lidar | **new** `lidar` | range white + dropout by range and angle | ✅ step 4 (17 Dec) |
| wheels | **new** `wheels` (replaces the node's `wheel_noise`, `wheel_slip` parameters) | encoder steps + slip by acceleration | ✅ step 4 (17 Dec); the count and window wait on the real encoder |
| radar | **new** `radar` | today's white noise (Python, `sim_radar.py`), as a component | ✅ step 4 (17 Dec) |
| cameras | **later** | none yet (`aav_sim_cameras`, a separate Cargo workspace, draws them) | ✅ step 9 (17 Dec): mount and rate, `sim_cameras --camera-rate`, `--camera-mount-error` |

Every slot needs `allowed`, `switch`, `launch` and `topics` (`car_file.py`, `parts-core`
`slots.rs`): physics step 3 gives them for lidar and wheels; step 4 here writes radar's.

**Gravity, Ben's step 1.** Built already: `World::gravity` (9.8, `sim-core` `world.rs`), and
`sim-core` `tests/measured_imu.rs` checks +g up at rest under `measured`. Left: Ben's **9.81**
(DQ4), and the at-rest test under `plain`. Changing the value changes `sim-core`'s saved
`plain` streams (`tests/plain_streams.rs`), so they are saved again in that one commit, which
says why. The **stands model keeps 9.8** (it sets its own value), so its streams and the Orin's
output don't change (G8).

### 5. Vehicle files

The car file grows. `vehicle.yaml` stays the only place **our** car's measurements live.

```yaml
# config/cars/virtual.yaml (today's file, two new keys)
body: {vehicle: vehicle.yaml}       # ours; a partner: {urdf: path/robot.urdf}
physics: car_model                  # car_model | diff_drive | drone
slots:
  imu:   {part: sim, component: {model: imu_yahboom, mount: imu_link, rate: 200, seed: 11}}
  lidar: {part: sim, component: {model: vlp16, mount: lidar_link, rate: 10, seed: 12}}  # vlp16.yaml: physics step 3, new
  # ... gps, wheels, radar, cameras
```

| Rule | Why |
|---|---|
| `real.yaml` may not carry `body:`, `physics:` or `component:` | the real car's body is the car (built: `component:` already refused) |
| a URDF's `<sensor>` blocks become slots; Gazebo's `<noise>` maps to our keys (physics §9); a second sensor of one kind is refused, with a message | partners bring what they have; `Settings` holds one of each |
| a mount is a link in the body (ours: `vehicle.yaml`); `mount_error` moves the sensor, not the belief (physics PQ3) | tests a mis-measured mount |

### 6. The vehicle contract: two levels

The physics design's §9 put a partner's robot inside **our** Ravensim, under `/robots/<name>/`.
Since P2P, each vehicle owns its body kit in its **own** domain, so the contract is simpler.

| Level | A vehicle does | Speaks | Written in |
|---|---|---|---|
| **A: join the world** | brings its own physics (or is real); shows its body to others | `WorldBodies` on domain 101 (P2P contract 1); the same datum | P2P §1 |
| **B: drive in RavenBody** | runs its stack on our body kit, in its own private domain | the same names our car uses: `/sensors/<sensor>/...`, `/vehicle/odom`, `/clock`, TF `odom → base_link`; command in on `/control/sim/actuator_cmd` (Ackermann, the car model only) or **`/control/sim/cmd_vel`** (new: `TwistStamped`, reliable, depth 1, stale after 0.2 s = stop; only `diff_drive` and `drone` read it) | `docs/join-the-world.md` (new) |

* Level B uses **our** topic names in **their** domain, so no `/robots/` area is needed
  (`tools/tests/test_topic_areas.py` unchanged). The physics design's §9 is replaced by this.
* `/vehicle/sim/cmd_vel` stays **internal** (a plain `Twist` from `sim_adapter` to `simulator`); it is not part of the contract and goes with `sim_adapter`.
* `contract: 1` stays on the P2P body; a change bumps it.
* Never domain 42; level B runs through `tools/ros.sh --local`.

### 7. Safety

| Rule | How |
|---|---|
| The safety locks are never part of RavenBody | they sit in the stack above ego's output, the same on both cars |
| The real car never runs RavenBody | `car.launch.py` starts none of it; the stands model (`stands_twin`) keeps naming `NoiseProfile::Plain` and its own gravity |
| `/system/source` says SIM | every RavenBody sensor announces SIM; the real car's `aav_io_mux` refuses it |
| G8 | each step's tests compare the stands model's streams to the saved ones |

---

## Alternatives Considered

| Alternative | Why not |
|---|---|
| One trait for bodies and vehicles (a command for everyone, `()` for walkers) | walkers would carry a fake command; two small traits read better |
| A new `VehiclePhysics` trait now, with a blanket `BodyPhysics` impl (this design before review) | one user only; it can't be `dyn` with an associated command; the blanket impl has no ground to pass and could step the car twice |
| Rapier moves our car too | the car model is measured and is the MPC's model (physics non-goal) |
| Keep `sim_adapter` in Python | Rust first (16 Nov); the maths already exists in `car-model` |
| A new vehicle file beside the car file | two files to keep in step; the car file already holds slots |
| Keep `/robots/<name>/` (physics §9) | one shared Ravensim is gone since P2P; our own names in their domain is less to learn |
| Rename the packages now (`aav_virtual`) | churn in every launch file and test while TODO 21 cleans the docs; names in docs first |

---

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| 9.81 breaks saved streams | `sim-core`'s saved again in one commit, with the reason; the stands model keeps 9.8 |
| The Rust actuators drive differently | step 3b compares them on recorded commands before the league |
| A partner's URDF is huge | shapes over 500 triangles become boxes (physics §3) |
| "RavenBody" and "Ravensim" both in docs for a while | TODO 21's sweep renames the part; "Ravensim" stays as the program's name until DQ1 changes |
| Cameras as components promise noise we don't have | their slot holds mount and rate only; noise is Future |

---

## Open questions

Numbered DQ1-DQ11, apart from the design doc's Q1-Q34. Each has a recommended answer.

| # | Question | Options | Recommended |
|---|---|---|---|
| DQ1 | Rename packages to match RavenBody? | a) now; b) **docs now, packages later if ever** | **b**: the program keeps the name Ravensim; the part is RavenBody |
| DQ2 | Where does vehicle physics live? | a) `peer-core`; b) **`sim-core`, the `CarModel` trait that exists**; c) a new crate | **b** (changed on review): `peer-core` stays about sharing bodies |
| DQ3 | A new vehicle trait now? | a) yes, `VehiclePhysics`; b) **no: the existing `CarModel`; a `Vehicle` enum when a second kind has a user** | **b** (changed on review) |
| DQ4 | Gravity: 9.8, 9.81 or 9.80665? | a) 9.8 (SDF's default); b) **9.81 (Ben)**; c) 9.80665 (standard; robot_localization removes this from the IMU); d) 9.806 (Ottawa) | **b**: Ben's number; every gap is far under the IMU's noise. c) would match the EKF exactly: Ben's call |
| DQ5 | When does `measured` become the default? | keep physics PQ4 | **after the real IMU's 10 minutes (physics step 0) and a league run with every leg reached** |
| DQ6 | The actuators in Rust | a) keep Python; b) **`simulator` reads ego's command, a challenger first** | **b** |
| DQ7 | Vehicle file | a) **the car file grows `body:` and `physics:`**; b) a new file | **a** |
| DQ8 | The contract for partners | a) physics §9's `/robots/<name>/`; b) **two levels: P2P bodies (A), our names in their own domain (B)** | **b**; write level A of `docs/join-the-world.md` now; level B and URDF import when a team is named (PQ6) |
| DQ10 | Does the stands model follow the new gravity? | a) yes, its streams saved again; b) **no: it keeps 9.8** | **b**: G8 holds with no exception |
| DQ11 | Level B's twist input | a) `/vehicle/sim/cmd_vel` as is; b) **a new `/control/sim/cmd_vel`, `TwistStamped`** | **b**: stamped, a stale rule, and `/vehicle/sim/*` stays internal |
| DQ9 | RavenState: a package or topic? | a) a `/state` topic; b) **a word only** | **b**: the belief is already the stack's topics; a word for the architecture pages (TODO 21) |

---

## Detailed Implementation Plan

Each step merges alone and keeps the real car's output the same (G8). Run `tools/test.sh`;
steps that touch launch files: `pixi run test`.

| Step | What | Files | Done when |
|---|---|---|---|
| 0 | The name in the docs: RavenSim → RavenBody; RavenState in the glossary. **Partly done** (how-it-fits, `ros/README.md`) | `docs/naming.md`, `docs/features.md` | TODO 21 picks up the rest |
| 1 | **Gravity 9.81** (DQ4); the at-rest test under `plain`; `sim-core`'s saved streams again; the stands model keeps 9.8 | `sim-core/src/world.rs`, `sim.rs` (comment), `tests/measured_imu.rs` (`at_rest_plain_reads_g_up`), `tests/plain_streams.rs`, `sim-node/src/main.rs` (docstring), `aav_simulator/README.md`, `stands-core/src/sim_settings.rs` (pins 9.8) | CUJ 3 passes; `stands-core/tests/plain_streams.rs` unchanged |
| 2 | **Deferred**: a `Vehicle` enum when `DiffDrive` or `Drone` has a user (DQ3) | `sim-core/src/car.rs` | `plain_streams.rs` equal, bit for bit |
| 3 | Actuators in Rust, `actuators:=rust` (§3), on `SharedCar` | `sim-node/src/main.rs`, `sim-node/Cargo.toml` (`car-model`, feature `shared`), `Cargo.lock`, `sim-core/src/node.rs` (parameters), `ravensim.launch.py`, `docs/interfaces.yaml` | `actuators_match_python` (3b); league, then the default |
| 4 | Lidar, wheels (physics step 3) and radar as slots | `sim-core/src/sensors/`, `config/cars/virtual.yaml`, `config/sensors/vlp16.yaml` (new), `car_file.py`, `parts-core/src/slots.rs` (+ its test's slot list), `sim_radar.py`, `test_car_file.py` | tests: a glancing wall loses more rays; `plain` unchanged; radar's noise from its slot |
| 5 | `body:` and `physics:` in the car file | `car_file.py`, `parts-core` `slots.rs` | tests in `test_car_file.py` and `slots.rs`: `real.yaml` refuses them; our car starts from `body: {vehicle: vehicle.yaml}` |
| 6 | `docs/join-the-world.md`: level A now; level B with PQ6 | the page; `docs/interfaces.yaml` notes (`/control/sim/cmd_vel` with level B) | a reader can list what to speak without our code |
| 7 | URDF import, `diff_drive` (after PQ6) | `sim-core/src/urdf.rs` (new, not the SDF loader `world.rs`; `urdf-rs`, licence checked), `docs/acknowledgements.md` | CUJ 4 with the partner's robot |
| 8 | Rapier (physics step 5), `drone` (P2P DQ8) | as their designs say | their gates |
| 9 | Cameras as a slot (mount and rate) | a parameter path from the slot to `aav_sim_cameras` | a camera's mount moved by the slot shows in its picture |

`docs/features.md` updates its Ravensim row (now RavenBody) in step 0, and each feature's
row in its own step.

---

## Self-review (15 Dec)

| Check | Result |
|---|---|
| Structure: Glossary, Problem, Goals, Non-goals, CUJs, Plan, Alternatives, Risks, DQs, steps | present |
| Paths checked | `peer-core/src/physics.rs` (`BodyPhysics`, `Walker`, `Still`); `sim-core/src/{world.rs (GRAVITY 9.8), car.rs, shared_car.rs, ground.rs, sensors/}`; `sim-core/tests/{measured_imu,plain_streams}.rs`; `sim_adapter.py`, `sim_esp32.py`; `config/cars/{real,virtual}.yaml`; `config/sensors/{imu_yahboom,neo_m9n,zed_f9r}.yaml`; `car_file.py`; `car-model` |
| Topics checked in `docs/interfaces.yaml` | `/ego/actuator_cmd`, `/control/sim/actuator_cmd` (sub `sim_adapter`), `/control/car/actuator_cmd` (sub `spine_bridge`), `/vehicle/sim/cmd_vel`, `/vehicle/sim/imu`, `/vehicle/odom` |
| Honest about what's built | gravity at rest and IMU/GPS components are built (6 Dec); step 1 here is only 9.81 and the `plain` test |
| New, marked new | `actuators:=`, `body:`, `physics:` keys, `/control/sim/cmd_vel`, `docs/join-the-world.md`, the lidar/wheels/radar slots (after review: no new trait) |
| Replaces | the physics design's §9 `/robots/<name>/` contract (says so in §6) |

---

## Built (17 Dec)

| Step | Status | What and where |
|---|---|---|
| 0 | ✅ | the names: how-it-fits, `ros/README.md`, `docs/arch-virtual.md`, the glossary (RavenBody; RavenState a word; the nine parts "Body and View around it"), the Ravensim row of `docs/features.md`. The program keeps the name Ravensim (DQ1) |
| 1 | ✅ | gravity 9.81 (`sim-core` `world.rs` `GRAVITY`); `tests/measured_imu.rs` `at_rest_plain_reads_g_up` (every reading within 1e-6 of g, plain's code path, noise off); `tests/data/ravensim_seed7.hex` saved again in the same commit (only the IMU's up axis moved). The stands model keeps 9.8: `stands-core` `sim_settings.rs` `GRAVITY`, `stands_world`, used by `stands_twin` and its test; `stands-core` `tests/plain_streams.rs` unchanged, passes bit for bit |
| 2 | ✅ | `sim-core` `vehicle.rs`: `Vehicle` (an enum, DQ3) and `Physics` (the car file's `physics:` word); the loop holds a `Vehicle` (`Simulator::with_vehicle`; `Simulator::new` keeps taking a car model). `Car` first; `DiffDrive` (step 7) and `Drone` (step 8) join as variants. `tests/plain_streams.rs` and `stands-core`'s pass bit for bit |
| 3 | ✅ (0.6) | done another way, before this step: on 17 Dec (0.6) `sim_adapter` itself became Rust, `aav_sim_nodes` (`sim-parts` `car.rs`: spine-core's speed loop, then `car-model`'s step), with every duty of §3's table (the same topics, `/system/source` SIM, the 0.2 s stale stop, the jacks); the Python node is gone. The actuators sit in their own process, as on the car, not inside `simulator`; `actuators:=rust` is not needed. `/control/sim/cmd_vel` (DQ11) came with level B (step 7) |
| 4 | ✅ | the `lidar`, `radar` and `wheels` slots in `virtual.yaml`, each with a component (model, mount, mount error, rate, seed, noise overrides). Their parts run inside Ravensim, so they name no part launch file (`car_file.py` `INSIDE_RAVENSIM`) and the keeper never swaps them. Switches: `lidar`, `radar` (now empty by default in `sim.launch.py`, `PART_FALLBACK` true), `wheels_part` (new: `sim`, or `ideal` = perfect wheels). Model files: `vlp16.yaml`, `ti_iwr6843.yaml` (today's radar noise), `wheel_encoder.yaml`, every number GUESS. `sim-core`: `lidar.rs` `Dropout` (base + range² + glancing; `None` draws nothing, so `LidarSpec::ROOF` and the stands model's `lidar_merge` are unchanged), `scene.rs` `Scene::cast_hit` (the surface's normal), `sensors/wheels.rs` (`WheelEncoder`: whole edges over a window, slip by acceleration; the count is `vehicle.yaml`'s `encoder_counts_per_rev`), `sensors/mod.rs` `RayComponent`; `node.rs` checks every new parameter. Tests: a glancing wall loses more rays (`lidar.rs`); `plain` ignores the components, the radar's noise and rate from its slot, a lidar leaves the IMU's stream alone, the wheels read whole edges (`tests/measured_rays.rs`); `test_car_file.py` (CUJ 2's noisier lidar, `ideal` wheels, the files GUESS); `test_car_file_launch.py`; `parts-core`. **Not done:** typed `lidar_model.<key>:=` switches (the file and the component's `noise:` only); the wheels wait on the real encoder's count and window (the hardware lead's) |
| 5 | ✅ | `body:` and `physics:` in `config/cars/virtual.yaml` (`{vehicle: vehicle.yaml}`, `car_model`; the defaults when not given); `car_file.py` `check_body`, `check_physics` (`car_model` only with our `vehicle.yaml`; `diff_drive` and `drone` only with a `.urdf`), `body_path` (a URDF from the car file's own folder). `real.yaml` refuses both: `car_file.py` and `parts-core` `slots.rs`. Tests: `test_car_file.py` (our car starts from `vehicle.yaml`; the real car refuses; six wrong pairs refused; a robot's URDF path), `slots.rs` |
| 6 | ✅ level A | [`docs/join-the-world.md`](../join-the-world.md): level A in full (domain 101, `/world/peers` and `/world/bodies` field by field, the clock and datum rules, what we do with a body, how to try it), contract 1; level B outlined (our names in their own domain, `/control/sim/cmd_vel`), waiting on PQ6. In the docs' reference pages (`tools/build_docs.py` `PAGES`), linked from `arch-one-world.md` |
| 7 | ✅ | URDF import in `sim-core` `urdf.rs` with roxmltree (already a dependency: no new crate, no new licence; `urdf-rs` not needed): links, joints, boxes, cylinders and spheres (meshes skipped with a warning), masses, Gazebo-style `<sensor>`s (ray, imu, gps) with their noise; `Robot::from_urdf` (outline, ground under the root, two drive wheels' track and radius), `Robot::settings` (its mounts, its own lidar, IMU component, no radar). `diff_drive.rs`: `DiffDrive` behind `CarModel` (a unicycle with speed, acceleration and turn limits from its track), `Vehicle::DiffDrive`. `sim-node`: `physics:=diff_drive urdf:=`, `/control/sim/cmd_vel` (TwistStamped, stale stop 0.2 s, `node.rs` `twist_now`); the lidar and radar publishers follow the settings. A low body gets one feeler at half its height (`sim.rs`; our car's unchanged). The sample robot (ours, written for this): `aav_sim_models/robots/rover/` (`rover.urdf`, `rover.yaml`); `vehicle.launch.py`; `pixi run robot` (`tools/body_run.py`). Tests: `urdf.rs`, `diff_drive.rs`, `tests/robot.rs` (it reads as a 2-wheeled robot, a twist drives and turns it, its own lidar sees a wall and the wall stops it), `tools/tests/test_body_run.py`; `pixi run robot`: PASS. PQ6 stays open. **Not done:** the car's sensor nodes and TF for a robot; mesh collisions |
| 8 | ✅ first part | **The drone** (P2P DQ8): `sim-core` `drone.rs`: `Multirotor` (thrust along the body's up, roll and pitch lag toward the asked, drag, g 9.81, the ground at z = 0), `Autopilot` (a velocity into thrust and attitude, within 35° of tilt), `Mission` (`takeoff 3; hold 2; goto 10 5; land`), `Drone` behind `CarModel`; `Command::Fly`; `Vehicle::Drone`; the loop takes its height and tilt (`base_link`, the truth's z), and its IMU feels its rotors. The sample quad (ours): `aav_sim_models/robots/quad/` (`quad.urdf`, `quad.yaml`); `vehicle.launch.py mission:= world_peer:=true`; `pixi run drone`. Shared on the P2P world: `world_link car_kind:=drone` (`peer-core` `OwnKind`), `BodyKind::Drone` with its z; placed in a virtual car's Ravensim as `model://drone` at its height; the world sim (`aav_world`) draws it in the air (an X, a ring, a line to its shadow). **Rapier** (physics step 5, first part) was built here behind `physics:=true` and **removed 18 Dec** (Ben: "do the work ourselves"; tag `save/rapier-2026-12-18`); the cone is static again. Tests: `drone.rs` (sits, climbs and hovers on its weight, tips forward within its tilt, left is left, the mission, a wall, a twist), `tests/drone.rs` (the quad flies its mission in the loop and lands at its goal, the truth's height, the IMU reads g hovering, a wall stops it), `peer-core` (`OwnKind`, a drone placed at its height), `tools/tests/test_body_run.py`, `aav_sim_models` `test_bodies.py`; `pixi run drone`: PASS (rose to 3.09 m, landed 0.05 m from its goal), its body on `/world/bodies` (kind DRONE). **Not done:** walls as colliders, people as kinematic bodies, pushed cones (the ride: [the body on springs](../vehicle-model.md#the-body-on-springs), 18 Dec); the drone's IMU leaves out the turn's pull at its mount |
| 9 | ✅ | the `cameras` slot in `virtual.yaml` (switch `cameras`, `sim` or `off`, now empty by default in `sim.launch.py`, `PART_FALLBACK` true), its component mount and rate only (`car_file.py` `check_camera_component`: `rate`, every camera, 1-60 Hz; `mount_error` by camera, `front_left`, `front_right`, `rear`), inside Ravensim (`INSIDE_RAVENSIM`). The parameter path: `car_file.camera_args` → `ravensim.launch.py` (under `sensor_noise:=measured`) → `worlds.sim_cameras_command(extra=)` → `sim_cameras --camera-rate NAME=HZ --camera-mount-error NAME=x,y,z,roll,pitch,yaw` → `camera-core` `Rig::set_rate`, `Rig::move_mount` (the picture drawn from where it really sits; its frame and camera_info stay vehicle.yaml's). `parts-core` reads the slot ("cameras, 10 Hz"). Tests: `rig.rs` (a mount error moves the picture, a rate is the rate, an unknown camera refused), `test_car_file.py`, `test_worlds.py`, `parts-core`; by hand, `sim_cameras --camera-mount-error front_left=0,0,0,0,0,0.2`: the road world's picture turned left (the stop sign moved right) |


### Built in 0.8 (19 Dec)

Rapier's later parts, done ourselves (Ben, 18 Dec: "do the work ourselves"): our own simple
physics in `sim-core` `contact.rs`, no engine. Each contact goes out on
`/vehicle/sim/contacts` (`aav_interfaces/Contact`); only the tools read it.

```text
   the vehicle's outline (a rectangle)       what it touched          what happens
   ┌──────────────┐ ──▶ ▌ wall               WALL    (world, a box)    it stops; speed into it gone
   │      ●       │ ──▶ ☺ person             PERSON  (person*, post)   it stops; the person stops: a HIT
   └──────────────┘ ──▶ ▲ cone ─ ─ ▶ ▲      PUSHED  (≤ 50 kg, free)   the cone slides, friction stops it
```

| Step | Status | What and where |
|---|---|---|
| 10. Walls as colliders | ✅ | the outline's 18 feeler rays (`Body::touching`) now say what they met: a placed model's name, or `world` (a kerb too high, the world's own shapes). The car is put back where it was, standing (`hold`): its speed into the wall gone, never through. A contact once per pair a second (`contact::Memory`, was `last_contact_ns`). `Output::Hit` became `Output::Contact`; the node publishes it (WALL) and logs it. A robot (`diff_drive`) and a drone stop the same way. Tests: `tests/contacts.rs` (3 m/s into a 0.2 m wall, 15 s of pushing: the bumper never past it, standing within 2 cm, speed 0, one contact named `wall`; a kerb too high is `world`), `tests/robot.rs`, `tests/drone.rs` |
| 11. People bodies | ✅ | a model is a person by its SDF's `<model name>` (`contact::PEOPLE`: `person`, `person_walking`, the course's walkers; `post`, the crowd's and `sim_check`'s); `World::model_kind`, read at spawn. The car touching one stops, as at a wall, and the contact is PERSON; the person stops walking (`Simulator::strike`) and stays: a later move is ignored in the loop and refused by `set_entity_state` ("touched by the vehicle"), their pose goes out once on `entity_poses`. The course scores it (`courses.Score.people_hit`): **`A PERSON WAS HIT: walker-1 at 1.4 m/s, 4.0 s in`**, a red banner over the table, the first answer, `HIT:` in `result.yaml`, a red X and title in `path.png`; the run fails, whatever else went right. Nothing in the stack is told. Tests: `tests/contacts.rs` (a walker crossing: one PERSON contact, stopped in the lane, told to walk on and stays), `test_courses.py` |
| 12. Pushed cones | ✅ (walls and cone on cone: 22 Dec, below) | a model not `<static>`, with `<inertial><mass>` up to 50 kg (`contact::PUSH_MASS_MAX`), is pushed, not a wall: the cone model is now 1 kg and not static. Its foot is a disc (half its widest side); the outline's nearest point pushes it out, and if they close it takes the car's speed there along the normal and a little bounce (`RESTITUTION` 0.2, GUESS), then slides to a stop by friction (`FRICTION` 0.5, GUESS: v²/2µg, 0.59 m from 2.4 m/s). The car feels nothing and drives on; the feeler rays pass through pushed things (`Scene::cast_named_but`). PUSHED contact with the impulse (N·s); the cone's place on `entity_poses` at 50 Hz while it slides (the cameras draw it there). The course counts a pushed cone as touched and says how far it went (`cones.json`, `cones_pushed_m`). Tests: `contact.rs` (touch, normals, inside, the slide's length, a cone moving away not pushed again, a turning nose), `tests/contacts.rs` (a cone at 1.5 m/s slides on, the car drives on at 1.5; a cone at the corner slides forward or aside, then stops; **nothing touched: the car's states bit for bit** with cones and a person beside the path), `tests/worlds.rs` (the models' kinds), `test_courses.py` |
| 13. A robot's sensor nodes and TF (PQ6's first part) | ✅ | `vehicle.launch.py` runs the vehicle in its own namespace (`bodies.namespace`: `rover-1` -> `/rover_1`; the drone too, `/drone_1`), so its streams, sensors and tree are its own; `/clock` and `/control/sim/cmd_vel` stay global. A robot (`diff_drive`) gets: its lidar from Ravensim on `sensors/lidar/points` (`lidar_link`), `sim_imu` on `sensors/imu/data_raw` (when its URDF has an IMU), `robot_state_publisher` with its URDF, `/tf` remapped into its namespace. Ravensim's `publish_tf` (robots only) sends odom -> the URDF's root link, raised `root_height` over the ground point (`Robot::root`), and the robot's own wheel joints on `joint_states` (`diff_drive::WheelTurns`, `Robot::wheel_joints`). Tests: `diff_drive.rs` (the wheels' rates and angles), `tests/robot.rs` (the root, its height, the wheels left and right), `test_bodies.py`, `test_body_run.py` (`judge_parts`); **`pixi run robot`: PASS**, "IMU 1138 readings, lidar 114 clouds, 7 of 7 links in its TF tree"; `pixi run drone`: PASS (3.09 m, 0.05 m from its goal) in `/drone_1`. **Not done:** the GPS's node and `/vehicle/odom` for a robot; the command under the namespace; a partner's own URDF (PQ6) |

**Built 22 Dec (step 12's rest):** a sliding cone stops at walls and knocks other cones.

```text
   the car ──▶ ▲ ─ ─ ▶ ▌ wall       the cone stops at the wall, bounces back a little (0.2)
   the car ──▶ ▲ ─ ─ ▶ ▲ ─ ─ ▶     the first cone knocks the second on (mass shares, bounce 0.2)
```

| Part | What and where |
|---|---|
| Walls ahead | each step a sliding cone casts 3 short rays along its way (its middle and both sides of its foot), 0.1 m up (`contact::FEEL_HEIGHT`, GUESS: a kerb that high stops it), through itself and the other cones (`Scene::cast_hit_but`). It goes no further than the gap, then bounces off the surface (`Slider::slide_until`, `Slider::bounce`; along the wall it slides on) |
| Cone on cone | two feet that overlap, one of them moving: put apart by their masses, and the impulse between them (`contact::knock`). Not a contact of the vehicle's: the course sees it in where the cones end up (`cones_pushed_m`) |
| Cost | none while every cone stands still (the loop skips it): nothing touched, the car's states still bit for bit |
| Tests | `contact.rs`: a cone stops at a wall and never passes it, glances off and slides along it, a floor bounces nothing, a cone knocks a cone (momentum kept), apart they don't, a heavy thing barely moves. `tests/contacts.rs`: the car pushes a cone at 3 m/s toward a wall 0.75 m on (free, it would reach 7.5 m): its edge never past 6.9 m, it rests; the car pushes a cone into a second: the second goes on, never through each other, both rest |

**Not done:** a cone squeezed between the car and a wall (the car stops at the wall, the
cone is put outside the car, which can be inside the wall); cones tipping over; a person
walking round a stopped car.

**Checked live (19 Dec):** Ravensim alone, a cone and a walker ahead, the car at 2 m/s:
`/vehicle/sim/contacts` said PUSHED `cone_1` (impulse 2.4 N·s), then PERSON `walker_1`; a
move for the walker after was refused ("touched by the vehicle"). `pixi run course
s-course-walker`: PASS, no contact, every cone where it was put.

### Step 14 (plan): the rest of a robot's parts, for PQ6

Step 13 gave a robot its lidar, IMU and TF tree. A partner's robot still lacks three things
our car has. Each is small, but each is only proven by `pixi run robot`, a sim run.

| # | What | Where | Proven by |
|---|---|---|---|
| 14a | **GPS:** `sim_gps` in the robot's namespace when its URDF has a `<sensor type="gps">` (as `sim_imu` today), reading the namespaced `vehicle/sim/truth` | `vehicle.launch.py` (beside `sim_imu`), `urdf.rs` (`Robot::settings`: the GPS mount, as the IMU's) | `test_bodies.py` (the node is started only with a GPS sensor); `pixi run robot`: `sensors/gps/fix` in `/rover_1` |
| 14b | **`vehicle/odom`:** our car's comes from `sim_adapter` (`aav_sim_nodes`, from the wheels); a robot has only Ravensim's `vehicle/sim/odom`. Give a robot `vehicle/odom` (Twist in `base_link`, as `docs/interfaces.yaml` says) from its `DiffDrive`'s wheels, in its namespace | `vehicle.launch.py`; a small `sim-parts` step or `sim_adapter` with `physics: diff_drive` | `test_bodies.py`; `tools/body_run.py` `judge_parts` counts odom messages at 45 Hz or more |
| 14c | **The command under the namespace:** `/<ns>/control/sim/cmd_vel` as well as the global one, so two robots can be driven apart | `sim-node` `node.rs` (`twist_now`: a second subscription), `docs/join-the-world.md` level B | a test of `twist_now` with two sources; two rovers in one `pixi run robot`, each driven alone |
| 14d | **A partner's own URDF:** the contract (`docs/join-the-world.md` level B) checked against their robot: which `<sensor>`s, which links, which drive. Meshes as colliders if they need them | PQ6: **waits on a named team** (Ben) | CUJ 4 with their robot |

14a to 14c can be done before PQ6 is answered; 14d cannot.
