# RavenBody: a virtual vehicle's body kit

* **Author:** Ben Woodhead
* **Status:** Proposed (15 Dec). Not reviewed yet. Nothing new built.
* **Date:** 2026-12-15
* **Name:** RavenVirtual until 17 Dec (Ben: now RavenBody). Built in 0.7.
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
things this page settles: **one physics plugin interface**, **every sensor a component**, and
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
| Two ways to move a thing: `sim-core`'s car step, and `peer-core`'s `BodyPhysics` (walkers, cones) | a drone or Rapier would need a third |
| The actuator model is Python (`sim_adapter.py`), the car model Rust (`car-model`, `sim-core` feature `shared`) | two languages for one job; Rust first (16 Nov) |
| The IMU and GPS are components (`sensor_noise:=measured`, 6 Dec); the lidar, wheels, radar and cameras are not | a vehicle can't say "my lidar is noisier" |
| A partner's vehicle has no file and no written contract (physics PQ6 open) | another team can't join without reading our code |
| The physics design's contract (§9: `/robots/<name>/...` inside **our** Ravensim) came before P2P | since 14 Dec every vehicle owns its own body kit in its own domain |

---

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **One cut** | every virtual vehicle's stack talks to RavenBody only through the topics the real car's stack uses; `pixi run check virtual` and `pixi run check car` list the same topics |
| G2 | **One physics interface** | the car model, a walker, a still body and (later) Rapier and a drone all plug in behind it |
| G3 | **Gravity at rest** | a vehicle standing still reads +9.81 m/s² up on its IMU, within noise, in both noise profiles |
| G4 | **Every sensor a component** | IMU, GPS, lidar, wheels, radar, cameras: each a slot with model, mount error, rate, noise, seed |
| G5 | **Seeded** | the same seed gives the same noise (physics design G8, kept) |
| G6 | **Vehicle files** | our car and a URDF robot each start from one vehicle file |
| G7 | **A contract others can read** | `docs/join-the-world.md` (new) says what a vehicle must speak, at two levels |
| G8 | **The real car unchanged** | the stands model and every node on the Orin give today's output (physics design G9, kept) |

## Non-Goals

* **Renaming packages now.** Folders stay `ros/sim/`, packages `aav_simulator`, `aav_sim_models`
  (DQ1).
* **A general simulator for everyone.** Our car and named partners only (physics design).
* **Physics replacing the car model.** The car model moves the car in the plane: the MPC plans with it.
* **Rapier now.** It stays physics step 5, behind `physics:=false`.
* **Sharing physics between vehicles.** A pushed cone is pushed in one vehicle's world only (P2P non-goal).
* **Anything on the safety locks.**

---

## Critical User Journeys (CUJs)

### CUJ 1: A newcomer asks "what is a virtual car?"

They read the architecture page: "the real car = ego + spine; a virtual car = ego + RavenBody".
The picture above. They run `pixi run virtualcar` and `pixi run check virtual`: the same topic list
as the car's check.

### CUJ 2: A noisier lidar

A student copies `config/cars/virtual.yaml` to `noisy-lidar.yaml`, sets the lidar slot's
`noise: {range_white: 0.06}`, and runs `pixi run virtualcar car_file:=noisy-lidar.yaml sensor_noise:=measured`.
The league scores it beside the plain car.

### CUJ 3: The IMU at rest

`cargo test -p sim-core gravity_at_rest`: the car stands on flat ground for 10 s; the mean of
its IMU's z reading is 9.81 within three standard errors, under `plain` and `measured`.

### CUJ 4: A partner team's delivery robot (after PQ6)

They write a vehicle file: `body: {urdf: robot.urdf}`, `physics: diff_drive`, sensor slots read
from the URDF's `<sensor>` blocks. Their stack runs in its own domain on their laptop and
speaks the contract's level B topics. Their robot appears in our cars' lidar through P2P (level A).

### CUJ 5: A drone (after P2P DQ8)

A `drone` physics plugin (a point mass, path or twist in x, y, z). It joins as a P2P body of
kind `DRONE`; our cars' Ravensims draw it.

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

### 2. One physics interface

P2P's trait (`peer-core` `physics.rs`) moves a body that takes **no** command. A vehicle takes
one. So two traits, one built on the other:

```rust
/// peer-core (exists): a body its owner moves. Walker, Still.
pub trait BodyPhysics {
    fn step(&mut self, dt: Seconds) -> Option<State>;
}

/// peer-core (new): a vehicle, moved by its command.
pub trait VehiclePhysics {
    type Command;                         // CarCommand (speed, steering, accel) or Twist3
    fn command(&mut self, cmd: Self::Command);  // the newest; held until the next
    fn step(&mut self, dt: Seconds, ground: &dyn Ground) -> Truth;  // pose, twist, accel, contacts
}
// every VehiclePhysics is a BodyPhysics too (a blanket impl): it steps on its held command,
// so P2P sends a vehicle's body like any other.
```

| Plugin | Moves | Command | Where | When |
|---|---|---|---|---|
| `CarModel` | our car in the plane (the MPC's model: speed loop, dead times, steering motor, bicycle) | `CarCommand` | `sim-core`, from `car-model` | today (`TwistFollower`, `shared_car.rs`), behind the trait in step 2 |
| `Walker`, `Still` | people, cones | none | `peer-core` | built (P2P step 4) |
| `CarModel + Rapier` | + z, roll, pitch, bumps, pushes | `CarCommand` | `sim-core` feature `physics` | physics step 5 |
| `DiffDrive` | a partner's robot (CUJ 4) | `Twist3` | `sim-core` | with PQ6 |
| `Drone` | a point mass in x, y, z | `Twist3` | `sim-core` | with P2P DQ8 |

* `Ground` is `sim-core`'s `ground.rs` behind a small trait: the height and the normal under a point.
* `Truth` carries the acceleration, so the IMU component reads it, not a difference of poses.
* Gravity is `World::gravity`: one value, read by every plugin and every IMU (built 6 Dec).

### 3. The actuators in Rust

Today `sim_adapter.py` (Python) turns ego's command into a twist for `simulator`. The
`car-model` crate already holds the same maths in Rust (`sim-core` feature `shared`).

| Step | What |
|---|---|
| a | `simulator` subscribes `/control/sim/actuator_cmd` itself, behind `actuators:=rust` (a challenger) |
| b | its `/vehicle/odom`, `/vehicle/status`, `/vehicle/steering` checked equal to `sim_adapter`'s on the same commands (recorded) |
| c | the league, one run a leg, both; then the default; `sim_adapter` kept as `actuators:=python` until a `save/` tag strips it |

`spine:=true` and `esp32:=true` keep `sim_adapter`'s other inputs until step c.

### 4. Sensors as components

The physics design's §5 and §6 stand. What is built and what is left:

| Sensor | Slot in `virtual.yaml` | Noise model | Status |
|---|---|---|---|
| IMU | `imu` | white, bias once, walk, Gauss-Markov, mount error, gravity | ✅ step 1 (6 Dec), `sensor_noise:=measured` |
| GPS | `gps` (`neo_m9n.yaml`, `zed_f9r.yaml`) | drift, sky rays, multipath, dropout | ✅ step 2 (6 Dec) |
| lidar | **new** `lidar` | range white + dropout by range and angle | ⬜ physics step 3 |
| wheels | **new** `wheels` | encoder steps + slip by acceleration | ⬜ physics step 3 |
| radar | **new** `radar` | today's white noise, as a component | ⬜ step 4 here |
| cameras | **new** `cameras` | none yet (`aav_sim_cameras` draws them); mount and rate only | ⬜ step 4 here |

**Gravity, Ben's step 1.** Built already: `World::gravity` (9.8, `sim-core` `world.rs`), and
`sim-core` `tests/measured_imu.rs` checks +g up at rest under `measured`. Left: Ben's **9.81**
(DQ4), and the same at-rest test under `plain`. Changing the value changes `plain`'s saved
streams (`tests/plain_streams.rs`, `stands-core`'s), so they are saved again in that one commit,
which says why.

### 5. Vehicle files

The car file grows. `vehicle.yaml` stays the only place **our** car's measurements live.

```yaml
# config/cars/virtual.yaml (today's file, two new keys)
body: {vehicle: vehicle.yaml}       # ours; a partner: {urdf: path/robot.urdf}
physics: car_model                  # car_model | diff_drive | drone; Rapier: physics:=true
slots:
  imu:   {part: sim, component: {model: imu_yahboom, mount: imu_link, rate: 200, seed: 11}}
  lidar: {part: sim, component: {model: vlp16, mount: lidar_link, rate: 10, seed: 12}}  # vlp16.yaml: physics step 3, new
  # ... gps, wheels, radar, cameras
```

| Rule | Why |
|---|---|
| `real.yaml` may not carry `body:`, `physics:` or `component:` | the real car's body is the car (built: `component:` already refused) |
| a URDF's `<sensor>` blocks become slots; Gazebo's `<noise>` maps to our keys (physics §9) | partners bring what they have |
| a mount is a link in the body (ours: `vehicle.yaml`); `mount_error` moves the sensor, not the belief (physics PQ3) | tests a mis-measured mount |

### 6. The vehicle contract: two levels

The physics design's §9 put a partner's robot inside **our** Ravensim, under `/robots/<name>/`.
Since P2P, each vehicle owns its body kit in its **own** domain, so the contract is simpler.

| Level | A vehicle does | Speaks | Written in |
|---|---|---|---|
| **A: join the world** | brings its own physics (or is real); shows its body to others | `WorldBodies` on domain 101 (P2P contract 1); the same datum | P2P §1 |
| **B: drive in RavenBody** | runs its stack on our body kit, in its own private domain | the same names our car uses: `/sensors/<sensor>/...`, `/vehicle/odom`, `/clock`, TF `odom → base_link`; command in on `/control/sim/actuator_cmd` (Ackermann) or `/vehicle/sim/cmd_vel` (a twist, for `diff_drive` and `drone`) | `docs/join-the-world.md` (new) |

* Level B uses **our** topic names in **their** domain, so no `/robots/` area is needed
  (`tools/tests/test_topic_areas.py` unchanged). The physics design's §9 is replaced by this.
* `contract: 1` stays on the P2P body; a change bumps it.
* Never domain 42; level B runs through `tools/ros.sh --local`.

### 7. Safety

| Rule | How |
|---|---|
| The safety locks are never part of RavenBody | they sit in the stack above ego's output, the same on both cars |
| The real car never runs RavenBody | `car.launch.py` starts none of it; the stands model (`stands_twin`) keeps naming `NoiseProfile::Plain` |
| `/system/source` says SIM | every RavenBody sensor announces SIM; the real car's `aav_io_mux` refuses it |
| G8 | each step's tests compare the stands model's streams to the saved ones |

---

## Alternatives Considered

| Alternative | Why not |
|---|---|
| One trait for bodies and vehicles (a command for everyone, `()` for walkers) | walkers would carry a fake command; two small traits read better |
| Rapier moves our car too | the car model is measured and is the MPC's model (physics non-goal) |
| Keep `sim_adapter` in Python | Rust first (16 Nov); the maths already exists in `car-model` |
| A new vehicle file beside the car file | two files to keep in step; the car file already holds slots |
| Keep `/robots/<name>/` (physics §9) | one shared Ravensim is gone since P2P; our own names in their domain is less to learn |
| Rename the packages now (`aav_virtual`) | churn in every launch file and test while TODO 21 cleans the docs; names in docs first |

---

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| 9.81 breaks saved streams | saved again in one commit, with the reason; the stands model's too |
| The Rust actuators drive differently | step 3b compares them on recorded commands before the league |
| A partner's URDF is huge | shapes over 500 triangles become boxes (physics §3) |
| "RavenBody" and "Ravensim" both in docs for a while | TODO 21's sweep renames the part; "Ravensim" stays as the program's name until DQ1 changes |
| Cameras as components promise noise we don't have | their slot holds mount and rate only; noise is Future |

---

## Open questions

Numbered DQ1-DQ9, apart from the design doc's Q1-Q34. Each has a recommended answer.

| # | Question | Options | Recommended |
|---|---|---|---|
| DQ1 | Rename packages to match RavenBody? | a) now; b) **docs now, packages later if ever** | **b**: the program keeps the name Ravensim; the part is RavenBody |
| DQ2 | Where does `VehiclePhysics` live? | a) **`peer-core`, beside `BodyPhysics`**; b) `sim-core`; c) a new crate | **a**: P2P already sends bodies from there; `sim-core` implements it |
| DQ3 | One trait or two? | a) one; b) **two: `VehiclePhysics` takes a command and is also a `BodyPhysics`** | **b** |
| DQ4 | Gravity: 9.8 or 9.81? | a) 9.8 (SDF's default); b) **9.81 (Ben)**; c) 9.806 (Ottawa) | **b**: Ben's number; the gap to Ottawa's is far under the IMU's noise |
| DQ5 | When does `measured` become the default? | keep physics PQ4 | **after the real IMU's 10 minutes (physics step 0) and a league run with every leg reached** |
| DQ6 | The actuators in Rust | a) keep Python; b) **`simulator` reads ego's command, a challenger first** | **b** |
| DQ7 | Vehicle file | a) **the car file grows `body:` and `physics:`**; b) a new file | **a** |
| DQ8 | The contract for partners | a) physics §9's `/robots/<name>/`; b) **two levels: P2P bodies (A), our names in their own domain (B)** | **b**; write `docs/join-the-world.md` now, build URDF import when a team is named (PQ6) |
| DQ9 | RavenState: a package or topic? | a) a `/state` topic; b) **a word only** | **b**: the belief is already the stack's topics; a word for the architecture pages (TODO 21) |

---

## Detailed Implementation Plan

Each step merges alone and keeps the real car's output the same (G8). Run `tools/test.sh`;
steps that touch launch files: `pixi run test`.

| Step | What | Files | Done when |
|---|---|---|---|
| 0 | The name in the docs: RavenSim → RavenBody; RavenState in the glossary | `docs/how-it-fits.md`, `docs/naming.md`, `docs/features.md` | TODO 21 picks up the rest |
| 1 | **Gravity 9.81**; at-rest test under `plain` and `measured`; saved streams again | `sim-core/src/world.rs`, `tests/measured_imu.rs`, `tests/plain_streams.rs`, `stands-core` tests | CUJ 3 passes |
| 2 | `VehiclePhysics` + `Ground`; `TwistFollower` and the shared car behind it | `peer-core/src/physics.rs`, `sim-core/src/car.rs`, `shared_car.rs`, `ground.rs` | `plain_streams.rs` equal, bit for bit |
| 3 | Actuators in Rust, `actuators:=rust` (§3) | `sim-node/src/main.rs`, `ravensim.launch.py`, `docs/interfaces.yaml` | 3b's comparison; league, then the default |
| 4 | Lidar, wheels (physics step 3), radar and cameras as slots | `sim-core/src/sensors/`, `config/cars/virtual.yaml`, `car_file.py`, `config/sensors/` | CUJ 2 |
| 5 | `body:` and `physics:` in the car file | `car_file.py`, `parts-core` `slots.rs` | `real.yaml` refuses them; our car starts from `body: {vehicle: vehicle.yaml}` |
| 6 | `docs/join-the-world.md`: levels A and B | the page; `docs/interfaces.yaml` notes | a reader can list what to speak without our code |
| 7 | URDF import, `diff_drive` (after PQ6) | `sim-core/src/world.rs` (`urdf-rs`, licence checked), `docs/acknowledgements.md` | CUJ 4 with the partner's robot |
| 8 | Rapier (physics step 5), `drone` (P2P DQ8) | as their designs say | their gates |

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
| New, marked new | `VehiclePhysics`, `Ground`, `actuators:=`, `body:`, `physics:` keys, `docs/join-the-world.md`, the lidar/wheels/radar/cameras slots |
| Replaces | the physics design's §9 `/robots/<name>/` contract (says so in §6) |
