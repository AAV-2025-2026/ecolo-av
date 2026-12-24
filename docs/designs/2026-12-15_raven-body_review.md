# Review: RavenBody

* **Design:** [2026-12-15_raven-body.md](2026-12-15_raven-body.md)
* **Date:** 2026-12-17
* **How:** EGM review: two reviewers in fresh contexts (design and scope; implementation
  readiness and codebase accuracy), then the author's pass applying the fixes
* **Verdict before the fixes:** not ready. One blocker (a `CarModel` trait already exists and
  the design didn't say so); steps 2-4 left real choices to the builder.
* **Verdict after the fixes:** steps 1, 3 and 5 ready to build; step 4 ready once physics
  step 3's slots are written; step 2 deferred until a second vehicle kind has a user.

## The short version

| | |
|---|---|
| What holds | The cut at ego ("virtual car = ego + RavenBody"); our names in their own domain instead of `/robots/<name>/`; package names kept (DQ1); the actuators to Rust as a challenger with a `save/` tag; bit-for-bit `plain` streams as the guard; `real.yaml` refusing sim keys |
| What broke | A new `VehiclePhysics` trait beside an existing `CarModel` trait; a blanket impl that can't compile; the trait in the wrong crate; `sim_adapter`'s duties half-listed; an internal topic offered as a partner contract; gravity changing the Orin's output |
| Biggest change | **No new trait**: the existing `CarModel` stays the vehicle interface; a `Vehicle` enum when `DiffDrive` or `Drone` has a user |

## 🔴 Blocker

| # | Finding | From | Fix in the design |
|---|---|---|---|
| R1 | `sim-core/src/car.rs` already has `pub trait CarModel` (`step`, `state`, `reset`, `hold`, `pin`, `actuators`), implemented by `TwistFollower`, `ActuatorCar`, `SharedCar`; the design named a plugin `CarModel` too and didn't say what happens to it | readiness | §2 rewritten: that trait **is** the vehicle interface; no new one now |

## 🟡 Major

| # | Finding | Fix in the design |
|---|---|---|
| M1 | The blanket `BodyPhysics for VehiclePhysics` has no ground to pass, and P2P already sends the car's pose from Ravensim (`world_link`): the car could be stepped twice | no blanket impl; Ravensim sends the car's pose as today |
| M2 | Vehicle physics in `peer-core` (no dependencies, about sharing bodies) | it stays in `sim-core` (DQ2 changed) |
| M3 | A trait with one user; an associated `Command` can't be `dyn` | step 2 deferred; a `Vehicle` enum later (DQ3 changed) |
| M4 | `Ground` is already a struct (wheel heights against the scene, `Blocked`); `CarCommand` and `Truth` undefined | the existing `Ground` and `sim_core::car::Command` named; no `Truth` type |
| M5 | Step 3 missed `/vehicle/throttle`, `/brake`, `/wheels`, `/system/source` = SIM, the jacks, the 0.2 s stale stop | a duty table; `actuators:=rust` never starts `sim_adapter` too |
| M6 | "Checked equal" can't hold: spine-core's f32 speed loop matches Python to 1e-3 | 1e-3 per topic, a fixture, the test `actuators_match_python` |
| M7 | `sim-node` has no `car-model` dependency; `Cargo.lock`, `node.rs` missing; no model chosen | files listed; `SharedCar` (the MPC's own model) |
| M8 | `/vehicle/sim/cmd_vel` is an internal plain `Twist`, no stamp, no stale rule | level B's twist is a new `/control/sim/cmd_vel`, `TwistStamped`, stale after 0.2 s (DQ11) |
| M9 | G1's "the same topic list" can't hold: the real car has `/control/car/*`, the virtual `/clock` and `/vehicle/sim/*` | "every topic the stack above ego subscribes, same type, under both"; `check virtual` passes |
| M10 | 9.81 changes the stands model's output on the Orin, against G8 | the stands model keeps 9.8 (DQ10) |
| M11 | Slots under-specified: `allowed`, `switch`, `launch`, `topics`; radar's noise is Python `sim_radar.py`; `slots.rs`'s test list; the wheels wait on the encoder count | §4 and step 4's files say so |
| M12 | Step 4's done-when was a league score | named tests |
| M13 | No test `gravity_at_rest`; three standard errors undefined under `plain` | today's `at_rest_it_reads_g_up_within_its_noise`; new `at_rest_plain_reads_g_up` within 1e-6 |
| M14 | Step 1 missed other 9.8s: `sim-node` docstring, `aav_simulator` README, a `sim.rs` comment | listed |
| M15 | Cameras: no path from a slot to `aav_sim_cameras` (its own Cargo workspace) | cameras out of step 4; their own later step 9 |

## 🟢 Nits

| # | Finding | Fix |
|---|---|---|
| N1 | DQ4 lacked 9.80665, the value robot_localization removes | listed; Ben's 9.81 kept |
| N2 | The IMU's lever arm is in `sim.rs` already | the body's acceleration in, the lever arm stays |
| N3 | A URDF with two sensors of one kind | refused at import, with a message |
| N4 | The header said "17 Dec" and nothing built; how-it-fits says RavenBody since 14 Dec | header fixed; step 0 partly done |
| N5 | URDF import in `world.rs` (the SDF loader) | its own `urdf.rs` |
| N6 | The node's `wheel_noise`, `wheel_slip` | the wheels slot replaces them |
| N7 | Step 5's tests unnamed | `test_car_file.py`, `slots.rs` |
| N8 | One reviewer said `check virtual` isn't a profile | wrong: it is (`check_graph.py` `PROFILES`); dropped |

## Confirmed by the reviewers

`peer-core` `BodyPhysics`, `Walker`, `Still`; `world.rs` `GRAVITY = 9.8` and `World::gravity`;
`tests/measured_imu.rs` at 3 standard errors; both `plain_streams.rs`; `NoiseProfile::Plain`;
`TwistFollower`, `SharedCar`; `car-model`'s `SpeedLoop` from spine-core; `slots.rs` already
refuses `component:` on a real car; the sensor files, `virtual.yaml`, `real.yaml`, `car_file.py`;
`sim_adapter` publishes `/vehicle/status`, `/vehicle/steering`, reads `/control/sim/actuator_cmd`.

## Questions for Ben

Applied as recommended; say if you want otherwise.

| # | Question | Recommended |
|---|---|---|
| DQ3 | A new vehicle trait now, or when `DiffDrive`/`Drone` has a user? | **when it has a user** |
| DQ2 | Where vehicle physics lives | **`sim-core`** |
| DQ4 | Gravity 9.81 or 9.80665 (the EKF's)? | **9.81** as you said; 9.80665 if you want the EKF's exact value |
| DQ10 | Does the stands model follow? | **no**, it keeps 9.8 |
| DQ8 | `join-the-world.md` before a partner is named? | **level A only**; level B with PQ6 |
| DQ11 | Level B's twist: a new `/control/sim/cmd_vel`? | **yes** |

EGM's one re-audit has not been used: a further change gets a fresh review.
