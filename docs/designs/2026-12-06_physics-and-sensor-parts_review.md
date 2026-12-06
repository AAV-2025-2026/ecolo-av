# Review: physics and sensor parts (6 Dec)

* **Design:** [2026-12-06_physics-and-sensor-parts.md](2026-12-06_physics-and-sensor-parts.md)
* **Reviewers:** four fresh EGM reviewers, each given only the design and the repository:
  zoom-out (simplicity and scope), design (architecture), implementation readiness, codebase details.
* **Verdict before fixes:** revise. 6 blockers, 20 majors, about 25 minors.
* **After fixes:** every blocker and major is fixed in the design, or handed to Ben as an open question (PQ5, PQ8).

---

## Blockers

| # | From | Finding | Fixed how |
|---|---|---|---|
| B1 | design | **The planar pin teleports the chassis.** Setting x, y, yaw after each Rapier step: Rapier never sees the car move, so a cone is overlapped and thrown out, not pushed; impulses mean nothing | section 1: a kinematic **position-based carrier** follows the car model; the chassis hangs on a joint free only in z, roll, pitch. Contacts get real pushes. The pin is in Alternatives |
| B2 | design, readiness, codebase | **Seeds contradict `plain` bit-for-bit.** Today the streams fork in a fixed order (imu, gps, lidar, radar, wheels, `sim.rs` 442-447); "fork order by slot name" and per-rate scaling change every stream, the stands model's too | section 5: `plain` keeps today's code path, fork order and 50 Hz; only `measured` uses per-component seeds, `splitmix(run_seed ^ fnv1a(slot) ^ seed)` |
| B3 | design, readiness, codebase | **The stands model guarded on the IMU only.** `sim_imu`, `sim_gps`, `lidar_merge` (`LidarSpec::ROOF`), `car_file.py` and `parts-core` all run on the real car; `stands_twin.rs` (not `stands-core`) builds the `Simulator` | section 10: a G9 table, one row per node the real car runs, each with its test; the settings builder moves into `stands-core`; `LidarSpec.dropout` `None` draws nothing; `sim_imu`/`sim_gps` unchanged without `model_file`; G9 now says "behaviour unchanged" |
| B4 | readiness | **`/vehicle/sim/contacts` has no type** | section 4: `aav_interfaces/msg/Contact.msg`, `Contacts.msg`, fields, units, frame, QoS, when it is sent |
| B5 | codebase | **CUJ 3 (a second lidar) has no support:** `Settings` has one lidar, one mount; a car file's `mount:` never reaches TF (it comes from `vehicle.yaml`) | PQ3 changed: mounts are always `vehicle.yaml`'s; a virtual car may add a **mount error** (the stack doesn't know). CUJ 3 is now "a lidar lower than the stack thinks". A second lidar and imagined cars: Future |
| B6 | readiness | precedence and the parameter writer unclear (`car_file.py` or `ravensim.launch.py`) | section 5: a "which number wins" table; `car_file.py` `sensor_params()`, called by `ravensim.launch.py`; parameter names listed |

## Majors

| # | From | Finding | Fixed how |
|---|---|---|---|
| M1 | zoom-out | Rapier is heavy for what G6 needs: springs in `ground.rs` give the bump; `Output::Hit` gives the hits | **For Ben (PQ5).** Rapier kept, as agreed 5 Dec; the springs are written down as the reviewer's pick and the fallback |
| M2 | zoom-out | Step 6 (URDF, contract) has no named user | step 6 starts only once PQ6 names a partner team |
| M3 | zoom-out | Step 4 (the car editor) does what copying a file does | **For Ben (PQ8).** Kept, as agreed 5 Dec; smaller (no bodies, no new sensors) |
| M4 | zoom-out, codebase | Hits are only a log line, and scoring them sat inside the Rapier step | new **step 1b**: `Output::Hit` on `/vehicle/sim/contacts`, a "hits" score in `scorecard.py`, `drive_metrics.py`, `controller_compare.py`; `record.sh` records it |
| M5 | design | Pinned velocity gives no squat, dive or lean | section 1: a force at the centre of mass, mass × the car model's acceleration; a braking test |
| M6 | design | Mac and Linux maths differ (`ln`, `sin_cos`); `enhanced-determinism` covers Rapier only | the noise's maths through `libm`; G8 now: bit-for-bit on one machine type, noise streams bit-for-bit across; a hash test on Linux CI and the Mac nightly |
| M7 | design | CUJ 7: same seed ≠ same drive (DDS timing) | CUJ 7 and G8 claim the same **noise**; open-loop replay is Future; a Non-goal says so |
| M8 | design | The contract lacks domain, discovery, frames, TF, QoS, rates, odometry, version; robots invisible to other cars | section 9: rows for each; the world sim copies robots into the other Ravensims |
| M9 | design | "Blocked" undefined for bodies; checked after the move; two truths for kerbs | section 1: check the proposed pose; `blocked_mass` 50 kg; `ground.rs`'s `max_step` is the one kerb rule |
| M10 | readiness | `plain` per reading against model densities | section 5: `plain` stays per reading at 50 Hz; densities converted by `sigma / sqrt(dt)` |
| M11 | readiness, codebase | `sim.launch.py` missing (`PART_FALLBACK`, `CAR_FILE_SWITCHES`); where `sim_imu` starts; `KEEPER_SLOTS` | step 1 table: `sim.launch.py`, `part_imu.launch.py` included by `ravensim.launch.py`, `KEEPER_SLOTS` gains `imu` |
| M12 | readiness | Test tolerances ("3 sigma", "Allan slope") undefined | step 1: bias start 0, 3 standard errors; slope 0.4-0.6 |
| M13 | readiness | GPS model undefined (rays, jumps, hold, covariance, status) | section 6: every number and rule; hysteresis; `STATUS_NO_FIX` (-1); no `fix_velocity` without a fix; `gps_ublox.yaml`'s keys |
| M14 | readiness, codebase | Lidar dropout: "dark" needs reflectivity; the cast has no normal; `slip_per_accel` units; `wheel_ticks_per_rev` duplicates `encoder_counts_per_rev` | "dark" dropped (Non-goal); `scene.rs` returns the normal; units given; the existing key reused |
| M15 | readiness, codebase | Step 4: `cargo test` can't run `car_file.py`; no page path; web-app doesn't parse car files | a Python fixture test; `web/index.html`; web-app uses `parts-core`'s `slots_from_yaml` |
| M16 | readiness | Step 5: `suspension:` keys, bump world, cone mass, feature in the build, `tools/test.sh` | section 3's YAML; `tools/proving_ground.py` bump; `world.rs` reads `<inertial><mass>`; feature compiled in, switch at run time; `tools/test.sh` runs it |
| M17 | readiness | Step 6: Gazebo `<noise>` mapping, who publishes | section 9: the mapping (white, bias once, Gauss-Markov added to our IMU model); `simulator` publishes |
| M18 | codebase | `gps_part:=world` leaves Ravensim's 0.5 m noise on | step 2: `world` turns it off too |
| M19 | codebase | `/system/parts` needs a message field | step 1: `PartSlot.msg` `string component`; `parts-node`'s builder |
| M20 | design | Dynamic loading of colliders breaks determinism; kinematic-kinematic contacts off by default | sorted id order, each 10 m; a repeat test; those contacts and force events turned on |

## Minors (taken)

* The every-4th-step interpolation removed (zoom-out); the `kind: ground | air` field dropped (PQ1: names don't assume the ground).
* Gravity: one value in `World`, no SDF parsing (zoom-out); no world sets `<gravity>` today (codebase).
* The GPS's multipath lands after the drift, in the same step (zoom-out).
* Step 3 split: the lidar's half needs nothing; the wheels' waits on the hardware lead (zoom-out).
* The overview's picture no longer says physics moves people and cars (zoom-out).
* G10 added: the league shows `plain` against `measured` (zoom-out).
* `mount_error` belongs to the install, so it moved from the model file to the component (design).
* G1 judged at 1 s and 10 s, not 100 s (design).
* The cost budget is an average over steps without a lidar cast (codebase).
* New parameters get range checks in `node.rs` (codebase); `Mover`s reused as kinematic bodies (codebase).
* `sim_imu`'s `gyro_bias` is on z only (codebase); `vendor/gazebo` needs `pixi run get vendor` (codebase).
* Step 0: `rosbag2_py`, the tau range, the test stream's length and seed (readiness); `save/` tags named for steps 1 and 5.

## Left for Ben

| # | Question |
|---|---|
| PQ5 | Rapier (agreed 5 Dec) or springs in `ground.rs` (the simplicity reviewer's pick)? |
| PQ8 | Build the car editor, or copy and edit a car file by hand? |
| PQ6 | Which partner team first? Step 6 waits on it |
| PQ1-PQ4, PQ7 | decided by recommendation; flagged in the design |
