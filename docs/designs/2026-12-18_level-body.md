# The level body: the lidar levelled as the body tilts

* **Author:** Ben Woodhead
* **Status:** Proposed (18 Dec), revised after its [review](2026-12-18_level-body_review.md)
  and Ben's notes (18 Dec: the pivots, the delay, each reading at its own stamp)
* **Date:** 2026-12-18
* **TODO:** 0.7 item 5c
* **Builds on:** [the body on springs](../vehicle-model.md#the-body-on-springs),
  [IMU noise (T6.5)](../imu-noise.md), [one voxel map](2026-12-14_one-voxel-map.md),
  [the web screens](2026-11-27_web-screens.md)

---

## Overview

Ben, 18 Dec: *"I know we have to account for the cars movement in sensors ... we need to
counter too to get flat readings? since we have spring and noise all effecting the lidar"*.

The body tilts on its springs: braking dips the nose, a turn leans it out. The lidar rides
the body, so its picture of the road tilts too. On 16 Dec the lidar pitched on braking and
saw the road as an obstacle: a **false ground ring**.

This design measures the tilt with the IMU and takes it out of the lidar's picture:

```text
 /sensors/imu/data ──┐
                     ├─► level_body ──► /tf  base_link → body → body_lidar   (each IMU value)
 /localization/      │      │      └──► /localization/level_body/status       (5 Hz)
  odom/local ────────┘      │                 │                   │
                            │                 ▼                   ▼
 vehicle.yaml: the springs, │   the body panel (0.8)      the watchdog: WARN only
 the pivots, the delays ────┘
                                     /tf ──► voxel_map (level_body:=true): each cloud
                                             levelled with the tilt at its own stamp,
                                             and deskewed (deskew:=true)
```

| Part | What it is |
|---|---|
| `level_body` | a new Rust node (`aav_level_body`): the body's tilt from the IMU, the masts from the springs, the frames, the IMU's self-check |
| the `body` frames | `base_link → body` (the body's sway) and `body → body_lidar` (the lidar's mast): **leaf frames**, the URDF unchanged |
| `voxel_map` | the costmap's lidar reader: with `level_body:=true` its lidar mount rides `body_lidar` at each cloud's stamp; `deskew:=true` moves each point to the stamp |
| the body panel | **0.8**: the body panel of each place's Watch screen ([Places home](2026-12-18_places-home.md)); 0.7 publishes everything it needs on the status topic |
| `car-fit` | a Rust crate, no ROS: Betsi's Allan maths and `fit_springs`, ported |

---

## Glossary

| Word | Means |
|---|---|
| **tilt** | the IMU's roll and pitch against gravity: the sway and the road's slope together |
| **sway** | how far the body has turned off its rest on the springs: what we take out |
| **slope** | the road's own roll and pitch under the car: kept, so `base_link` stays on the road (REP-105) |
| **prediction** | what `car-model`'s springs give for the odometry's speed and turn |
| **new value** | an IMU message whose six numbers differ from the last one's (the module repeats each value about 4 times at 200 Hz) |
| **still** | wheel speed under 0.02 m/s and the EKF's turn under 0.01 rad/s, for a whole window |

---

## Background

| Fact | Where | So |
|---|---|---|
| The lidar and the IMU sit on one top disc, on a mast | `vehicle.yaml` `imu_link`, `lidar_link`, `body_springs: mounts:` | the IMU feels the body and the mast together |
| The lidar's nodes read a fixed mount from parameters, not tf | `voxels`, `lidar_scan`, `voxel_map`, `ndt`: `lidar_xyz`, `lidar_rpy` | a tf frame alone changes nothing for them: a reader must be told |
| The stop zone reads `/sensors/lidar/scan` and `/perception/voxels/cubes` | `docs/interfaces.yaml` | `lidar_scan` and `voxels` must not change: a safety lock never depends on the new parts |
| The costmap reads `voxel_map`'s cubes; no lock does | `docs/interfaces.yaml` `/perception/voxel_map/cubes` | `voxel_map` is the reader to level. It keeps 2 s of odometry already |
| The EKFs run `two_d_mode` and use only the IMU's yaw rate | `ekf_local.yaml`, `ekf_global.yaml` | `base_link` in tf never tilts; the IMU's frame can stay where it is |
| `ndt` solves x, y and yaw only, the lidar's rpy fixed | `aav_ndt` `ndt-core` README | braking's pitch biases it: the next reader after `voxel_map` |
| The module zeroes gyro z below 0.3 °/s, and x and y's bias when still | [imu-noise.md](../imu-noise.md#the-module-as-it-really-is) | yaw from the EKF; the self-check's baselines are the module as found |
| A 10.000 Hz line, 0.055 m/s² on ax and ay | [imu-noise.md](../imu-noise.md#a-10-hz-disturbance-source-unknown) | 0.3° of ripple in the accelerometer's tilt. **It sits near the mast's guessed 8 Hz**: a mast there would amplify it |
| Ravensim's IMU has no lever arm for the body's own turning | `sim-core` `sim.rs` `fn imu` | the filter's hardest case is missing in the simulator: added first (step 3) |
| Ravensim's lidar has no sweep | `sim-core` `lidar.rs` | deskew is tested on synthetic clouds and real bags only |
| Every spring number is a guess | `vehicle.yaml` `body_springs:` (UNMEASURED) | the prediction is used only where nothing is measured |

---

## The springs as a control system

Each axis is a **second-order system with a delay**, from its push u (m/s²) to its angle:

```text
            gain · ω²
 G(s) = ─────────────────── · e^(−τ s)        ω = 2π × frequency
         s² + 2ζω s + ω²
```

| Axis | u, the push | gain (steady angle per m/s²) | τ, the delay |
|---|---|---|---|
| pitch θ (+ nose down) | forward acceleration a | −h / (r² ω²) | `body_springs: pitch: delay` |
| roll φ (+ left side up) | speed × yaw rate | h / (r² ω²) | `body_springs: roll: delay` |
| heave z | the ground's rise | 0 (it only lags) | `body_springs: heave: delay` |
| a mast's swing δ | −θ'' − a / L (roll: −φ'' + a_y / L) | 1 / (L ω_m²) | none: it rides the body |

The mast is **another second-order system on top of the body**. τ is the time from the push
to the body answering (the tyres, the bushings): a `vehicle.yaml` number, GUESS (0.05 s)
until `car-fit` fits it from a recorded hard stop (step 9). `car-model` adds τ as a delay
line on the push; 0 is today's model.

---

## The pivots

The body does not turn about `base_link` (the ground under the rear axle).

| Motion | Turns about | `vehicle.yaml` | Today |
|---|---|---|---|
| pitch | the **pitch centre** (x_p, z_p), roughly between the axles | `body_springs: pitch_centre: {x, z}` | x 0.78, z 0.30: GUESS |
| roll | the **roll axis**, z_r above the ground, along x | `body_springs: roll_axis: {z}` | 0.25: GUESS |

**A turn about another point is the same turn about `base_link`, plus a shift.** For a
pivot c and a rotation R:

```text
 p_base = R (p_body − c) + c + heave ẑ
        = R p_body + (c − R c + heave ẑ)
          ▲          ▲
          │          └─ the shift: the transform's translation
          └─ the same turn as about base_link: its rotation
```

Roll about (0, 0, z_r) first, then pitch about (x_p, 0, z_p). Ravensim's springs turn about
the same points (they turn about the centre of mass today). The pivots are fitted later from
the accelerometer's lever arm in a hard stop (the IMU's forward acceleration against its
pitch acceleration); `fit_springs` reads only rates today.

---

## Decisions

| # | Decision | Why |
|---|---|---|
| D1 | **The IMU measures the body.** A small Kalman filter per axis (angle and gyro bias): the gyro predicts at each new value, gravity corrects | two 2-state filters, tested by hand; a full quaternion EKF buys nothing at a few degrees |
| D2 | **The springs predict only what isn't measured**: each mast's swing; the tilt between IMU values (a reading after the newest IMU value); and the simulator's ride | their numbers are guesses; the gyro is measured (Ben, 18 Dec) |
| D3 | **The body = the IMU's tilt less its own mast's predicted swing.** The lidar = the body plus the lidar's mast's predicted swing | the IMU and the lidar sit on one disc: the two masts nearly cancel, as they should |
| D4 | **The noise from `imu_yahboom.yaml`**: Q from the gyro's operational density and bias walk; R from the accelerometer's density, the 10 Hz line's size and the odometry's acceleration error | measured numbers (T6.5); the EKFs' `imu.yaml` unchanged |
| D5 | **The push subtracted**: each odometry step's Δv/Δt and mean v·r from `/localization/odom/local`, set against the IMU's mean force over that same step, `odom_lag` back (0.08 s, the EKF's speed behind its stamp), and gravity's angle against the filter's mean angle then; both low-passed alike (18 Dec: unmatched, the stop read 45 % high; 19 Dec: the force held back `odom_lag` alone, sample by sample, still left the push 0.02 s late, about 8 % on the peak); the lever arms of the yaw (ṙ, r²) **and of the body's own turning** (q̇ and ṗ × the IMU's height above the pivot) | braking's start turns the body at about 4.6 rad/s²: 4 m/s² at the IMU, 0.4 rad of false tilt if left in (review H2) |
| D6 | **No correction while it can't be trusted**: \|q̇\| or \|ṗ\| over 2 rad/s², the odometry's jerk over 5 m/s³, or the specific force off g by over 1.5 m/s². The gyro carries on alone | a stop's start, a kerb, a pothole |
| D7 | **Yaw from the EKF**: r in the Euler rates is the EKF's | the module zeroes slow yaw rates |
| D8 | **Sway = tilt − slope.** The slope is a 4 s low-pass of the tilt, updated only while steady (\|a\| < 0.3 m/s², \|v r\| < 0.3 m/s²) | a hill is not a dipped nose; no guessed spring decides it (D2) |
| D9 | **The sway is capped**: 3° (pitch and roll), and never over twice the prediction plus 1° | a filter fault can't turn the lidar far (review H1) |
| D10 | **Leaf frames**: `base_link → body` (the sway about the pivots, heave 0) and `body → body_lidar` (the lidar's mast), on `/tf`, stamped with each new IMU value's stamp less the IMU's lag (D12). The URDF and every sensor link are unchanged | nothing on `/tf_static` clashes; the EKFs, navsat_transform, the cameras see today's tree |
| D11 | **Stale** (no new IMU value for 0.2 s, or odometry for 0.5 s): the frames ease to level over 0.5 s, stamped with the node's clock, and keep coming; status STALE | a reader never blocks; level is today's answer |
| D12 | **Each reading at its own stamp.** The tilt is stamped at the IMU's stamp less its lag: the module's 20 Hz low-pass (about 8 ms of group delay) and the serial link, `body_springs: imu_lag` (GUESS 0.015 s). A reader keeps 1 s of the frames and interpolates at its reading's stamp; past the newest, the newest plus the prediction's change since | at 8 Hz a mast swings in 125 ms: the newest tilt can be half a swing out (review H4) |
| D13 | **The reader: `voxel_map` only** (`level_body:=true`): its mount rides `body_lidar` at the cloud's stamp | the costmap's source in the simulator, and no safety lock reads it |
| D14 | **Not changed**: `lidar_scan`, `voxels` (the stop zone reads both), the stop zone, the watchdog's lock, the EKFs, `ndt` (the next reader, after the scores), the cameras | the safety locks never depend on the new parts |
| D15 | **Deskew in `voxel_map`** (`deskew:=true`): a per-point `time` (float32 s) or `t` (uint32 ns) from the stamp; the car's planar motion from the odometry it keeps; each point into `base_link` at the stamp. No time field: as it is, once said in the log | `voxel_map` has the odometry already; the lidar group feeds the stop zone, so it stays as it is |
| D16 | **Ravensim's IMU gets the body's lever arm** (step 3): with `body_springs:=true`, the IMU's point acceleration from its sprung position, not only the plane's | else the simulator can't test D5 (review H3) |
| D17 | **The self-check while standing**: each still window (30 s, cut at 60 s): gx and gy's mean (the module zeroes their bias when still: a mean off 0 by over 0.005 rad/s says its still filter stopped), each axis's spread against the first window of the run and against `measured.as_found`, the 10 Hz line's size (Goertzel), and the window's Allan curve | the module as the car runs it (review M11). The Allan curve shows only short taus: white noise and the line's hump |
| D18 | **A warning only**: WARN on the status; the watchdog's `status_level_body` (`stop: false`), added only with `level_body:=true` | news, not a stop; no stale input when it is off (review M12) |
| D19 | **The status carries everything a screen needs**: pitch, roll and yaw, measured, predicted and the difference; **the last step response against the model**; the 10 Hz line's size; the self-check's state; the Allan curve. The screen itself is **0.8**: the body panel of each place's Watch screen ([Places home](2026-12-18_places-home.md); Ben, 18 Dec: moved out of 0.7) | so the car can check the springs and the mast against the line (Ben, 18 Dec) |
| D20 | **`car-fit`**: a Rust crate, no ROS, beside `car-model`: `allan` (Betsi's `allan_core.py`) and `springs` (`fit_springs.py`), matched to the Python by shared vectors (1e-9), Betsi's 12 tests ported; `level_body` uses its Allan maths live | Ben asked for it (TODO 5c); one place for "fit the car from data" |
| D21 | **The Python stays** until a Rust tool reads a bag and writes `allan.py`'s report, YAML and picture; then it goes, with a `save/` tag | the maths can match before the tool does |
| D22 | **Switches**: `level_body:=false`, `deskew:=false` by default (`sim.launch.py`, `car.launch.py`, `navigation.launch.py`). Off: no node, no frames, `voxel_map` as today | a challenger beside today's default (CLAUDE.md) |

---

## How the filter works

At each new IMU value (`dt` between new values):

| Step | Roll φ | Pitch θ |
|---|---|---|
| The rates (base_link's axes) | φ̇ = p + (q sin φ + r cos φ) tan θ | θ̇ = q cos φ − r sin φ |
| Predict | angle += (rate − bias) dt; P += Q dt | the same |
| The push out | f_y − (v r + ṙ x_i) + ṗ (z_i − z_r) | f_x − (a − r² x_i) − q̇ (z_i − z_p) |
| Gravity's angle | φ_m = atan2(f_y′, f_z) | θ_m = atan2(−f_x′, √(f_y′² + f_z²)) |
| Correct (unless D6) | K = P Hᵀ / (H P Hᵀ + R) | the same |

p, q, f: the reading turned into `base_link`'s axes by the IMU's mount (`vehicle.yaml`
`imu_link` `rpy`); (x_i, z_i) the IMU's place. r and v: the EKF's. Pitch + nose down, roll
+ left side up (REP-103).

| Number | From | About |
|---|---|---|
| Q, angle | (`gyro_white` operational × 10)², for driving's vibration | (7e-4 rad/s/√Hz)² |
| Q, bias | `gyro_bias_walk`² | (2e-6)² |
| R, gravity's angle | (accel density × √50 + the line + 0.2 m/s²)² / g² | (0.03 rad)² a value |

---

## The frames and who sees them

```text
 map → odom → base_link ─┬─ imu_link, gps_link, lidar_link, cameras...  (static, unchanged)
                         └─ body (level_body) ── body_lidar (level_body)  (leaf frames)
```

| Reader | Today | With `level_body:=true` |
|---|---|---|
| `voxel_map` (the costmap's cubes) | fixed mount | mount on `body_lidar` at the cloud's stamp (D12, D13) |
| the Views, RViz | tf | can draw `body` |
| `voxels`, `lidar_scan`, the stop zone, the watchdog | as today | unchanged (D14) |
| the EKFs, navsat_transform, `ndt`, the cameras | as today | unchanged |

---

## The status (for the body panel, 0.8)

`/localization/level_body/status` (`diagnostic_msgs/DiagnosticStatus`, 5 Hz, name
`level_body`; OK, WARN with the reason, STALE):

| Key | Unit |
|---|---|
| `roll`, `pitch` | rad: the body's sway |
| `tilt_roll`, `tilt_pitch`, `slope_roll`, `slope_pitch` | rad |
| `pred_roll`, `pred_pitch` | rad: the springs' prediction of the body |
| `yaw`, `yaw_rate`, `gyro_z` | rad, rad/s: the EKF's; the raw gyro (its dead band shows) |
| `step_t`, `step_pitch`, `step_pred` | the last hard stop: times (s) and pitch rates, measured and predicted, numbers joined by spaces |
| `line_10hz` | m/s²: the 10 Hz line, the last still window |
| `still_s`, `offset_x`, `offset_y`, `spread_*` | the self-check |
| `allan_tau`, `allan_gx`, `allan_gy`, `allan_ax`, `allan_ay` | the still window's curves, joined by spaces |

---

## The scores to win

| Score | How | To win |
|---|---|---|
| The false ground ring | Ravensim, `body_springs:=true`, a hard stop from 3 m/s on the road world: `voxel_map`'s cubes on the empty road during the stop | fewer with `level_body:=true` than without; the numbers in [the vehicle model page](../vehicle-model.md#the-body-on-springs) |
| s-course | `pixi run course s-course`, defaults; and with `body_springs:=true level_body:=true` | PASS, both |
| nightly | `pixi run nightly` | no worse (scores, not gates) |
| Deskew | synthetic sweeps in `voxel_map`'s tests; a real bag later | a wall seen straight while turning |

**The scores, 18 Dec** (step 8):

| Score | Result |
|---|---|
| The false ground ring | **no ring either way**: 0 cubes off the road world's stop-sign post, with and without `level_body` ([the numbers](../vehicle-model.md#the-false-ground-ring-measured-18-dec)). `voxel_map`'s per-cloud road fit (15 Dec) already takes out an even lean, so this score cannot be won in the sim; the level body measured the stop's pitch at 1.83° against the truth's 1.26° (0.32° RMS apart); with the push matched (D5, 18 Dec night) 1.20°, 0.12° RMS to standing |
| s-course, defaults | PASS: 5 of 5 gates, no cone, 110 s, 142 m |
| s-course, `body_springs:=true level_body:=true` | PASS: 5 of 5 gates, no cone, 110 s, 143 m |
| nightly | not run |
| Deskew | the wall test in `level.rs` passes; no real bag yet |

---

## Steps, each testable

| Step | What | Tested by |
|---|---|---|
| 1 | this design and its review | read |
| 2 | `car-fit`: `allan`, `springs`, `steps`; the vectors from the Python; Betsi's 12 tests | `cargo test` (`tools/test.sh`) |
| 3 | `car-model`: the pivots, the delay, `imu_lag` in `vehicle.yaml`; Ravensim turning about the pivots, its IMU with the body's lever arm (D16) | `cargo test` in `car-model`, `sim-core` |
| 4 | `aav_level_body`: `level-core` (the filter, the slope, the masts, the cap, stale, the self-check, the history) and `level-node` | `cargo test -p level-core`; the node's colcon test |
| 5 | the launch switches, the contract, the watchdog's input | the launch tests; `test_interfaces` |
| 6 | `voxel_map` on `body_lidar` at the stamp; deskew | `cargo test`; the node's colcon test |
| 7 | **0.8: the Places Watch panel** ([Places home](2026-12-18_places-home.md)): the body panel draws the status | its own design |
| 8 | the scores: s-course twice, the false ground ring | the runs |
| 9 | `car-fit` fits τ and the pivots (needs a drive) | after rung 4 |

---

## Not in this design

| What | Why, and when |
|---|---|
| Heave from the IMU | double-integrated acceleration drifts |
| `ndt`, `lidar_scan`, `voxels` on the body | after the scores; `lidar_scan` and `voxels` only with the team's yes, as the stop zone reads them |
| A sweeping lidar in Ravensim | its own step: deskew in the loop |
| The springs as the filter's process model | once `car-fit` has real numbers |
| Removing `allan.py` and `fit_springs.py` | D21 |
