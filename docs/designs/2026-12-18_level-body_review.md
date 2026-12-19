# Review: the level body

* **Design:** [2026-12-18_level-body.md](2026-12-18_level-body.md)
* **Reviewer:** an independent design review (EGM's design critic), 18 Dec, on the first draft
* **Then:** Ben's notes the same day (the pivots, the delay, each reading at its own stamp,
  the 10 Hz line near the mast)

The signs were checked and are right: pitch + nose down gives θ = atan2(−f_x, …), roll +
left side up gives φ = atan2(f_y, f_z); the yaw lever arms match Ravensim's
`sensor_acceleration`.

## Findings, and what changed

| # | Severity | Finding | Folded in |
|---|---|---|---|
| H1 | high | The stop zone reads `/sensors/lidar/scan` and `/perception/voxels/cubes`: levelling `lidar_scan` and `voxels` makes a safety lock depend on the filter. A wrong 2° moves heights 0.35 m at 10 m | D13, D14: only `voxel_map` (the costmap's reader, no lock) is levelled. D9: the sway is capped |
| H2 | high | The push leaves out the body's own turning: at a stop's start the body turns at about 4.6 rad/s², 4 m/s² at the IMU 0.89 m above the centre of mass: 0.4 rad of false tilt. D4's gate wouldn't catch it | D5: q̇ and ṗ × the IMU's height above the pivot subtracted; D6: no correction while the body's turn, the jerk or the force is high |
| H3 | high | Ravensim's IMU has no lever arm for the body's turning, so a simulated score says little | D16, step 3: the simulated IMU's acceleration from its sprung position. A real bag still needed before the car uses it |
| H4 | high | The newest tf, not the tf at the cloud's stamp: an 8 Hz mast can be half a swing out | D12: 1 s of frames kept, interpolated at the reading's stamp; the IMU's lag taken off its stamp |
| M5 | medium | `two_d_mode`: a grade change counts as sway for 4 s | D8: the slope updates only while steady; D9's cap; a ramp is a score to add |
| M6 | medium | d(speed)/dt from the 30 Hz EKF lags the IMU | D5: both low-passed alike and lined up by stamp; D6 skips high jerk |
| M7 | medium | The URDF's joint for `body`: fixed would clash on `/tf_static` | D10: leaf frames only, the URDF unchanged |
| M8 | medium | "The cameras get it for free" is wrong: their readers use parameters; the radar and cameras aren't on the mast | D10, D14: the cameras and radar unchanged |
| M9 | medium | `ndt` solves x, y, yaw only: the "3D already" claim was false | Background, D14: corrected; `ndt` the next reader |
| M10 | medium | The ground ring's score undefined; the simulator's costmap reads `voxel_map`, which the draft left unchanged | Scores: `voxel_map`'s cubes on the empty road, with and without |
| M11 | medium | The self-check compared against `measured.operational`, measured with the still filter off; the module zeroes gx, gy's bias when still | D17: baselines from `as_found` and the run's first window; the offset check reads the still filter's work |
| M12 | medium | The watchdog would warn of a silent node when `level_body` is off | D18: its input only with `level_body:=true` |
| L13 | low | "A new value" undefined; the stale frame's stamp unsaid | Glossary; D11 |
| L14 | low | Cut `car-fit` and the Allan curve: not needed for levelling | **Kept**: Ben asked for both (TODO 5c). The curve is labelled as short taus only (D17) |

## Ben's notes (18 Dec), folded in

| Note | Where |
|---|---|
| The body pitches about a pitch centre and rolls about a roll axis, not `base_link`: a turn plus a shift | [The pivots](2026-12-18_level-body.md#the-pivots); `vehicle.yaml` numbers, GUESS |
| Each spring a second-order system, the mast another on top; the IMU measures the body, the mast's swing predicted | [The springs as a control system](2026-12-18_level-body.md#the-springs-as-a-control-system); D1-D3 |
| Each axis a transfer function with a delay τ, a `vehicle.yaml` number that `fit_springs` fits | the same section; step 9 |
| Each reading levelled at its own stamp from a tilt history; the IMU's lag | D12 |
| The springs' prediction only for the mast, the gaps and the simulator | D2 |
| The 10 Hz line near the mast's 8 Hz: show a step response against the model, and the line's size | Background; D19 |
