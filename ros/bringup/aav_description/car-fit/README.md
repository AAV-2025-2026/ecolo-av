# car-fit

## Overview

Fit the car from its own data, in Rust, with no ROS. Two tools, ported from Python (the
Python went on 19 Dec, kept at the git tag `save/allan-python-2026-12-19`):

| Module | Does | From |
|---|---|---|
| `allan` | the IMU's noise from a still recording: the overlapping Allan deviation; white noise, bias instability and walk off the curve; the recording's health; a steady tone; `imu_yahboom.yaml`'s keys; `line_size` (one frequency's sine, for the 10 Hz line) | `allan_core.py` (in `tools/` until 19 Dec): **the method and the first tool are Betsi's** (T6.5, 17 Dec; [IMU noise](../../../../docs/imu-noise.md)) |
| `report` | one still recording's whole report: `report.json` (the Python's keys), `imu_yahboom.yaml`'s measured part, the Allan picture `allan.svg` (two panels, error bars, the white and walk lines, a tone's whole-period rings); a steady tone's period and the intrinsic numbers | `allan.py` (until 19 Dec): **Betsi's tool** |
| `npz` | Betsi's NumPy `.npz` still recordings (`allan.py --save-npz`), read with no Python: the zip, deflate by `miniz_oxide` | new |
| `springs` | the body's springs from a drive: the steps in the push, least squares, then Nelder-Mead on the step responses; `vehicle.yaml`'s lines | `fit_springs.py` (until 19 Dec; [the body on springs](../../../../docs/vehicle-model.md#the-body-on-springs)) |
| `springs::fit_motion` | one motion (pitch or roll) with its **delay**, the IMU's mast held at the file's: a grid of frequencies, dampings and delays (the gain by least squares), then Nelder-Mead; the IMU levelled by its mount (`imu_link` rpy), its bias taken while standing, the speed and the rate averaged alike (a wheel encoder's speed jumps in steps) | new (0.8) |
| `steps` | the steps in a signal | `tools/step_response.py` `steps` |
| `gauss` | SplitMix64 and Box-Muller: one seeded stream in Rust and Python | |
| `bag` | a recording's MCAP files (its folder and `before/`) and their CDR messages, read with no ROS: `Imu`, `Odometry`, `AckermannDriveStamped`, `ActuatorState`, `TwistStamped`. Chunks plain (the record strip's and `tools/record.sh`'s) or zstd (a mapping drive's, unpacked by `ruzstd`, pure Rust); another compression (lz4) is skipped and said | new (Places as the home, step 5) |
| `drive` | a bag's series for the fits; the jobs its data allows: a still stretch of 30 s+ (noise), hard stops of 1.5 m/s²+ (springs), steering steps (lag); `vehicle.yaml`'s wheelbase and centre of mass height | new |
| `checks` | the data's checks before numbers are taken (Places as the home, 5b): 3 runs, they agree (spread under 15 %), the residual under 30 %, a held-out run closer than the old numbers, the stop check (a brake quicker than the stopping law assumes is taken at the law's numbers, a cap, review H1; the measured ones printed as `brake_lag_measured:`, written on the line and kept in `scores-<what>.yaml`'s `measured:`; a slower one is taken); for an actuator's lag and dead time and for the body's pitch and roll (Hz, damping, gyration, delay); `car-fit check ... --take STAMP` writes `vehicle.yaml`'s lines, the old file into `versions/STAMP/` with `scores-<what>.yaml` | new |
| `lag` | an actuator's first-order lag and dead time from asked against done: a grid search, the residual against the signal's spread | new |
| `verdict` | plain verdicts for the Lab's checklist (20 Dec): a still recording's noise against `imu_yahboom.yaml` (same, noisier, quieter within 1.5x, keyed on the white noise; the walk shown within 3x, never judged); the steering's lag + dead time against RUN ALL's turn-arounds (up to 0.15 s fine, to 0.35 s slower sweeps, then the steering itself) and the `check ... --take` line | new |

The level body's self-check uses `allan` live
([the design](../../../../docs/designs/2026-12-18_level-body.md), D17, D20).

## Interface

```sh
car-fit springs drive.csv --cg-height 0.55 [--wheelbase 1.561]   # vehicle.yaml's body_springs: lines
car-fit allan still.csv [--rate 200] [--tau-min 0.2]             # each axis's noise; the model's keys
car-fit allan still.npz [--out DIR] [--source TEXT]              # Betsi's .npz; report.json, imu_yahboom.yaml, allan.svg
car-fit springs bags/<rec> --vehicle ../config/vehicle.yaml       # the same from a bag (MCAP, no ROS)
car-fit allan bags/<rec> [--from S --to S]                       # the longest still stretch, or this one
car-fit allan bags/<rec> --start 0                               # the whole recording, as allan.py read it (--start, --end: s from the first)
car-fit lag bags/<rec> [--what steer|throttle|brake]             # the lag and dead time; the residual
car-fit lag bags/<rec> --what steer [--runs B B B] [--stamp DATE] # + the verdict and the line that takes it
car-fit allan bags/<rec> --against config/sensors/imu_yahboom.yaml  # + the noise against Betsi's: same, noisier, quieter
car-fit jobs bags/<rec>                                          # what the data allows (JSON; the web page's ⑤ Process)
car-fit check bags/a bags/b bags/c --what steer --vehicle V [--take 2026-12-19]   # the checks; taken into V
car-fit check bags/a bags/b bags/c --what pitch --vehicle V      # the same for the body (pitch, roll), brake, throttle
car-fit csv bags/<rec>                                           # the drive the springs read, as a CSV
```

| CSV | Columns |
|---|---|
| a drive | t, gyro_x, gyro_y, speed, and gyro_z or steer (then `--wheelbase`) |
| a still recording | t, gx, gy, gz, ax, ay, az |

`allan` writes its report into `--out`, or `<input>-allan/` beside the input, as
`allan.py` did until 19 Dec (`--no-files`: only the printed lines). `pixi run allan` runs it.

The numbers (`--cg-height`, `--wheelbase`) come from `vehicle.yaml` by hand: the tool
copies none.

## Invariants

- **The Python's answers, to 1e-9**: `tests/vectors.json` (made by `gen_vectors.py` from
  `allan_core.py` and `fit_springs.py` on seeded streams; frozen since the Python went:
  all three are at the tag `save/allan-python-2026-12-19`); `tests/vectors.rs` checks every
  curve point, fit, tone, quality count, model key and fitted spring.
- **`allan.py`'s report, the same** (19 Dec, before it went): `report.json`'s every number
  to 1e-9 and `imu_yahboom.yaml` line for line, on three synthetic `.npz` files (plain, a
  held tone, a strong tone) and a Ravensim still bag (`sensor_noise:=measured`).
  `tests/report.rs` keeps its shape: the keys, a tone's intrinsic path, the picture.
- Betsi's 12 tests (`test_allan.py`, Python until 19 Dec) are ported with the same pass marks
  (`tests/allan.rs`); `test_fit_springs.py`'s five too (`tests/springs.rs`).
- No ROS; two dependencies, both pure Rust: `ruzstd` (MIT: a mapping drive's zstd chunks)
  and `miniz_oxide` (MIT, Zlib or Apache-2.0: an `.npz`'s deflate). The MCAP and CDR readers are ours (`bag.rs`); `cargo fmt` and
  `cargo clippy -D warnings` clean. A short or odd message is an error, never a panic.

## Verification

```sh
cd ros/bringup/aav_description/car-fit && cargo test        # tools/test.sh runs it
```
