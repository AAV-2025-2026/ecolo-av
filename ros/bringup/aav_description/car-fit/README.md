# car-fit

## Overview

Fit the car from its own data, in Rust, with no ROS. Two tools, ported from Python:

| Module | Does | From |
|---|---|---|
| `allan` | the IMU's noise from a still recording: the overlapping Allan deviation; white noise, bias instability and walk off the curve; the recording's health; a steady tone; `imu_yahboom.yaml`'s keys; `line_size` (one frequency's sine, for the 10 Hz line) | `tools/allan_core.py`: **the method and the first tool are Betsi's** (T6.5, 17 Dec; [IMU noise](../../../../docs/imu-noise.md)) |
| `springs` | the body's springs from a drive: the steps in the push, least squares, then Nelder-Mead on the step responses; `vehicle.yaml`'s lines | `tools/fit_springs.py` ([the body on springs](../../../../docs/vehicle-model.md#the-body-on-springs)) |
| `steps` | the steps in a signal | `tools/step_response.py` `steps` |
| `gauss` | SplitMix64 and Box-Muller: one seeded stream in Rust and Python | |

The level body's self-check uses `allan` live
([the design](../../../../docs/designs/2026-12-18_level-body.md), D17, D20).

## Interface

```sh
car-fit springs drive.csv --cg-height 0.55 [--wheelbase 1.561]   # vehicle.yaml's body_springs: lines
car-fit allan still.csv [--rate 200] [--tau-min 0.2]             # each axis's noise; the model's keys
```

| CSV | Columns |
|---|---|
| a drive | t, gyro_x, gyro_y, speed, and gyro_z or steer (then `--wheelbase`) |
| a still recording | t, gx, gy, gz, ax, ay, az |

The numbers (`--cg-height`, `--wheelbase`) come from `vehicle.yaml` by hand: the tool
copies none.

## Invariants

- **The Python's answers, to 1e-9**: `tests/vectors.json` (`gen_vectors.py` runs
  `allan_core.py` and `fit_springs.py` on seeded streams); `tests/vectors.rs` checks every
  curve point, fit, tone, quality count, model key and fitted spring.
- Betsi's 12 tests (`tools/tests/test_allan.py`) are ported with the same pass marks
  (`tests/allan.rs`); `test_fit_springs.py`'s five too (`tests/springs.rs`).
- The Python tools stay until a Rust tool reads a bag and writes `allan.py`'s report, YAML
  and picture (design D21); then they go, with a `save/` tag.
- No ROS, no dependencies; `cargo fmt` and `cargo clippy -D warnings` clean.

## Verification

```sh
cd ros/bringup/aav_description/car-fit && cargo test        # tools/test.sh runs it
python3 gen_vectors.py                                       # after changing either Python tool
```
