# car-model

## Overview

The car model in Rust: the twin of `aav_description/car_model.py`, with the same maths.
For Rust nodes and simulators (the MPC, our own simulator) that need to know how
the car answers a command: its lags, dead times, steering motor and the bicycle.

```
Command (pedals or a set speed, steering target) ─▶ step ─▶ next CarState
CarState + commands + dt + horizon               ─▶ predict ─▶ [CarState] (the trace)
```

The page: `docs/vehicle-model.md`, "One car model". **Every number is a guess** until car
tests 3.10-3.12 and 4.1-4.5.

## Interface

| Item | What |
|---|---|
| `ActuatorConfig` (`Default`, `from_vehicle_yaml(path)`, `from_vehicle_yaml_str`) | `vehicle.yaml`'s `actuators:`, the dead times, `max_steering` and `wheelbase` |
| `ActuatorConfig::step(&state, command, dt, speed_loop)` | one step: `Result<CarState, ModelError>` |
| `ActuatorConfig::predict(&state, &commands, dt, horizon, speed_loop)` | the states every `dt` for `horizon` s; the last command held; the loop copied |
| `Command { drive, steer }`, `Command::pedals`, `Command::speed` | one step's command |
| `Drive::Pedals { throttle, brake, reverse }`, `Drive::Speed(m/s)` | pedals as they are, or a set speed for a `SpeedLoop` |
| `CarState` | `x, y, yaw, v, steer, throttle_level, brake_level`, the steering motor's insides, and the three delay lines |
| `ModelError`, `ConfigError` | why a step or a file failed |
| `SpeedLoop`, `SpeedLoopProfile`, `SpeedLoopConfig` | re-exported from `spine-core`: the spine's own speed loop |
| `delay_steps`, `delay`, `lag` | the pieces |
| `springs::BodySpringsConfig` (`Default`: rigid; `from_vehicle_yaml(path)`, `from_vehicle_yaml_str`) | `vehicle.yaml`'s `body_springs:` (pitch, roll, heave: `Mode { frequency, damping, gyration }`; `mounts`: a mast each, `MountSpring { link, frequency, damping, length }`) and the centre of mass; `steady_pitch(a)`, `steady_roll(a_y)`, `is_rigid`; `pivots()` (the file's `pitch_centre` and `roll_axis`, else the centre of mass), `delays` (each motion's `delay`, s), `imu_lag` (s) |
| `springs::Pivots::transform(roll, pitch, heave)` → `Rigid` | the body's sway as one rigid motion in `base_link`: roll about the roll axis, pitch about the pitch centre, the shift kept |
| `springs::BodySprings` (`new`, `step(Ride, dt)`, `body()`, `mount(link)`) | the body on springs: its `Sway { roll, pitch, heave }` now, and a mast's own swing and length. Rust only: no Python twin (nothing in Python reads it; `vectors.json` covers `step`) |

## Invariants

- The same maths as `car_model.py`: `vectors.json` (from `gen_vectors.py`) checks every
  case; pedal cases within 1e-9, set-speed cases within 1e-3 (spine-core's loop is f32).
- Dead times round `dead_time / dt + 0.5` down, in both languages.
- The brake and drag never reverse the car.
- No ROS: plain `std` Rust; its own workspace.
- The body on springs: a frequency of 0 is rigid, and the default is all rigid, so a car
  with no `body_springs:` stays flat. Pitch + nose down, roll + left side up.

## Side Effects

None. `from_vehicle_yaml` reads a file.

## Verification

```sh
cd ros/bringup/aav_description/car-model && cargo test     # also in tools/test.sh
python3 ros/bringup/aav_description/car-model/gen_vectors.py   # after changing car_model.py
```
