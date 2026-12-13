# ros/control

## Overview

**RavenControl: how to move.** The path follower (MPPI, or the MPC) turns navigation's
`/plan` into a command; the smoother keeps it within the steering's rate; then **ego**, the
car's brain, turns the chosen `(v, ω)` into an Ackermann command the car can actually
follow, within its speed, acceleration, jerk, steering and body limits.

```
/plan ──▶ follower (MPPI or MPC) ──▶ smoother ──▶ /drivers/nav/cmd_vel ──▶ twist_mux (ros/safety)
/control/cmd_vel (TwistStamped) ──▶ ego ──▶ /ego/actuator_cmd (AckermannDriveStamped, 50 Hz)
                                       ├──▶ /ego/trace (Path, base_link, 10 Hz): where it goes
                                       └──▶ /ego/stop_point (base_link): where a full brake stops it
look_ahead (beside ego) ──▶ /ego/plan_ahead, /ego/ahead: the screens' trajectory line
```

ego holds the car model (`docs/car-model.md`): it can lead for the actuators' lag
(`lag_lead`, off on the car until measured) and shows where the car is going.

## Subdirectories & Boundaries

| Package | What it is |
|---|---|
| [aav_mppi_lag](./aav_mppi_lag/README.md) | the path follower: Nav2's MPPI ported to Rust, its model with the actuators' lag: `tracker:=mppi_lag`, the default ([page](../../docs/mppi-lag.md)); says `/drivers/nav/lag_aware` |
| [aav_mpc_lag](./aav_mpc_lag/README.md) | the one MPC (3 Dec): steering and speed planned through the car's lags, calm, keeping off things; a challenger in `mppi_lag`'s place: `tracker:=mpc_lag_rs`; says `/drivers/nav/lag_aware` |
| [aav_smoother](./aav_smoother/README.md) | the velocity smoother in Rust (Nav2's `velocity_smoother` for a car: the steering's rate and full lock) ([page](../../docs/own-smoother.md)) |
| [aav_ego](./aav_ego/README.md) | ego's launch file and config, its bicycle-model maths in Python (`ackermann.py`, `dynamics.py`) and a linear vehicle model for tuning; its Python nodes were removed on 22 Nov |
| [aav_ego_rs](./aav_ego_rs/README.md) | the default (Ben, 16 Nov): `ego` and `look_ahead` in Rust, one process, the only ones since 22 Nov |

## Invariants

- Ackermann starts at ego: everything upstream is `TwistStamped`, except the car command
  beside navigation's twist (`car_command:=true`, a challenger).
- A command older than 0.3 s means stop at full deceleration. Braking is never softened.
- Speed, acceleration, jerk, steering-rate, lateral and timeout limits come from
  `aav_ego/config/ego.yaml`. `vehicle.yaml` gives the wheelbase, steering angle, reverse
  speed and body. `max_speed:=` can only lower the cap.
- The follower's command goes through twist_mux and its locks like any driver's.

## Side Effects

- Publishes `/ego/actuator_cmd` all the time, `/ego/trace` and `/ego/stop_point` at 10 Hz;
  `look_ahead` publishes `/ego/plan_ahead` and `/ego/ahead`; the follower `cmd_vel_nav`.

## Verification

- Run: `pixi run test` (or `colcon test --packages-select aav_ego`).
