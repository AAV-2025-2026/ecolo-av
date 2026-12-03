# aav_parts

## Overview

**Who's who.** Every car, real or virtual, is one stack in its own ROS domain
([the design](../../../docs/designs/2026-12-03_digital-twin.md)). This package says which
car a domain holds.

```
car file (config/cars/*.yaml) ──▶ car_announcer ──▶ /system/car (CarInfo, latched)
                                                        │
                       the launch's domain check ◀──────┤  (aav_io_mux domains.car_on)
                       the world sim (step 4)    ◀──────┘
```

| Step | Adds | State |
|---|---|---|
| 1 | `car_announcer`, `/system/car` | built |
| 2 | the car file's slots (`aav_description` `config/cars/`, `car_file.py`), each part's launch file | built |
| 2b | `/system/parts` (read only), with step 3's messages | moved to step 3 |
| 3 | `parts_keeper`: swaps a virtual car's part | not started |

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/parts-core` | `Car` (name, colour, `Kind`) from a car file; `domain_from_env`; `Car::clash` | no: `cargo test` on any laptop |
| `crates/parts-node` | the process, binary `car_announcer` | yes (rclrs 0.8, `ros-env` 0.3) |

### Node `car_announcer`

Started by `car.launch.py` (with ego) and `sim.launch.py`, only when given `car_file:=`.
Empty, the default: not started, exactly as before.

| In / out | Topic | Type |
|---|---|---|
| out | `/system/car`, once, latched (reliable, transient local, depth 1) | `aav_interfaces/CarInfo` |
| in | `/system/car`: another car on this domain is logged as an error | `aav_interfaces/CarInfo` |

| Parameter | Default | Means |
|---|---|---|
| `car_file` | (required) | the car file's path |

The domain is `ROS_DOMAIN_ID` (0 when unset).

### Before it starts: the launch's check

| Kind | Domains | Else |
|---|---|---|
| `real` | 42 | refused, with `export ROS_DOMAIN_ID=42` |
| `virtual` | 61-80 | refused, with `export ROS_DOMAIN_ID=61` |

Then the launch listens on the domain for 1.5 s (`domains.car_on`). Anyone there: refused,
"domain 61 already has car 'mppi-1'". The rule is `aav_description`'s `cars.py`.

## Invariants

- It only says who the car is: it never commands anything.
- One announcer per car: `car.launch.py` starts it where ego runs.
- `parts-core` has no ROS; no `unwrap` in library code; `cargo fmt` and
  `cargo clippy -D warnings` clean. `Cargo.lock` committed; builds use `--locked`.

## Side Effects

- Publishes `/system/car`. Nothing else.

## Verification

```sh
cd ros/bringup/aav_parts && cargo test -p parts-core      # tools/test.sh runs it
ROS_DOMAIN_ID=61 pixi run virtualcar car_file:=<a car file>
ros2 topic echo /system/car --qos-durability transient_local
```
