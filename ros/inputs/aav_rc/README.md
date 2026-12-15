# aav_rc

## Overview

`rc_driver` in Rust (rclrs): the **default** since 17 Nov, with the Rust UART bridge, in
place of `aav_rc_py`'s Python one. The same node name, topic, QoS and parameters.
`rc_impl:=python` falls back.

```
legacy_uart_bridge ─/vehicle/rc─> rc_driver ─/drivers/rc/cmd_vel─> twist_mux (95)
                                  only while the mode switch is on RC via ROS
                                      └──────/drivers/rc/car_cmd──────> ego   (car_command only)
```

**The car command** (1 Dec, Ben: "ackermann all the way down"; Rust only, off by default):
with the parameter `car_command` true, beside each twist it sends an
`ackermann_msgs/AckermannDriveStamped` on `/drivers/rc/car_cmd`, with the same stamp and
speed and the steering stick's angle itself (stick x `max_steering_angle`). Ego
(`car_command:=true`) steers by it, so the wheels turn with the car standing still.

| | Twist | Car command |
|---|---|---|
| driving | `(v, v tan(angle) / wheelbase)` | `(v, angle)` |
| leaving RC via ROS (one zero), `/vehicle/rc` quiet (zeros) | `(0, 0)` | `(0, the last angle)`: a stop, the wheels left where they are |

`rc.launch.py car_command:=true` and `legacy.launch.py car_command:=true` set it
(`car.launch.py car_command:=true` passes it on); both refuse it with `rc_impl:=python`.

## Interface

| Crate | Is | ROS? |
|---|---|---|
| `crates/rc-core` | the rules: `Switch` (an enum), `Limits`, `Sticks`, `twist`, `command` (the twist and the angle), `RcDrive` | no: `cargo test` |
| `crates/rc-node` | the node, binary `rc_driver` | yes (rclrs 0.8) |

The node, its parameters and rules: `aav_rc_py`'s README. `rc.launch.py` and
`legacy.launch.py` start it (`rc_impl:=rust`, the default).

## Invariants

- **The same commands as the Python, exactly**: `tests/vectors.rs` reads `vectors.json`,
  which `gen_vectors.py` wrote from `rc_drive.py` (every switch, NaN sticks, silences).
  The Python and its generator went on 15 Dec (git tag `save/python-fallbacks-2026-12-15`):
  the vectors are now the spec, changed only on purpose.
- One zero as the switch leaves RC via ROS; zeros while `/vehicle/rc` is quiet on it.
  Their car commands are speed 0 too, with the last angle.
- The car command and its twist share one stamp and one speed (`Command`). Not in the
  Python twin: the vectors check the twist only; `rc-core`'s own tests check the angle.
- `rc-core` has no ROS; `cargo fmt` and `cargo clippy -D warnings` clean.

## Side Effects

- Publishes `/drivers/rc/cmd_vel` at 50 Hz while driving; `/drivers/rc/car_cmd` beside it
  with `car_command` true.

## Verification

```sh
cd ros/inputs/aav_rc && cargo test -p rc-core   # tools/test.sh runs it
```

The process: `aav_legacy_py`'s `test_uplink_chain.py` runs it beside the Rust bridge.
