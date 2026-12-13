# ros/inputs

## Overview

**People and scripted drivers.** Each driver publishes a `TwistStamped` on
`/drivers/<driver>/cmd_vel`. twist_mux (`ros/safety`) passes the highest fresh one to
ego. A person always outranks the computer. Navigation, the automatic driver, is in
`ros/plan`.

## Subdirectories & Boundaries

| Package | Driver | Topic | Priority |
|---|---|---|---|
| [aav_teleop](./aav_teleop/README.md) | joystick (stock joy + teleop_twist_joy), keyboard, e-stop button | `/drivers/joy/cmd_vel`, `/drivers/keyboard/cmd_vel` | 100, 90 |
| [aav_rc](./aav_rc/README.md) | the RC transmitter, through ROS (Python: the fall-back, `rc_impl:=python`) | `/drivers/rc/cmd_vel` | 95 |
| [aav_rc_rs](./aav_rc_rs/README.md) | the same `rc_driver` in Rust, the default since 17 Nov; with `car_command` its car command too (1 Dec, off) | `/drivers/rc/cmd_vel`, `/drivers/rc/car_cmd` | 95 |
| [aav_joy_teleop_rs](./aav_joy_teleop_rs/README.md) | a challenger to stock teleop_twist_joy (1 Dec, off: `joy_teleop:=ackermann`): the stick the wheels' angle, and a car command beside each twist | `/drivers/joy/cmd_vel`, `/drivers/joy/car_cmd` | 100 |
| [aav_actuator_tests](./aav_actuator_tests/README.md) | stage-3 and stage-4 actuator tests | `/drivers/tests/cmd_vel` | 60 |
| [aav_scripted](./aav_scripted/README.md) | `/scripted_drive`: one speed profile | `/drivers/scripted/cmd_vel` | 50 |
| [aav_drive_to_point](./aav_drive_to_point/README.md) | the point driver's launch file, config and Python maths (its Python node and client removed 22 Nov) | none | — |
| [aav_drive_to_point_rs](./aav_drive_to_point_rs/README.md) | `/drive_to_point`: drive to one GPS or map point and stop; `point_driver` and its `drive_to_point` client in Rust | `/drivers/point/cmd_vel` | 25 |
| [aav_language](./aav_language/README.md) | plain-English driving: MCP drive tools and a local-model agent | uses the actions above | — |

The hardware panel's buttons (`/drivers/buttons/cmd_vel`, priority 45) live in
`ros/hud/aav_hud` (`hw_panel`).

## Invariants

- Drivers publish `TwistStamped` only. Ackermann appears only after ego, except the car
  command (`car_command:=true`, 1 Dec, a challenger), off by default here: the joystick
  (`joy_teleop:=ackermann`) and the RC (`rc_driver`'s `car_command`).
- Logic modules have no ROS imports and their own tests.
- On the real car, `aav_drive_to_point` and `aav_actuator_tests` wait for a person to confirm;
  `aav_language`'s `talk` waits for "yes" (its drive server alone doesn't ask). Each caps
  the speed, or leaves it to ego's `max_speed` (`aav_drive_to_point`).
- The programs (`aav_scripted`, `aav_drive_to_point`, `aav_actuator_tests`) stop on the e-stop,
  when a person takes over, and when the inputs they need go stale. twist_mux's e-stop
  lock holds every driver, people too.
- No driver ever clears the e-stop.

## Side Effects

- Publishes the topics above. The actuator tests write runs to `~/aav-tests/`;
  `aav_language` logs tool calls.

## Verification

- Run: `pixi run test` (or `colcon test --packages-select <pkg>` after `pixi run build`).
