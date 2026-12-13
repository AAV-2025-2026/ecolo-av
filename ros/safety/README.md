# ros/safety

## Overview

**RavenSafety: never swapped out.** The command mux picks one command for ego; the sensor
and output muxes make sure exactly one backend plays the car, and the real car moves only
on real data; the locks and watchdogs stop the computer's drivers.

```
/drivers/*/cmd_vel ──▶ twist_mux (+ locks) ──▶ /control/cmd_vel ──▶ ego
/ego/actuator_cmd ──▶ output_mux ──▶ /control/<target>/actuator_cmd + heartbeat
                         ▲
        sensor_mux ──────┘  (is every sensor from the source this run asked for?)
```

Software safety layers on top of the red button. They can only **stop** the computer's
drivers; they never move the car, and they never hold back a person on a live joystick
(the joystick-alive check stops only a silent or frozen one).

## Subdirectories & Boundaries

| Package | What it does | Main output |
|---|---|---|
| [aav_command_mux](./aav_command_mux/README.md) | twist_mux config: nine inputs (joy 100 … ai 10), locks `estop` (255), `no_timeout` (60), `geofence` (51), `stop_sign` and `sensors` (30), `stop_zone` (21) | `/control/cmd_vel` |
| [aav_mux_state](./aav_mux_state/README.md) | `command_mux_state` (Rust): who twist_mux passes on, its priority and age, the locks on and whom they hold | `/control/command_mux/state` |
| [aav_io_mux](./aav_io_mux/README.md) | the muxes' launch file, their rules in Python (the Rust's yardstick), `free_domain()` and the real-backend guard test | none |
| [aav_io_mux_rs](./aav_io_mux_rs/README.md) | `sensor_mux` (checks each sensor's source) and `output_mux` (one target: car, sim, bench, turtle or carla) in Rust | `/safety/output_mux/state`, `/control/<target>/actuator_cmd` |
| [aav_safety](./aav_safety/README.md) | the safety nodes' maths (Python, no ROS), configs and launch files; the nodes run in Rust (below). The sensor watchdog: stale, NaN, frozen, jumped or disagreeing inputs, stuck steering or overspeed, lock twist_mux; the stop hold: keeps the stop zone's stops from flickering; the geofence: every program stops before the fence's edge; the joystick-alive check: a silent or frozen joystick stops; the goal leash: a laptop driver that goes quiet loses its goals | `/safety/sensor_watchdog/lock`, `/safety/stop_hold/lock`, `/safety/geofence/lock` |
| [aav_joy_alive_rs](./aav_joy_alive_rs/README.md) | the joystick-alive check in Rust, the only one (Ben, 17 Nov; the Python node removed 20 Nov): the Python's answers, event by event | `/drivers/joy/joy_checked`, `/drivers/joy/alive` |
| [aav_watchdog_rs](./aav_watchdog_rs/README.md) | the sensor watchdog in Rust, the only one (Ben, 16 Nov; the Python node removed 20 Nov): the Python's answers, tick by tick | the same as the Python's |
| [aav_safety_rs](./aav_safety_rs/README.md) | the geofence, the stop hold and the goal leash in Rust, the only ones (19 Nov; the Python nodes removed 20 Nov): the Python's answers, to the bit | the same as the Python's |
| [aav_self_test_rs](./aav_self_test_rs/README.md) | the boot self-test (TODO 255): every sensor (through the watchdog), every actuator, every lock alive, the clocks; `spine_bridge` refuses to arm until READY. It only reads | `/safety/self_test/status` |
| [aav_stop_zone](./aav_stop_zone/README.md) | the stop zone in Rust, the car's since 17 Nov: zero the command for points in the box ahead (behind, reversing) or a silent sensor; Nav2's collision_monitor ported, swapped after its shadow run (TODO 182) | `/drivers/nav/cmd_vel`, `/safety/stop_zone/state` |
| [aav_safety_filter_rs](./aav_safety_filter_rs/README.md) | the safety filter for the automatic drivers (TODO 104): trims a command by the least that keeps the car able to stop and inside its lane (CBFs), with a pull to the lane's line (a Lyapunov term); in front of twist_mux (K1), in shadow by default | `/safety/filter/status`, `/safety/filter/shadow/<d>/cmd_vel` |

## Invariants

- twist_mux: the highest fresh input wins (0.5 s timeout). Locks never hold a person; only
  the e-stop holds everyone.
- The no-timeout lock (60) holds every program while the car's firmware has no command
  timeout (`frame_version: 1`); people and the actuator tests still drive.
- An unknown source is never REAL. A silent sensor mux closes the gate. Evidence of a wrong
  source latches STOP until a person clears it. The heartbeat moves only while the gate is open.
- The watchdog lock (priority 30) holds navigation, the point driver and the AI slot only, never people or tests.
- Fail-safe: 1 s without a watchdog lock message counts as locked.
- The safety filter only trims an automatic driver's command (never faster, never reversed); it is not a lock, and a person never goes through it.
- The stop hold's lock (priority 21) holds navigation and the AI slot only; its silence locks nothing.
- JUMP, DISAGREE, STUCK, OVERSPEED and LOST latch until a person clears them (`/safety/sensor_watchdog/clear`).
- The geofence's lock (priority 51) holds every program, never people or the actuator
  tests; 1 s of silence locks too. OUTSIDE and JUMP latch until a person clears them.
- The joystick-alive check only releases the joystick (a silent or frozen pad), latched until the deadman is released.

## Side Effects

- Publishes `/control/cmd_vel`, locks, state, the gate and the heartbeat, `/diagnostics`; logs state changes; the output mux reads the ROS graph each tick.

## Verification

- Run: `pixi run test` (or `colcon test --packages-select aav_safety aav_io_mux aav_io_mux_rs`).
