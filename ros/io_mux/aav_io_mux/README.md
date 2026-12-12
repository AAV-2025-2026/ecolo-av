# aav_io_mux

The sensor mux and the output mux: where the data comes from, and where the commands
go. Together they make sure a simulator's commands, or a run on simulated data, can
never drive the real car (`docs/sources-and-targets.md`, `docs/plan.md` S-4).

The two nodes run in Rust: [`aav_io_mux_rs`](../aav_io_mux_rs/README.md). This package's
Python nodes were removed on 22 Nov 2026 (Ben: "lets start removing the python fall back
after being tested enough times"; git tag `save/python-fallbacks-1`).

| Here | What |
|---|---|
| `launch/io_mux.launch.py` | starts the Rust muxes; every profile includes it |
| `provenance.py`, `heartbeat.py`, `muxes.py` | the rules in Python, no ROS: the Rust's yardstick; `stack.launch.py` imports `choose` |
| `domains.py` | `free_domain()`, for tests and checks |
| `test/test_real_backend_guard.py` | the real-backend guard, on the Rust muxes |

```
/system/source (who says REAL, SIM, BENCH, REPLAY, STANDS) + the ROS graph
      -> sensor_mux -> /system/sensor_mux/state -> output_mux (the gate)
ego -> /ego/actuator_cmd -> output_mux -> /control/<target>/actuator_cmd -> one backend
                                       -> /control/<target>/heartbeat
```

## Overview

Each profile's launch file (turtle, sim, bench, car, carla) includes `io_mux.launch.py`
with its own target. The sensor mux moves no data: it checks the graph. So the heavy
topics (pictures, point clouds) cost nothing extra.

| Target | Its source | Command topic |
|---|---|---|
| `car` | REAL | `/control/car/actuator_cmd` |
| `sim` (Ravensim), `turtle`, `carla` | SIM | `/control/<target>/actuator_cmd` |
| `bench` | BENCH | `/control/bench/actuator_cmd` |
| `stands` (the real car on its stands; `car.launch.py target:=stands`, off by default) | REAL, and STANDS on its `stands_topics` only; the `/safety/stands` interlock | `/control/car/actuator_cmd` |

Each target takes a **set** of kinds (`provenance.TARGETS`; the digital twin, step 6).
STANDS = 4 is the real car on its stands, fed a pose on the campus: never REAL.

## Interface

Launch: `ros2 launch aav_io_mux io_mux.launch.py target:=car|sim|bench|turtle|carla|stands [source:=real|sim|bench|replay] [io_mux_impl:=rust] [stands_topics:=] [stands_publisher:=]`
(the last two for `target:=stands` only).
An empty `target` starts no output mux (a replay drives nothing). An empty `source`
takes the target's. A source the target can't take is refused before anything starts.

**Which language.** Rust: `io_mux_impl:=rust`, the default since Ben, 17 Nov ("Rust
tomorrow"), starts both muxes from [`aav_io_mux_rs`](../aav_io_mux_rs/README.md). It is the
only value since 22 Nov; the switch stays as a hook. `car.launch.py` and `sim.launch.py`
pass it on.

**`sensor_mux`** (the node is `aav_io_mux_rs`'s)

| Item | What |
|---|---|
| Subscribes | `/system/source` (`aav_interfaces/DataSource`; reliable, transient local, depth 50) |
| Publishes | `/system/sensor_mux/state` (`aav_interfaces/SourceCheck`), every `period` |
| Parameters | `source` (`real`), `period` (0.5 s), `startup` (2.0 s silent while discovery settles), `hold` (5.0 s before a graph doubt counts), `grace` (30.0 s from start before a missing announcement counts), `stands_topics` (comma-separated: STANDS accepted on these too; empty, the default: nowhere) |

It watches `provenance.SENSORS`: IMU, GPS, three cameras, radar, lidar, `/vehicle/odom`,
`/vehicle/wheels`, `/vehicle/status`, `/vehicle/battery`.

**`output_mux`** (the node is `aav_io_mux_rs`'s)

| Item | What |
|---|---|
| Subscribes | `/ego/actuator_cmd` (`ackermann_msgs/AckermannDriveStamped`), `/system/sensor_mux/state`, `/system/source`; with target `stands` also `/safety/stands` (`std_msgs/Bool`, the interlock's 10 Hz heartbeat) |
| Publishes | `/control/<target>/actuator_cmd` (ego's command, unchanged, while OPEN); `/control/<target>/heartbeat` (`aav_interfaces/Heartbeat`, counter +1 per command passed on, a byte); `/safety/output_mux/state` (`std_msgs/String`, 2 Hz and on change: OPEN, WAIT or STOP, the target, and why) |
| Serves | `/safety/output_mux/clear` (`std_srvs/Trigger`): a person reopens a latched STOP (`pixi run clear gate`) |
| Parameters | `target` (`car`), `settle` (2.0 s), `stale_after` (3.0 s), `screens` (`hud/<screen>/heartbeat`s commands need: a test; refused for `car` and `stands`), `stands_topics` (target `stands`: where STANDS counts), `stands_publisher` (target `stands`: the one node trusted on `/safety/stands`; empty, the default: none, so it waits) |

Modules:

| Module | Holds |
|---|---|
| `provenance.py` | the rules, no ROS: `SOURCES`, `TARGETS`, `SENSORS`, `command_topic`, `choose`, `Announcers`, `foreign`, `check_sensors`, `Hold`, `Report`, `Gate` |
| `heartbeat.py` | no ROS: `heartbeat_topic(target)`, `Counter.beat()` (1 ... 255, 0) |
| `muxes.py` | no ROS: `SensorMuxLogic`, `OutputMuxLogic`, `screen_names`: each node's work, each message and tick in, what to publish and log out. The Rust twins are checked against it |
| `domains.py` | `free_domain()`: a free ROS domain (150-230) for a test or check; used by the guard test, `sim_check.py`, `bench_check.py` |

## Invariants

- `provenance.py`, `heartbeat.py` and `muxes.py` have no ROS imports.
- **The Rust twins answer the same**: `aav_io_mux_rs/gen_vectors.py` writes this
  package's answers; after a change here, run it (and port the change). `test_vectors.py`
  fails until you do.
- Every rule errs towards "this is the real car, and something is wrong": an unknown
  source number is never REAL; a silent sensor mux closes the gate.
- Each sensor topic has at most one publisher, from the source asked for. An
  unannounced publisher counts as REAL (the car's stock drivers can't announce).
- An announcement counts only while its announcer still publishes `/system/source`.
- **Evidence latches STOP**: an announcement of another source, or the sensor mux's
  problems. Only `/safety/output_mux/clear` reopens it, and only once the evidence is gone.
- **Doubt only holds WAIT**: the sensor mux not heard yet or quiet for `stale_after`,
  its doubts, an announcer not heard yet. It reopens after `settle` s of all clear.
- **A missing announcement gets a start-up grace** (`grace`, 30 s; TODO 234): a sensor
  nobody announces, or an announcer not heard yet, stays a doubt (WAIT, closed) until
  then, because on a busy computer discovery has shown `sim_gps` 10 s before `sim_adapter`,
  which announces it. After the grace it latches as before. An announcement of another
  source (a simulator on the car) and two publishers on one sensor get no grace.
- Closed, nothing goes out; each backend's own timeout brakes (spine_bridge 0.1 s then
  the spine's 100 ms; legacy_uart_bridge 0.3 s; Ravensim's `sim_adapter` 0.2 s).
- Each backend reads only its own target's topic, so a simulator's ego can't reach the car.
- The heartbeat moves only while OPEN. The ESP32 brakes, latched, when it stops for 100 ms.
- A quiet screen (`screens`) is doubt: WAIT, never STOP. It only exists in tests.
- **STANDS is never REAL.** Only target `stands` takes it, only on `stands_topics`;
  anywhere else it is evidence (STOP). Target `stands` also needs the interlock: WAIT
  until `/safety/stands` is first heard from `stands_publisher` (while the graph shows
  that node alone on it); `false`, 0.3 s of silence or a second publisher: STOP, latched
  ("STANDS data while off the stands"). An unannounced driver still counts as REAL.
- `target:=stands` is left out of an unknown target's "use one of" line, so the
  launch-time refusals stay word for word (the vectors).
- Both nodes time on a steady clock, not simulated time.

## Side Effects

- The nodes (Rust) publish the topics above, log each state change (STOP as an error),
  and read the ROS graph every tick.
- `domains.py` starts probe nodes on other ROS domains and sets
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in its process.

## Verification

```sh
pixi run build && colcon test --packages-select aav_io_mux && colcon test-result --verbose
```

Quick, without ROS: `cd ros/io_mux/aav_io_mux && python3 -m pytest -q` (`tools/test.sh`
runs it). `pixi run test` runs everything.

| Test | Covers |
|---|---|
| `test_provenance.py` | the rules: choose, announcers, check, hold, gate; target `stands`: WAIT before the interlock, OPEN with it, a silent, false or second-publisher interlock latching, SIM and off-topic STANDS latching, unannounced drivers passing, car and sim unchanged |
| `test_heartbeat.py` | the counter wraps in a byte |
| `test_vectors.py` | `muxes.py` still gives the answers the Rust is checked against (`aav_io_mux_rs`'s `vectors.json`) |
| `test_real_backend_guard.py` | real nodes on a private domain (the Rust muxes; `spine_bridge` in Rust and in Python): a SIM announcement stops DRIVE_CMD frames to the real spine_bridge; STANDS on target car stops them too; target stands drives only while its interlock beats (needs ROS) |
