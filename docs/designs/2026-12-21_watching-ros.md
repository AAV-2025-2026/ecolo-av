# Watching ROS itself (0.9)

* **Author:** Ben Woodhead
* **Status:** Proposed (21 Dec); building started the same day (steps 1-4, Ben's go)
* **Date:** 2026-12-21
* **TODO:** 0.9 row 2 (and P5 of 0.7)
* **Builds on:** [the web screens](2026-11-27_web-screens.md), [places home](2026-12-18_places-home.md),
  `tools/timing_test.py`, `tools/bandwidth.py`, `tools/latency_chain.py`, `tools/profile_run.py`

---

## Overview

Ben, 19 Dec: *"we want to build a full functioning like all the ros2 messaging stuff ...
the delay on or waiting queue or just how much of the network is being used by each"*;
*"add ros2_tracing too"* ... *"we will need to port it to rust because it only runs on
linux and we cant have that"*.

One small crate goes into every Rust node. It counts what the node sees and does, says it
once a second on a topic, and (when asked) writes a trace file that Perfetto opens.

```text
 every Rust node
 ┌──────────────────────────────────────────────┐
 │  subscription ─► watch.sub(..) ─► your code   │
 │  timer        ─► watch.timer(..) ─► your code │
 │  publish      ─► watch.published(..)          │
 │        │                                      │
 │        ▼  watch-core (no ROS)                 │
 │  rates, gaps, transport age, drops,           │
 │  callback time, overruns, CPU, memory         │
 └──────┬──────────────────────────┬────────────┘
        │ 1 Hz                     │ only with trace:=true
        ▼                          ▼
 /system/<node>/health      ~/aav-tests/trace/<node>-<pid>.json
 (DiagnosticArray)                 │
        │                          ▼  watch-trace merge (links publish → take)
        ▼                    one timeline, every node ─► ui.perfetto.dev
 the Health page (later)
```

| Part | What it is |
|---|---|
| `watch-core` | a Rust crate, **no ROS**: the counters, the numbers, the trace writer, the merge |
| `watch-rclrs` | a thin Rust crate over rclrs: wraps callbacks, reads parameters, publishes health |
| `aav_watch` | the package holding both (`ros/bringup/aav_watch`), plus the `watch-trace` tool |
| the Health page | the web app's page (later: the web app is being changed by another job) |

---

## Background: what exists

| What | Where | What it gives | What it misses |
|---|---|---|---|
| `timing_test.py` | `tools/` | each topic's worst gap, stalls, parked and driving | outside the nodes; Ravensim only |
| `bandwidth.py` | `tools/` | every topic's rate, size, MB/s | outside; pulls every camera |
| `latency_chain.py` | `tools/` | a post's way from lidar to steering | one scene, the simulator |
| `profile_run.py` | `tools/` | CPU and memory per program | not per callback |
| `spin_guard` | `aav_parts` example | rclrs keeps spinning under load | a test, not a watch |
| `localization_health` | `ros/pose/` | localization's inputs believable | not ROS's own timing |
| the web Monitor | `web-app/src/monitor.rs` | the graph, topics live | no per-callback numbers |

All of them watch **from outside**. None sees how long a callback took or how late a
message was when the node took it.

### ros2_tracing, and why it doesn't fit

| Fact | Where |
|---|---|
| Tracepoints: `rcl_publish`, `rmw_publish`, `rmw_take`, `rcl_take`, `callback_start`, `callback_end`, `rclcpp_executor_*` | `vendor/ros2-src/core/ros2/ros2_tracing/tracetools/include/tracetools/tracetools.h:177-582` |
| On a Mac they are all `((void)0)` | `tracetools/CMakeLists.txt:19-26` (`WIN32 OR APPLE OR ANDROID` → disabled); `tracetools.h:120-124` |
| On Linux it needs LTTng | `tracetools/CMakeLists.txt:31-37` (`lttng-ust REQUIRED`) |
| Callback start and end are **rclcpp's** | `rclcpp/any_subscription_callback.hpp:472`, `executor.cpp:744` |
| rclrs calls rcl, so on Linux `rcl_publish` and `rcl_take` fire for our nodes, but no callback times | rclrs 0.8 `publisher.rs:228`, `subscription.rs:380` |
| Publish ↔ take are linked by the DDS **source timestamp** | `rmw_cyclonedds_cpp/src/rmw_node.cpp:1968` (publish), `3326` (take) |
| Overhead: about 3.3 µs more end to end, all on | Bédard et al., RA-L 2022 |

### What rclrs 0.8 gives us, unchanged

| Fact | Where |
|---|---|
| A callback may take `(msg, MessageInfo)`, also on a worker `(&mut P, msg, MessageInfo)` | `rclrs-0.8.0/src/subscription/into_worker_subscription_callback.rs:56,68` |
| `MessageInfo`: `source_timestamp`, `received_timestamp`, `publication_sequence_number`, `publisher_gid` | `src/subscription/message_info.rs:52-104` |
| The executor runs each callback in one place, with no hook | `src/subscription/node_subscription_callback.rs:38-75`, `src/timer.rs:349` |
| No `tracing` or `log` dependency; no topic statistics; no QoS event callbacks | `rclrs-0.8.0/Cargo.toml`; `src/wait_set/rcl_primitive.rs:68` (events exist, unused) |
| Graph: `get_publishers_info_by_topic` with each end's QoS | `src/node/graph.rs:297` |

**So no rclrs change is needed.** Our crate wraps our own closures. rclcpp's topic
statistics (`libstatistics_collector`, message age and period) is the idea we copy.

---

## Goals and non-goals

| Goals | Non-goals |
|---|---|
| per topic a node reads: rate, jitter, transport age, drops (sequence gaps) | the DDS layer's inside (real ros2_tracing, Linux only, if ever needed) |
| per callback: time taken, against its period; overruns | Python nodes (they leave the stack, Ben 15 Dec) |
| per process: CPU, memory | a safety lock depending on it: **locks are never wired** |
| a trace on a Mac, Linux and the Orin, read in Perfetto | sending traces off the car live |
| off by default until measured; when off, one branch per callback | changing rclrs |

Later in this row, not in the first steps: TF's age, QoS mismatches (from the graph), the
clocks between computers (chrony), GPU and IO, the Orin's thermals (tegrastats), the
Health page, row 1's store.

---

## The crate

### API (Rust)

```rust
// once, after the node is made. Reads watch:=false, trace:=false, trace_dir:=""
let watch = Watch::new(&node)?;               // publishes /system/<node>/health at 1 Hz

// a worker subscription: wrap the closure, nothing else changes
worker.create_subscription("vehicle/odom".keep_last(50),
    watch.worker_sub("vehicle/odom", |s: &mut Health, m: Odometry| { ... }))?;

// a plain one
node.create_subscription("x", watch.sub("x", |m: Imu| { ... }))?;

// a timer: its period is what overruns are judged against
node.create_timer_repeating(period, watch.timer("tick", period, move || { ... }))?;

// after a publish (the trace's start of the arrow)
publisher.publish(msg)?; watch.published("system/algorithms");
```

With `watch:=false` the wrapper calls your closure and returns: one atomic load.

### What it measures

| Thing | How | Health key |
|---|---|---|
| rate | messages in the last second | `<topic> hz` |
| jitter | largest gap between arrivals, against the mean | `<topic> gap_max_ms` |
| transport age | `received_timestamp − source_timestamp` (DDS's own, wall clock) | `<topic> age_ms` (mean, max) |
| drops | `publication_sequence_number` jumps, per publisher GID | `<topic> lost` |
| callback time | `Instant` before and after | `<cb> run_ms` (mean, max) |
| overrun | a timer callback longer than its period (a subscription's: later, against its topic's mean gap) | `<cb> overruns` |
| CPU, memory | `getrusage` (both systems); RSS from `/proc/self/statm` on Linux | `process cpu_pct`, `rss_mb` |
| publishes | counted per topic | `<topic> sent` |

### Cost budget

| Mode | Per callback | Checked by |
|---|---|---|
| off (default) | under 20 ns | a `cargo bench`-like test: 1 M calls |
| `watch:=true` | under 2 µs | the same |
| `trace:=true` | under 10 µs (one line into a buffer; written once a second) | the same |

### How it publishes

`/system/<node>/health`, `diagnostic_msgs/msg/DiagnosticArray`, 1 Hz, best effort,
depth 1. One `DiagnosticStatus` per topic, per callback and one for the process; level
WARN when a callback overran or a message was lost in that second. A standard type, so
`rqt_runtime_monitor` and the web page read it with no new message.

`/system/` is the area for the whole run ([naming](../naming.md)); the node's name is the
"device" part.

---

## The trace

| Choice | Why |
|---|---|
| **Chrome trace JSON**, one file per process | Perfetto and `chrome://tracing` open it; plain text; no C++ (`tracing-perfetto-sdk` needs the C++ SDK) |
| written by us, not the `tracing` crate | `tracing-chrome` writes no flow arrows; ours is about 150 lines |
| events: `X` (a callback, its start and length), `i` (a publish, a take) | the minimum Perfetto needs |
| clock: the wall clock, µs since 1970 | DDS's source timestamp is wall clock too, so files line up (across computers, chrony) |
| unclosed JSON array | Perfetto reads it; a crashed node's file still opens |

**The arrows.** The publisher doesn't know DDS's stamp, so the arrow is made afterwards:
`watch-trace merge` reads every file, and for each take finds the publish on the same
topic nearest **before** its `source_timestamp` (within 2 ms). Then it writes Chrome flow
events (`s` and `f`) from that publish to the take's callback. One file, one timeline:

```text
 run_info        ██ tick ─┐ publish /system/algorithms
                          │
 localization_   ─────────┴──► █ take ████ callback
 health                           age 0.3 ms   run 0.04 ms
```

`watch-trace merge ~/aav-tests/trace > run.json`, then open it in
[ui.perfetto.dev](https://ui.perfetto.dev) (the file stays on the computer).

---

## What changes in rclrs

Nothing. A **candidate for upstream** (a note only; Ben posts upstream himself):
a callback hook in rclrs's executor (start, end, the message info) so any crate could
watch every callback without wrapping, and the QoS event callbacks (`rcl_*_event_init`,
incompatible QoS, message lost), which rclrs has the handle for but never calls.

---

## Steps

| Step | What | Done when |
|---|---|---|
| 1 | this design | read |
| 2 | `watch-core`: stats, process, trace writer, merge with arrows | `cargo test -p watch-core`; the cost test |
| 3 | `watch-rclrs`: `Watch`, the wrappers, the health topic; `/system/<node>/health` in `interfaces.yaml` | `cargo build`; `cargo clippy -D warnings` |
| 4 | wired into `localization_health` and `run_info`, `watch:=false` | their tests unchanged; one node by hand on domain 210 with `watch:=true`, the topic seen. **Done 21 Dec** (see below) |
| 5 | measured on Ravensim's s-course, on and off (`profile_run.py`) | under the budget; then on by default for `watch`, `trace` stays off. **Done 23 Dec**: 3 runs each way on `next-09`, the whole stack 130.0 % of a core off, 132.3 % on (about +2 %; 22 Dec: no difference in 2 pairs); `watch` on by default, `trace` off; the parts keeper passes `watch:=false` in words |
| 6 | every other Rust node, except the safety locks until 5's numbers are in | each package's tests. **Done 22 Dec** (see below) |
| 7 | the Health page; into row 1's store | `web-app` tests |
| 8 | TF age, QoS mismatches, chrony, GPU, IO, tegrastats | the bench, then the Orin |

---

## Built (21 Dec)

| Step | Result |
|---|---|
| 2 | `watch-core`: 7 tests; **65 ns** per watched callback (release, Ben's Mac), budget 2 µs |
| 3 | `watch-rclrs`, `watch-trace`; `/system/localization_health/health`, `/system/run_info/health` in the contract |
| 4 | `run_info` (domain 213): its health seen, 10 runs a second at `period:=0.1`, 0.03 ms each. `localization_health` (domain 214, the IMU at 50 Hz from `ros2 topic pub`): 49.2 Hz, age 0.165 ms, lost 0, 0.022 ms a callback. `examples/ping.rs` (domain 215): 150 of 150 takes joined to their publish, 5 µs apart (median) |

| 6 (part) | also wired: `behaviour` (20 callbacks; domain 217: its three timers 0.03 ms at most) and `things` (its program and the lidar group's) |
| 7 | the web page's **System > Health** tab: `web_health` finds every `/system/<node>/health`, `GET /api/health`; tried with `run_info` and `localization_health` on domain 216 |

## Built (22 Dec): step 6

**Every Rust ROS node but the locks**, behind `watch:=false`: each subscription and timer
wrapped, the `Watch` kept as long as the node. Serial readers with no callbacks (the IMU,
the radar, the battery) count what they publish instead.

| Area | Wired |
|---|---|
| pose | `gps_guard`, `gps_heading`, `lane_pose`, `level_body`, `ndt`, `pose_check`, `amcl` |
| perception | `camera_obstacles`, the detector, both lane finders, `lidar_scan`, `voxels`, `voxel_map`, `radar_clusters`, `stop_sign_watcher`; the lidar group gives each of its nodes its own |
| plan, control | `costmap`, `planner`, `navigator`, `velocity_smoother`, `mpc` (in their libraries: the navigation group too), `street_router` |
| drivers, sensors | `point_driver`, `scripted_driver`, `rc_driver`, the Rust joystick teleop; `camera_stream`, `ntrip_client`, `imu_node`, `iwr6843aop`, the battery |
| the run | `command_mux_state` (it only reports), `car_announcer`, `parts_keeper` |
| Ravensim | `simulator`, `sim_adapter`, `sim_imu`, `sim_gps`, the relays, `sim_radar`, `mock_battery`, `ghost_obstacle`, `stands_twin`, `lidar_merge`; the peer world's `world_link`, `crowd`, `sim_bodies`, `virtual_things` |

| Not wired | Why |
|---|---|
| stop zone, sensor watchdog, sensor and output mux, geofence / stop hold / goal leash, joystick deadman, boot self-test | safety locks (W10) |
| ego (and `look_ahead`, in its program) | ego's limits |
| `spine_bridge`, `legacy_uart_bridge`, `spine_sim` | the e-stop's way to the car, and its stand-in |
| the screens (HUD, map, debug, panel, web page, developer window, world view) | not in the run step 5 measures; their own frame loops |

`tools/tests/test_watch_wiring.py` fails if a lock starts watching itself, or a new node is
in neither list.

**One switch for a run**: `watch:=true` (and `trace:=true`) on `sim.launch.py`,
`car.launch.py` and `navigation.launch.py` becomes launch_ros's `SetParameter`, which every
node of the run gets, the included files' too. The detector and the camera streams (run as
processes) and the parts keeper's parts (their own launches) get it by hand. Off sets
nothing. Nodes that don't know the parameter (the locks, the stock nodes) ignore it.
`aav_description/watching.py`; tests: `test_watching.py`, `aav_bringup`'s
`test_watch_launch.py`. Also: `watch-rclrs` now keeps its parameter handles (rclrs #720).

**Step 5, how to run it** (a quiet computer, one at a time; nothing else in the sim lane):

```sh
pixi run profile                          # off: the s-course, every program's CPU and memory
pixi run profile --launch watch:=true     # on: the same course, every node watching itself
```

Each writes `~/aav-tests/profile/<time>-s-course[-watch-true]/profile.md`; compare the two
tables (and `/system/<node>/health`'s `run_mean_ms` on the Health tab while it runs).

Not yet run: steps 5, 7's page with every node, 8.

## Decided for now (21 Dec, Ben to check)

Ben said build now; these are the recommended answers, taken. Each can change.

| # | Question | Choices | Taken |
|---|---|---|---|
| W1 | Trace format | A Chrome JSON (ours) · B Perfetto protobuf · C CTF for ros2_tracing's tools | **A**: no C++, opens everywhere; B later if files grow too big |
| W2 | The `tracing` crate? | A our own small writer · B `tracing` + `tracing-chrome` | **A**: no arrows in B, and one more layer per callback |
| W3 | Health message | A `DiagnosticArray` · B our own `aav_interfaces/NodeHealth` | **A**: no new type, standard tools read it |
| W4 | Topic name | A `/system/<node>/health` · B one `/system/health` for all | **A**: the naming rule; a reader picks one node |
| W5 | Default | A off until measured (step 5) · B on | **A** |
| W6 | Which nodes first | `localization_health` (subscriptions) and `run_info` (a timer, a publish) | light, and not a safety lock |
| W7 | Where it lives | `ros/bringup/aav_watch` | beside `aav_parts` and `aav_run_info`, the run's own parts |
| W8 | rclrs fork change | A none · B a hook in our fork | **A**; B offered upstream later |
| W9 | Real ros2_tracing on the Orin | A not now · B also | **A**: only if we need the DDS layer's inside |

## Open questions

| # | Question |
|---|---|
| W10 | When to wire the safety locks (stop zone, watchdog, output mux): after step 5's numbers, or never? Recommended: after, `watch` only, never `trace` on the car |
