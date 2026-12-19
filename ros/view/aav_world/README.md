# aav_world

## Overview

**The world sim** (the digital twin, step 4,
[the design](../../../docs/designs/2026-12-03_digital-twin.md#6-the-world-sim)): one window
on a laptop that shows **every car** on the campus, real and virtual, each in its own ROS
domain. It only watches: it sends nothing to any car.

```text
                 aav_world (laptop): one rclrs context per domain
       /  watch only, SUBNET   |  LOCALHOST       \  LOCALHOST
   domain 42               domain 61            domain 62 ...
   the real car            virtual car 1        virtual car 2
```

| You see | From |
|---|---|
| each car as a car (one `bsn!` car scene: body, wheels, seat, sensor mast) in its colour, its name and domain over it | `/system/car` (who), `/localization/odom/global` (where) |
| a red outline round a car with a part on anything but real data | `/system/parts` |
| the CARS window: each car, Attach / Detach | |
| once attached: its voxels (the scene's cubes), its lidar (white dots), a follow camera; the developer window's panels | `/perception/voxels/cubes`, `/sensors/lidar/points` |

![The world sim, pretend data: three cars, twin-1 attached](../../../docs/img/world-sim-pretend.png)

## Subdirectories & Boundaries

| Path | What it is |
|---|---|
| [`crates/world-core`](./crates/world-core/README.md) | the logic, no ROS, no Bevy: the car registry, the colours, the guard, pose extrapolation. Tested by `tools/test.sh` |
| [`crates/world-ros`](./crates/world-ros/README.md) | a ROS context per domain from its `Plan` (no Bevy, no messages): `open_context`, `plan_node`, `qos`; shared with `aav_web --domains` |
| [`crates/world-app`](./crates/world-app/README.md) | the Bevy window (binary `aav_world`); its `ros` feature joins the domains (`src/ros.rs`) |
| `../aav_dev_window/crates/world-view` | the scene and the panels it draws with, shared with the developer window |

## Interface

```sh
pixi run world                       # 42 and 61-80; needs pixi run build first
pixi run world --domains 61,62       # only these
pixi run world --attach twin-1       # attached as soon as that car is heard
pixi run world --pretend             # three pretend cars: no ROS, no build
pixi run world --pretend --attach twin-1 --seconds 6 --screenshot /tmp/world.png
pixi run world --domains 61,62 --chunks maps/campus/chunks   # the map's cubes and stop signs too
pixi run world --domains 61,62 --hidden   # no window on the screen (twin-demo with AAV_NO_OPEN)
```

`--hidden` (6 Dec): the window is never shown, but the world sim still runs (for
`--screenshot`). Cars no longer wait for it: since 15 Dec each car places the others
itself.

`--chunks DIR` (`twin-demo` gives it): the map's static cells (RavenTiles' `cells/`) blue
round the attached car, lighter the higher, and the stop signs of `DIR/../campus.sdf` as a
post and a red octagon (key Y). The raw lidar dots and the 3D view's words only with key I.

A car appears only once it says who it is: start it with a car file
(`pixi run virtualcar car_file:=...`, `ROS_DOMAIN_ID` in 61-80).

**Per domain** (node `aav_world`; `src/ros.rs` lists them):

| | the real car (42) | a virtual car (61-80) |
|---|---|---|
| discovery | SUBNET | LOCALHOST |
| publishers, services | none | none |
| service clients | none | none |
| rosout, parameter services | off | off |
| `/system/car`, `/system/parts` | best-effort | reliable, transient local |
| `/localization/odom/global` | best-effort | best-effort |
| lidar, voxels | best-effort, attached only | best-effort, attached only |

## DQ5: one process, both ranges (measured 3 Dec)

| Question | Answer |
|---|---|
| Can one process keep 61-80 on this computer and reach 42 over the network? | **Yes.** rcl reads `ROS_AUTOMATIC_DISCOVERY_RANGE` when each context starts, and Cyclone DDS makes one DDS domain per domain id with that range. Cyclone's own log: domain 61 `AllowMulticast false`, `Peer localhost`; domain 62 `AllowMulticast default`. Only 62 opened the multicast ports (22900, 22901). No link process needed |
| Does a best-effort reader get a latched `/system/car`? | **No**, only a reliable one does. So `car_announcer` says it again every 2 s |
| Was SUBNET heard between two processes on this Mac? | No: this WiFi blocks multicast (two plain `ros2` processes failed too; `docs/mac.md`). Not checked on the real car |

`cargo run --release --features ros --example dq5 -- 12 61:LOCALHOST 62:SUBNET` repeats it.

## The world domain (the peer-to-peer world, 15 Dec)

Since step 3 of [the peer-to-peer world](../../../docs/designs/2026-12-14_p2p-world.md),
the world sim **places nothing**. Each virtual car's own `sim_bodies` (aav_peer) puts the
others into its Ravensim; the world sim only watches the world domain 101:

| Reads | Draws |
|---|---|
| `/world/bodies` | every peer's bodies in their colour: people and cones as a ring and a pole, cars as a box, a drone in the air at its height (an X of rotor arms, a ring, a faint line down to its shadow; RavenBody step 8, `pixi run drone --watch`) |
| `/world/peers` | who is there; it sends its own note (kind WATCHER, no bodies) |

`--world LOCALHOST` (default: this computer's peers), `--world SUBNET --world-peers a,b`, or
`--world off`. The CUJ 2 runs of 3-4 Dec (the world sim placing the bodies) are in git
before tag `save/world-others-placing`.

## Invariants

- **Nothing written into domain 42**: every context, node, subscription and client is made
  from world-core's `Plan`, and `Plan::check` refuses a publisher, a service client, rosout,
  parameter services or a reliable subscription there. `tests/real_car_guard.rs` counts them in ROS itself.
- Its own Cargo workspace, no `package.xml`: colcon and the car never build Bevy. It runs
  on laptops, never the Orin.
- A car is found only by its `/system/car`.

## Verification

```sh
cd ros/view/aav_world && cargo test -p world-core            # tools/test.sh runs it
ROS_DOMAIN_ID=140 tools/ros.sh --local bash -c 'cd ros/view/aav_world && cargo test --release --features ros --test real_car_guard'
```

Tested 3 Dec on Ben's MacBook: world-core's tests, the guard test on domain 140, DQ5
above, `--pretend` (the picture). Not checked on the real car (CUJ 1).

**The hand check** (3 Dec): a virtual car (`sim.launch.py setup:=car car_file:=virtual.yaml
cameras:=false`, domain 61, LOCALHOST), then `pixi run world --domains 61 --attach twin-1
--seconds 40`, then `drive-to-point --sim --ahead 20`:

| Seen | |
|---|---|
| found by its `/system/car`, attached; its lidar, its voxels, the follow camera; the red SIM outline | the picture |
| it moved on screen while it drove: start x -196.00 y -91.00, at the picture x -200.45 y -86.12 (6.6 m) | `--seconds` prints each car's pose |

`--screenshot` is taken from an off-screen picture of the scene (a second camera that
follows the scene's), so it is never black when the window is hidden or behind another
(macOS draws no hidden window). The panels, the CARS window and the labels (egui) are in
it since 4 Dec: for the last second egui draws into a transparent picture of its own, the
window's size in points, laid over the scene's on the CPU (`src/glass.rs`); the window
shows no panels for that second. egui on the scene's own picture is refused by Bevy 0.20
(the window's colour paired with the picture's depth, a validation error).
