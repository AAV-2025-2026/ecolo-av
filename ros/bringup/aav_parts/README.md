# aav_parts

## Overview

**Who's who, and its parts.** Every car, real or virtual, is one stack in its own ROS
domain ([the design](../../../docs/designs/2026-12-03_digital-twin.md)). This package says
which car a domain holds, which part fills each slot, and swaps a virtual car's part
while it drives.

```
car file (config/cars/*.yaml) ──▶ car_announcer ──▶ /system/car (CarInfo, latched)
                                                        │
                       the launch's domain check ◀──────┤  (aav_io_mux domains.car_on)
                       the world sim (step 4)    ◀──────┘

web page "swap gps -> world"
      │ /system/swap_part (SwapPart)
      ▼
parts_keeper ──stops / starts──▶ the slot's part (ros2 launch, its own process group)
      └──▶ /system/parts (Parts, latched): each slot, part, source, LIVE / SWAPPING / FAILED
```

| Step | Adds | State |
|---|---|---|
| 1 | `car_announcer`, `/system/car` | built |
| 2 | the car file's slots (`aav_description` `config/cars/`, `car_file.py`), each part's launch file | built |
| 3 | `parts_keeper`, `/system/parts`, `/system/swap_part`; the web page's Parts tab | built |

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/parts-core` | `car`: `Car` (name, colour, `Kind`), `domain_from_env`, `Car::clash`; `slots`: the car file's slots (a virtual sensor's `component:` carried as one line for `PartSlot.component`, refused on a real car), the command that starts one part; `swap`: `Keeper`, the swap's order, time limits and refusals | no: `cargo test` on any laptop |
| `crates/parts-node` | binaries `car_announcer` and `parts_keeper`; its library makes `/system/parts`' message | yes (rclrs 0.8, `ros-env` 0.3) |

### Node `car_announcer`

Started by `car.launch.py` (with ego) and `sim.launch.py`, only when given `car_file:=`.
Empty, the default: not started, exactly as before.

| In / out | Topic | Type |
|---|---|---|
| out | `/system/car`, latched (reliable, transient local, depth 1), at start and every 2 s (the world sim's best-effort readers on the real car's domain: DQ5) | `aav_interfaces/CarInfo` |
| in | `/system/car`: another car on this domain is logged as an error | `aav_interfaces/CarInfo` |
| out | `/system/parts`, latched, at start and every 2 s, with `parts` true: every slot LIVE with its car file part, `allowed` empty (read only) | `aav_interfaces/Parts` |

| Parameter | Default | Means |
|---|---|---|
| `car_file` | (required) | the car file's path |
| `parts` | true | publish `/system/parts`; `sim.launch.py keeper:=true` sets false (the keeper says it then: one publisher) |

The domain is `ROS_DOMAIN_ID` (0 when unset).

### Node `parts_keeper` (a virtual car only)

Started by `sim.launch.py keeper:=true`, with the car file (`car_file:=`, else
`config/cars/virtual.yaml`). The launches leave the swappable slots out (`keeper_slots:=`)
and hand it their part's launch arguments; it starts each part itself, as its own process
group: `ros2 launch <its launch file> <those arguments> <switch>:=<part>`.

| In / out | Name | Type |
|---|---|---|
| serves | `/system/swap_part` | `aav_interfaces/SwapPart` |
| out | `/system/parts`, latched, on each change | `aav_interfaces/Parts` |
| in | `/system/source` (latched): who announced what | `aav_interfaces/DataSource` |
| in | each held slot's `ready_topic`, typed as its publisher has it | any |
| reads | the graph, 10 a second: who publishes each held slot's topics | |

| Parameter | Means |
|---|---|
| `car_file` | the car file; a real one is refused: the keeper doesn't start |
| `arguments` | `"<slot> <name>:=<value>"`, the launch's own arguments for each slot it left; the keeper holds exactly these slots |

**A swap** (parts-core's `swap`; design section 5):

| Step | What | Limit | Else |
|---|---|---|---|
| 1 | refuse: the real car, a slot it doesn't hold, a part not in `allowed`, a slot swapping, the part already LIVE | | `accepted: false`, why |
| 2 | SWAPPING | | |
| 3 | the old part's group: SIGINT, then SIGTERM, then SIGKILL | 3 s, 2 s | |
| 4 | its nodes leave the graph: the new part never starts beside them | 5 s | FAILED: "didn't leave" |
| 5 | start the new part | | |
| 6 | the pause: the sensor watchdog holds the car while a sensor is silent past its `max_age` | | |
| 7 | its first message on `ready_topic` (none: its first publisher), and for a `/sensors/` slot its own announcement on `/system/source` | 10 s | FAILED, the new part stopped, the slot empty |
| 8 | LIVE, with the announced source; the watchdog lets go by itself | | |

`off` starts nothing: LIVE once the old part has left.

| Slot | Held by the keeper? | Why |
|---|---|---|
| `gps` (`real`, `world`, `off`) | yes | `part_gps.launch.py` reads `gps_part` as the car file gives it |
| `follower` (`mppi_lag`, `mpc_lag_rs`) | yes, with `nav:=true` | `part_follower.launch.py` reads `tracker` the same way |
| `localization` | no: restart to change it | `sim.launch.py` resolves its `auto` against the world's map, with NDT beside it |

```sh
ROS_DOMAIN_ID=61 pixi run virtualcar keeper:=true
pixi run tools/ros.sh --local ros2 service call /system/swap_part \
  aav_interfaces/srv/SwapPart "{slot: gps, part: world, who: ben}"
```

Or the web page's Parts tab (`http://127.0.0.1:8780/#parts`; `web_parts:=`).

### Before it starts: the launch's check

| Kind | Domains | Else |
|---|---|---|
| `real` | 42 | refused, with `export ROS_DOMAIN_ID=42` |
| `virtual` | 61-80 | refused, with `export ROS_DOMAIN_ID=61` |

Then the launch listens on the domain for 1.5 s (`domains.car_on`). Anyone there: refused,
"domain 61 already has car 'mppi-1'". The rule is `aav_description`'s `cars.py`.

## Invariants

- Neither node commands anything, and no safety lock is a slot or changes: the sensor
  watchdog holds the car during a swap, as for any silent sensor.
- One announcer per car: `car.launch.py` starts it where ego runs.
- One publisher on `/system/parts`: the announcer, or the keeper when it runs.
- The real car never runs a keeper: `car.launch.py` starts none, and it refuses a real car
  file.
- Never two publishers on a slot's topic: the new part starts only once the old one's
  nodes have left the graph.
- The keeper stops every part it started when it stops (SIGINT, then SIGKILL after 5 s).
- `parts-core` has no ROS; no `unwrap` in library code; `cargo fmt` and
  `cargo clippy -D warnings` clean. `Cargo.lock` committed; builds use `--locked`.

## Side Effects

- `car_announcer` publishes `/system/car` (and `/system/parts`). Nothing else.
- `parts_keeper` starts and signals `ros2 launch` processes (their own process groups),
  publishes `/system/parts` and serves `/system/swap_part`.

## Verification

```sh
cd ros/bringup/aav_parts && cargo test -p parts-core      # tools/test.sh runs it
ROS_DOMAIN_ID=61 pixi run virtualcar car_file:=<a car file>
ros2 topic echo /system/car --qos-durability transient_local
```

| Test | Covers |
|---|---|
| `parts-core` | refused on a real car, for a part not allowed (and the other refusals); FAILED with no first message or no announcement in 10 s; FAILED when the old part doesn't leave in 5 s; never two publishers; `off`; a follower LIVE on its publisher |
| `aav_bringup` `test_car_file_launch.py` | `keeper:=true` leaves sim_gps and the follower to the keeper, with the launch's own arguments; one publisher on `/system/parts` |
| `aav_bringup` `test_parts_keeper.py` | in Ravensim (empty world, headless, a free domain): gps real -> world, SWAPPING then LIVE (SIM); world -> off -> world, the watchdog's STALE then OK by itself; no JUMP; a late announcement is FAILED; never a STOP |
| `aav_hud` `web-app` `parts` | no buttons without `--parts` or on the real car |
