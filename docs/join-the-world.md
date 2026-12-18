# Join the world: the vehicle contract

How another team's vehicle (a robot, a drone, another car) joins our world, **without
reading our code**. Version: **contract 1**.

The design: [RavenBody](designs/2026-12-15_raven-body.md), section 6; the messages:
[One world, many peers](designs/2026-12-14_p2p-world.md), section 1.

## Two levels

| Level | Your vehicle | You speak | Status |
|---|---|---|---|
| **A: join the world** | brings its own physics, or is real; shows its body to the others | 2 topics on ROS domain **101** | ✅ written here, built |
| **B: drive in RavenBody** | runs its own stack on our body kit, in its own domain | our car's topic names | outlined below; written in full when a partner team is named (PQ6) |

```text
   your vehicle (your own computer, your own physics)
        │  /world/bodies  (20 Hz: where your bodies are)
        │  /world/peers   (every 2 s: who you are)
        ▼
   ═══════════════ ROS domain 101: bodies only ═══════════════
        ▲                      ▲                      ▲
   our virtual cars       the real car           the world sim
   (draw you in their     (may add you as a      (draws everyone)
    Ravensim: lidar,       virtual thing, only
    cameras see you)       if it accepts you)
```

---

## Level A: join the world

### 1. Where

| Rule | Value |
|---|---|
| ROS 2 | Jazzy; any language with ROS 2 messages |
| domain | **101**, only for these two topics. Never domain 42 (the real car's) |
| discovery | multicast where it works (the car's router); else static peers (`ROS_STATIC_PEERS`: list our computers, we list yours) |
| messages | `aav_interfaces/msg/Body`, `WorldBodies`, `PeerInfo` (copy the three `.msg` files from `ros/interfaces/aav_interfaces/msg/`) |
| clock | the **wall clock** (UTC), kept by chrony; within 250 ms of ours or you are refused (50 ms: a warning) |
| units, frames | metres, radians, seconds; REP-103: x east, y north, z up, in the **map frame** of the shared map |

### 2. Who you are: `/world/peers`

`aav_interfaces/msg/PeerInfo`: reliable, transient local, depth 1. Send it **once at start,
then every 2 s**, and once more with `leaving: true` on a clean stop.

| Field | Put |
|---|---|
| `stamp` | the wall clock, now |
| `peer` | `'<computer>/<name>'`, e.g. `'team-b-laptop/rover-1'`; unique in the world |
| `boot` | a random number at start: a restart is a new boot |
| `kind` | `REAL_CAR` 0, `VIRTUAL_CAR` 1, `CROWD` 2, `DRONE` 3, `WATCHER` 4, `OTHER` 5 |
| `map_id` | the map you drive on: `'campus@3f9a1c2e'` (its folder name @ the first 8 hex of `chunks.yaml`'s sha256) |
| `datum_lat`, `datum_lon` | the map's datum (`chunks.yaml`): **must equal ours**, or every body is refused |
| `physics` | a word for people: `'world'` (real), `'ravensim'`, `'walker'`, your own |
| `contract` | `1` |
| `slow` | true if your physics can't keep real time |
| `ping_peer`, `ping_sent`, `ping_heard` | the clock check: for each peer you heard, the stamp of its last `PeerInfo` and when you heard it (your clock). Empty lists are allowed; then only a clock running ahead is caught |

### 3. Where your bodies are: `/world/bodies`

`aav_interfaces/msg/WorldBodies`: **best effort**, volatile, depth 64. **20 Hz**, one message
with all your bodies.

| Field | Put |
|---|---|
| `stamp` | the wall clock when these poses were true |
| `peer`, `boot` | as in your `PeerInfo` |
| `seq` | counts up by one each message |
| `map_id` | as in your `PeerInfo` |
| `bodies` | each `Body`, below |

| `Body` field | Put |
|---|---|
| `id` | `'<peer>/<body>'`: it **must start with your `peer` and `/`**, or it is refused |
| `kind` | `CAR` 0, `PERSON` 1, `CYCLIST` 2, `CONE` 3, `DRONE` 4, `OTHER` 5 |
| `shape`, `size` | `BOX` 0 or `CYLINDER` 1; length (x), width (y), height (z) in m |
| `pose` | map frame, the body's base: the ground under it, or the bottom of a drone in the air (z = its height) |
| `twist` | map frame: linear x, y, z (m/s), angular z (rad/s) |
| `colour` | `'#rrggbb'`, for the screens |

### 4. What we do with your bodies

| Your body is | Then |
|---|---|
| accepted | moved to "now" at its speed and turn rate, at most 0.5 s ahead |
| 0.5-2 s old | held where the 0.5 s took it |
| over 2 s old, or you leave | dropped |
| a car, a person, a cone, a drone | placed in each virtual car's Ravensim as a model of its kind: its lidar, radar and cameras see it |
| near the real car | only added as caution, and only if the real car's file accepts your peer (`world.accept`); never removes anything |

Refused: another datum; a clock off over 250 ms; an id not starting with your peer; a second
`boot` of a `peer` still talking; on the real car, a peer not in its allow-list.

### 5. Try it

```bash
pixi run world-record                   # record domain 101: is your peer there?
pixi run crowd --person 8,0 --world LOCALHOST   # our own example peer: one person
```

Our peers are the examples: `crowd` (`ros/sim/aav_peer`, `crowd.rs`) and the world link
(`world_link.rs`). Read them to see each field filled in.

---

## Level B: drive in RavenBody (a first robot; the rest waits on PQ6)

Your stack drives our body kit, in **your own** ROS domain (never 42), through
`tools/ros.sh --local`. You speak **our names**, so no new topic area is needed.

**Try it (17 Dec):** `pixi run robot` starts our sample robot, the rover
(`ros/sim/aav_sim_models/robots/rover/`: our own URDF and its vehicle file), alone in
Ravensim, drives a square on `/control/sim/cmd_vel`, and says PASS or FAIL.
`pixi run robot --hold` keeps it running so your stack can drive it. Today a robot gets
Ravensim's own streams: `/vehicle/sim/odom`, `/vehicle/sim/truth`, `/vehicle/sim/imu`,
`/vehicle/sim/navsat`, `/sensors/lidar/points` (from its URDF's lidar) and `/clock`. The
car's sensor nodes (`/sensors/imu/data_raw`, `/vehicle/odom`) and TF are not started for it yet.

**A drone (17 Dec):** `pixi run drone` starts our sample quad
(`ros/sim/aav_sim_models/robots/quad/`), which flies its mission (take off to 3 m, hold, fly
15 m, land) and shares its body on level A's `/world/bodies` as `DRONE`, height in `pose.z`.
`pixi run drone --watch` opens the world sim beside it. A drone reads all of a twist on
`/control/sim/cmd_vel`: `linear.x` forward, `linear.y` left, `linear.z` up, `angular.z` turn;
with no twist for 0.2 s it hovers.

| Direction | Topic | Type |
|---|---|---|
| you send | `/control/sim/cmd_vel` | `geometry_msgs/TwistStamped`, reliable, depth 1; base_link frame; no message for 0.2 s = stop. Read by `diff_drive` and `drone` vehicles |
| you send (our car's model only) | `/control/sim/actuator_cmd` | `ackermann_msgs/AckermannDriveStamped` |
| you get | `/sensors/<sensor>/...`, `/vehicle/odom`, `/vehicle/sim/truth` | as on our car ([interfaces](interfaces.md)) |
| you get | `/clock`, TF `odom → base_link` | sim time: run with `use_sim_time` |

Your vehicle is a **vehicle file** (a car file): `body: {urdf: your.urdf}`,
`physics: diff_drive` or `drone`, and its sensor slots. The rest is written with the first
partner team (PQ6).

## Versions

| Contract | What changed |
|---|---|
| 1 (17 Dec) | first: `Body`, `WorldBodies`, `PeerInfo` as above |

A change to any of the three messages bumps `contract`.
