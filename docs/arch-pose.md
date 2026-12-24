# RavenPose: where the car is

**Its job:** say where the car is and how fast it moves, as `map → odom → base_link`
(REP-105), from the wheels, the IMU, the GPS and, as a challenger, the lidar.

One of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)). Folder:
`ros/pose/`.

## The picture

```text
 /vehicle/odom (wheels) ─┐
 /sensors/imu/data ──────┼──▶ ekf_local ──▶ odom → base_link, /localization/odom/local   (smooth: steer with it)
                         │
                         └──▶ ekf_global ─▶ map → odom, /localization/odom/global       (true: plan with it)
 /sensors/gps/fix ─▶ navsat_transform ─▶ gps_guard ─▶ ┘ ▲
 /sensors/gps/fix_velocity ─▶ gps_heading ─────────────┤ (yaw)
 /perception/lane/geometry ─▶ lane_pose ───────────────┤ (with a lane map)
 /sensors/lidar/points ─▶ ndt (a saved lidar map) ─────┘ (challenger: ndt_ekf)

 localization_health ─▶ /localization/health      (is the pose to be trusted?)
```

Two EKFs: the local one never jumps; the global one stays near the truth and may hop a
little when a fix arrives. Why two: [Learn: localization](learn-localization.md).

## Topics in and out

| In | From |
|---|---|
| `/vehicle/odom` | [RavenSpine](arch-spine.md) on the car, [RavenBody](arch-virtual.md) in the sim |
| `/sensors/imu/data`, `/sensors/gps/fix`, `/sensors/gps/fix_velocity` | the sensor drivers, or RavenBody |
| `/sensors/lidar/points` | for NDT |
| `/perception/lane/geometry` | [RavenPerception](arch-perception.md), for the lane pose |

| Out | Read by |
|---|---|
| `/tf`: `map → odom → base_link` | everyone |
| `/localization/odom/local` | the followers, behaviour, things, ego, screens |
| `/localization/odom/global` | geofence, drive to point, behaviour, screens |
| `/localization/gps/fix` | HUD, street routes |
| `/localization/ndt/pose`, `/localization/amcl/pose` | the global EKF (with `ndt_ekf`), screens, scorers |
| `/localization/health` | screens |

Services: `/fromLL`, `/toLL`, `/datum` (`navsat_transform`), `/ekf_*/set_pose`.

## Packages

| Package | Language | Does |
|---|---|---|
| `aav_localization` | launch, config | the two stock robot_localization EKFs and `navsat_transform` |
| `aav_gps_guard` | Rust | holds back navsat_transform's placeholder fix (0, 0); a real jump goes through, to the EKF's own check |
| `aav_gps_heading` | Rust | the heading from the GPS's velocity, into `ekf_global` |
| `aav_lane_pose` (`_py` the fall-back) | Rust | a sideways fix from the lane lines |
| `aav_ndt` | Rust | NDT on a saved lidar map |
| `aav_amcl` | Rust | AMCL on a 2D map, beside the EKFs |
| `aav_pose_check` | Rust | NDT leads, the GPS checks (`pose_source:=ndt`) |
| `aav_localization_health` | Rust | one word on the pose's health |

RTK corrections come from `ros/sensors/aav_ntrip` (off: the car's NEO-M9N isn't an RTK
receiver).

## Defaults and challengers

| Level | Default | Challengers | Where it stands |
|---|---|---|---|
| Pose (the car) | `ekf_lane` with its lane map, else `ekf` | `ndt_ekf`, `gps_ekf` | [The league](league.md) |
| Pose (Ravensim) | `ekf_lane`; `ndt_gate:=wide`, the campus's floor 1.3 | `pose_source:=ndt` | [Trials](trials.md#the-gps-drifts-ndts-gate-in-the-global-ekf-6-dec) |
| Beside, never steering | - | AMCL (`amcl:=true`), NDT alone (`ndt:=true`) | scored against the EKF |

## What is tested

| What | How | Status |
|---|---|---|
| Each crate's logic | `cargo test` in each package | [[works]] |
| The EKFs on the turtle and the bench | `pixi run check turtle`, `pixi run bench-check` | [[works]] |
| Pose against the truth, on routes | `pixi run measure controllers --ndt-ekf --tours lot --runs 3` | [[works]] in Ravensim ([12 Dec](league-results-2026-12-12.md)) |
| A GPS that fails or jumps | `pixi run sim-fault gps jump`, `pixi run sim-check --faults` | [[works]] in Ravensim |
| On the car | the real IMU, GPS and wheels | [[untested]] |

## Read more

[Learn: localization](learn-localization.md) · [Learn: GPS](learn-gps.md) ·
[Maps and position](maps-and-position.md) · [Trials](trials.md)
