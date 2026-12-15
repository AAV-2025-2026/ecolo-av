# ros/plan

## Overview

**RavenPlan: what to do, in three layers.** The route (which roads), the rules (stop,
yield, pass: the behaviour planner) and the path near the car, with its costmap. It hands
a path to the follower in `ros/control`, and navigation's command joins the other drivers
at twist_mux (`/drivers/nav/cmd_vel`, priority 20).

```
/goal_pose, routes ──▶ navigator ──▶ planner (costmap) ──▶ /plan ──▶ follower (ros/control)
                         behaviour: the road ahead, a speed cap for stops
```

## Subdirectories & Boundaries

| Package | What it does | Main output |
|---|---|---|
| [aav_navigation](./aav_navigation/README.md) | navigation for a car: the launch file and settings (`nav2.yaml`, in Nav2's layout) that start our map server, costmaps, planner, navigator, follower, smoother and stop zone; the maps. Nav2 itself went on 17 Nov ([as it was](../../docs/history/nav2-as-it-was.md)) | `/drivers/nav/cmd_vel` |
| [aav_navigator](./aav_navigator/README.md) | the navigator in Rust (plan, follow, replan, recover; through-poses; waypoints and GPS waypoints by the datum), in Nav2's bt_navigator's and waypoint_follower's old place ([page](../../docs/own-navigator.md)) | Nav2's action names (`/navigate_to_pose`...) |
| [aav_nav_group](./aav_nav_group/README.md) | costmap, planner, navigator, smoother and the follower in one program, the same nodes: the default in the sim and on the car since 15 Dec (`nav_group:=false`: five programs; TODO 23) | the five nodes' topics and actions |
| [aav_planner](./aav_planner/README.md) | the planner: Nav2's State Lattice ported to Rust, and its Hybrid-A* (`planner_search:=hybrid`), and the lane-centre planner (`path:=lane`) ([page](../../docs/own-planner.md)) | `/plan` |
| [aav_costmap](./aav_costmap/README.md) | our local and global costmaps in Rust, Nav2's layers ported, and the map server ([page](../../docs/own-costmap.md)) | `/drivers/nav/costmap/*`, `/map` |
| [aav_behaviour](./aav_behaviour/README.md) | the behaviour states and a speed cap from the stopping law, in the road ahead, for a stop sign, an obstacle ahead, the fence and the goal: `behaviour:=true`, on in `stack:=ours` ([page](../../docs/stopping.md)) | `/world/road_ahead`, `/drivers/nav/behaviour/state` |
| [aav_routes](./aav_routes/README.md) | street routes (Valhalla or OSRM) as GPS waypoints for the navigator; directions on the campus by a place's name (its own road graph) | `/drivers/nav/route/*` |

## Invariants

- Navigation publishes `TwistStamped`; with `car_command:=true` (a challenger) its steering
  angle travels beside the twist, and the twist still decides who drives.
- Logic lives in crates with no ROS, with their own tests.
- Navigation never clears the e-stop; twist_mux's locks hold it.

## Side Effects

- Publishes the topics above; `aav_routes` calls a local router over HTTP.

## Verification

- Run: `pixi run test` (or `colcon test --packages-select <pkg>` after `pixi run build`).
