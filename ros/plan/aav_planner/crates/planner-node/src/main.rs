//! planner: our own path planner (Nav2's State Lattice, or its Hybrid-A*, in Rust), in
//! Nav2's planner_server's place (the only planner since 17 Nov).
//!
//! Action      drivers/nav/planner/compute_path_to_pose
//!                                         nav2_msgs/action/ComputePathToPose: one path from
//!                                         the car (or the goal's start, use_start) to the
//!                                         goal, in map. navigation.launch.py planner:=own
//!                                         points the navigator's compute_path_to_pose here
//!             drivers/nav/planner/compute_path_through_poses
//!                                         nav2_msgs/action/ComputePathThroughPoses: one path
//!                                         through each goal in turn (a plan a leg, joined, as
//!                                         Nav2's planner_server did); our navigator's
//!                                         (aav_navigator) is pointed here
//! Subscribes  costmap_topic               nav2_msgs/Costmap: the global costmap the plan is
//!                                         made on: Nav2's /global_costmap/costmap_raw
//!                                         (latched, with costmap_updates_topic's
//!                                         nav2_msgs/CostmapUpdate patches), or ours,
//!                                         /drivers/nav/costmap/global_raw (costmap:=own).
//!                                         Older than costmap_timeout: a goal waits up to
//!                                         1 s for a new one, then fails, TIMEOUT
//!             /tf                         tf2_msgs/TFMessage: map -> odom -> base_link, the
//!                                         car's pose in map (when use_start is false).
//!                                         Either older than TRANSFORM_TIMEOUT: a goal
//!                                         waits up to 1 s, then fails, TF_ERROR (the EKFs
//!                                         send at 30 Hz)
//!             /drivers/nav/behaviour/state  diagnostic_msgs/DiagnosticStatus: while its
//!                                         wait_behind is not '-' (the behaviour waits
//!                                         behind traffic, a queue, a person; TODO 0.8
//!                                         5e), heard in the last 1 s, each plan holds the
//!                                         lane: its centre as it is, no pass, no lattice
//!                                         round what blocks it (the status's held: true);
//!                                         while its round_person is not '-' (going round
//!                                         a person, 20 Dec), the pass goes wider than a
//!                                         box's (the status's round_person: true)
//! Publishes   /plan                       nav_msgs/Path: each path found
//!             drivers/nav/planner/status  diagnostic_msgs/DiagnosticStatus, one a plan: the
//!                                         times, iterations, length, cusps, error; with
//!                                         a lane map, "how": lane, pass (and pass_m:
//!                                         how far left round a parked obstacle), or
//!                                         lattice and why;
//!                                         "cut": the goal was off the costmap
//!             drivers/nav/planner/route   nav_msgs/Path: the route level's whole way to the
//!                                         goal with each plan (the lane line, or the
//!                                         start and the goals off it), for a costmap
//!                                         made of chunks (costmap_chunks:=, TODO 175)
//! Serves      is_path_valid_service (empty: none; navigation.launch.py gives
//!             /is_path_valid)
//!                                         nav2_msgs/srv/IsPathValid, as planner_server's:
//!                                         from the pose nearest the car on, a pose on a
//!                                         lethal or inscribed cell is invalid. No costmap,
//!                                         a stale one, or a path not in map: invalid
//!                                         (the trees then plan again)
//! Calls       nothing.
//! Parameters  settings (JSON: aav_description's vehicle.planner_params, from the tuned
//!             nav2.yaml's Lattice block, or with "search": "hybrid" (planner_search:=hybrid)
//!             its GridBased Hybrid-A* block; vehicle.yaml's outline and the global
//!             costmap's inflation), costmap_topic, costmap_updates_topic (empty: none),
//!             costmap_latched, map_frame, odom_frame, base_frame, is_path_valid_service.
//!             With "lanes" in settings (navigation.launch.py lane_route:=, path:=lane), the
//!             lane-centre planner (lattice_planner::lane): the right lane's centre along
//!             the lane map, the lattice joining the car and the goal to it; off the map,
//!             the lattice alone. "lanes"."pass": false (lane_pass:=false): a blocked
//!             lane line is the lattice's, not passed. "lanes"."corners": "clothoid"
//!             (lane_corners:=clothoid): the lane line's corners as clothoid, arc,
//!             clothoid (TODO 211, a challenger); else circle arcs.
//!             "goal_snap": "line" (goal_snap:=line, a challenger, 29 Nov): a goal less
//!             than a cell beside the car's line is planned to the point on it
//!             (lattice_planner::snap); "off" or left out: the asked goal.
//!             "far_step": a goal off the costmap, off the lane map, is planned to a
//!             step on the straight line ("straight", the lattice's) or down the road
//!             ("grid", Hybrid-A*'s; lattice_planner::steps, 2 Dec).
//!             "lanes"."join_speed": the car and the goal eased onto the lane line over
//!             about 3 s at this many m/s (lattice_planner::join; the only join since 3
//!             Dec), the lattice only where the ease can't.
//!             "lanes"."lanemap": a tiles folder (lane_graph:=lanemap, a challenger,
//!             the lane layer plan's step 3): its lane layer loaded whole and validated
//!             at the start (refused: no start); both ends on lanes and no lane path
//!             between them: no plan, "no lane path for road route" in the status.
//!
//! A goal off the costmap (a global costmap made of the chunks round the car): the path
//! goes as far as the way there stays on it (lattice_planner::steps), and the navigator's
//! next replan goes on from there.
//!
//! The maths is the `lattice-planner` crate; this file only moves messages. Each goal is
//! planned on its own thread, on the newest costmap.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/planner/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use rclrs::{Context, CreateBasicExecutor};

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    planner_node::run(&mut executor)
}
