//! mpc: the one MPC (docs/designs/2026-12-03_one-mpc.md), in controller_server's
//! FollowPath place: the lag-aware MPC with the smoothed line, the sideways jerk's cost,
//! the trajectory's speed, the barriers and the steering's deadband always on. A
//! path follower (tracker:=mpc).
//!
//! Action      follow_path                 nav2_msgs/action/FollowPath: the navigator's, a new
//!                                         goal each time the planner replans (the newest
//!                                         replaces the last without a stop)
//! Subscribes  localization/odom/local     nav_msgs/Odometry (odom_topic): the pose in odom
//!                                         and the speed
//!             /tf                         tf2_msgs/TFMessage: map -> odom. Held, and moved
//!                                         toward the newest at most map_correction_speed m/s
//!                                         and map_correction_turn_rate rad/s (TODO 186:
//!                                         follow in odom, correct slowly); each new map path
//!                                         comes into odom by the held one, and the running
//!                                         path moves with it. map_correction false (the
//!                                         launch's map_correction:=newest) or rates 0: the
//!                                         newest, once a path
//!             /world/trajectory           aav_interfaces/Trajectory (trajectory_topic; empty:
//!                                         off; the launch's reference:=path empties it),
//!                                         map: while fresh (road_ahead_timeout), its planned
//!                                         speed from the car's foot on it is the speed the
//!                                         MPC plans for along the horizon, in the cruise's
//!                                         place (forward stretches; the line followed stays
//!                                         the path's), and its accel at the foot goes in the
//!                                         car command. Stale or empty: the cruise, as before
//!                                         (logged once on each change)
//!             /world/road_ahead           aav_interfaces/RoadAhead (road_ahead_topic; empty:
//!                                         off; the launch sets it with behaviour:=true):
//!                                         only its state; WAIT, reason moving (the
//!                                         behaviour holds the car for something moving
//!                                         near), or reason traffic or standing (it waits
//!                                         behind something in the lane, TODO 0.8 5e):
//!                                         the progress check waits, as mppi's
//!             /safety/ghost/marker        visualization_msgs/Marker (barriers.topic, empty:
//!                                         not subscribed; the launch's ghost:=true sets
//!                                         it): the ghost, a keep-out circle
//!             /world/things               aav_interfaces/Things (barriers.things_topic): what
//!                                         the lidar sees (things:=true); the nearest
//!                                         barriers.things_max, each a keep-out pill by
//!                                         its kind (13 Dec, mpc_core::pill), held as
//!                                         circles
//!             /world/virtual/things       aav_interfaces/Things (barriers.virtual_things_topic,
//!                                         empty: not subscribed; virtual_things:=true sets
//!                                         it): the virtual things, their own list, at most
//!                                         barriers.virtual_things_max (8) pills more
//! Publishes   cmd_vel_nav                 geometry_msgs/TwistStamped, at rate_hz while a path
//!                                         runs: (its set speed, v tan(steer) / wheelbase), to
//!                                         Nav2's velocity smoother, collision_monitor, then
//!                                         /drivers/nav/cmd_vel
//!             car_topic ('' = none; navigation.launch.py car_command:=true: /drivers/nav/follower/car_cmd)
//!                                         ackermann_msgs/AckermannDriveStamped, beside each
//!                                         twist with its stamp: the speed and the MPC's own
//!                                         steering angle (held through a stop; 1 Dec); while
//!                                         it tracks a trajectory, its acceleration at the foot
//!                                         (else 0; ego ignores it until step 4)
//!             drivers/nav/track/status    diagnostic_msgs/DiagnosticStatus, every tick: the
//!                                         same keys as the Python mpc_lag had
//!             drivers/nav/lag_aware       std_msgs/Bool, reliable, transient local, depth 1:
//!                                         true while a path runs (it models the lags itself,
//!                                         so ego's lead stays off), false when it ends, at
//!                                         start and at exit
//! Serves      nothing else; calls nothing.
//! Parameters  read once at start (config/mpc.yaml, and navigation.launch.py's
//!             vehicle.mpc_params: nav2.yaml, vehicle.yaml, ego.yaml): see the README.
//!
//! Reversing  (TODO 213) a path is cut at its cusps (mpc-core's `gears`): a backwards
//!             stretch is given to the MPC mirrored (the car turned round, its speed and
//!             steering negated) and driven backwards at max_reverse_speed at most (0: a
//!             path that reverses is refused, INVALID_PATH). The car is held at 0 within
//!             0.3 m of a cusp; the next stretch is taken once it stands there (under
//!             0.05 m/s), or after standing 2 s within 1.5 m. The goal is checked on the
//!             last stretch only; the progress check starts again at each stretch.
//!
//! Corridor   (Ben, 26 Nov; a challenger, off unless corridor.lane_map is set: the
//!             launch's mpc_corridor:=true) the lane map (a lanes.yaml, read once at
//!             start) gives each forward stretch the room each side to its lane's two
//!             lines, less half the car (corridor.half_width, vehicle.yaml's) and
//!             corridor.margin; e_y is costed only outside it. No lane there, or
//!             backwards: the ±tube. The status gains corridor_left_m, corridor_right_m.
//!             corridor.lanemap (a tiles folder; the launch's lanemap:=) instead: the
//!             lane layer's lanes, loaded whole and validated (the lane layer plan, step 5).
//!
//! Calm       always on (config/mpc.yaml): mpc.reference smooth, the path
//!             smoothed over +-mpc.smooth_window m (2.0) before the MPC follows it, so
//!             a lattice's small steps don't steer; mpc.lateral_jerk (0.1; 0.03 unset), a cost on
//!             the sideways jerk along the plan.
//!
//! Barriers   always on: each thing heard is a keep-out circle (its width, the car's
//!             barriers.body_radius and barriers.margin) the plan may only creep up to,
//!             and a stop asked while there is still room. Forward stretches only. A
//!             circle the car is already inside (a thing came close: a car passing,
//!             5 Dec) checks the body's box (barriers.half_length, half_width) instead:
//!             it may drive on past or away, never nearer than the thing and the margin.
//!             The status gains barrier_m, barrier_slack_m2, barrier_stop.
//!
//! navigation.launch.py tracker:=mpc starts it. Everything
//! after cmd_vel_nav is unchanged. The maths is the `mpc-core` crate (`Geared`); the map
//! correction and Nav2's goal and progress checks are `follow-core`'s; this
//! file only moves messages.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/mpc/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use rclrs::{Context, CreateBasicExecutor};

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    mpc_node::run(&mut executor)
}
