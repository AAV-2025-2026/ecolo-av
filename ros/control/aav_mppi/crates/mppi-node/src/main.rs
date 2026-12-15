//! mppi: MPPI that knows the actuators' lag, in Nav2's controller_server's FollowPath place.
//!
//! Action      follow_path                 nav2_msgs/action/FollowPath: the navigator's, a new
//!                                         goal each time the planner replans (the newest
//!                                         replaces the last without a stop)
//! Subscribes  localization/odom/local     nav_msgs/Odometry (odom_topic): the pose in odom
//!                                         and the speed
//!             /tf                         tf2_msgs/TFMessage: map -> odom. Held, and moved
//!                                         toward the newest at most map_correction_speed m/s
//!                                         and map_correction_turn_rate rad/s (TODO 186:
//!                                         follow in odom, correct slowly); each new path
//!                                         comes into odom by the held one, and the running
//!                                         path moves with it. map_correction false (the
//!                                         launch's map_correction:=newest) or rates 0: the
//!                                         newest, once a path
//!             vehicle/steering, vehicle/throttle, vehicle/brake
//!                                         aav_interfaces/ActuatorState: the measured levels,
//!                                         while fresh (measured_timeout); else the model's own
//!             local_costmap/costmap_raw   nav2_msgs/Costmap (costmap_topic): for CostCritic
//!                                         and the path's clear points (use_costmap); older
//!                                         than costmap_timeout: zero, held up to
//!                                         costmap_wait for a current one, then the path
//!                                         fails
//!             /world/road_ahead            aav_interfaces/RoadAhead (road_ahead_topic; empty: off), map:
//!                                         the lane's line and edges, moved into odom by the
//!                                         held map -> odom, for LaneCritic while fresh
//!                                         (road_ahead_timeout); NaN edges or stale: no lane.
//!                                         State WAIT, reason moving (the behaviour holds
//!                                         the car for something moving near): the
//!                                         progress check waits
//!             /world/trajectory           aav_interfaces/Trajectory (trajectory_topic; empty:
//!                                         off; navigation.launch.py reference:=trajectory),
//!                                         map: while fresh (road_ahead_timeout), its planned
//!                                         speed from the car's foot on it is the speed
//!                                         reference along the horizon in vx_max's place (the
//!                                         line followed stays the path's), and its accel at
//!                                         the foot goes in the car command. Stale or empty:
//!                                         vx_max, as before (logged once on each change)
//! Publishes   cmd_vel_nav                 geometry_msgs/TwistStamped, at rate_hz while a path
//!                                         runs: (v, v tan(steer) / wheelbase), to Nav2's
//!                                         velocity smoother, collision_monitor, then
//!                                         /drivers/nav/cmd_vel
//!             car_topic ('' = none; navigation.launch.py car_command:=true: /drivers/nav/follower/car_cmd)
//!                                         ackermann_msgs/AckermannDriveStamped, beside each
//!                                         twist with its stamp: the speed and MPPI's own
//!                                         steering angle, no atan needed (1 Dec); while it
//!                                         tracks a trajectory, its acceleration at the foot
//!                                         (else 0; ego ignores it until step 4)
//!             drivers/nav/track/status    diagnostic_msgs/DiagnosticStatus, every tick: the
//!                                         same keys as aav_track's, plus the model and MPPI's
//!             drivers/nav/local_plan      nav_msgs/Path, odom, every tick: the poses MPPI's
//!                                         chosen sequence leads to (local_plan_topic), the
//!                                         screens' faint line (aav_ego look_ahead)
//!             drivers/nav/lag_aware       std_msgs/Bool, reliable, transient local, depth 1:
//!                                         true when a path starts with model lag (ego's lead
//!                                         must stay off while this drives), false when it
//!                                         ends and at start and exit (always false with model
//!                                         ideal). Named for the twist_mux slot it drives
//!                                         through: nav
//! Serves      nothing else; calls nothing.
//! Parameters  read once at start (config/mppi.yaml, and navigation.launch.py's from
//!             nav2.yaml, vehicle.yaml and ego.yaml): see the README. speed_loop: the
//!             spine's speed loop profile the car runs (default, smooth, firm: the lag
//!             model's PI; lqi: the shared car model), as sim.launch.py speed_loop:=
//!             (TODO 163); an unknown name is refused.
//!
//! navigation.launch.py tracker:=mppi (the default) starts it. With reversing:=true it reverses as Nav2's MPPI does (vx_min
//! below 0, enforce_path_inversion: it stops at each cusp, then follows the next stretch). Everything after cmd_vel_nav is unchanged. The maths is the
//! `mppi-core` crate; this file only moves messages.

use std::sync::Arc;

use anyhow::Result;
use rclrs::{Context, CreateBasicExecutor};

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    mppi_node::run(&mut executor)
}
