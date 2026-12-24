//! car_smoother: our velocity smoother for a car, in Nav2's velocity_smoother's place.
//!
//! Subscribes  cmd_vel              geometry_msgs/TwistStamped: the follower's command
//!                                  (navigation.launch.py remaps it to cmd_vel_nav); or,
//!                                  with car_command true, instead:
//!             cmd_car              ackermann_msgs/AckermannDriveStamped: the follower's car
//!                                  command (speed, steering angle; remapped to /drivers/nav/follower/car_cmd)
//!             odom_topic           nav_msgs/Odometry, only with feedback CLOSED_LOOP: the
//!                                  measured speed (the latest, not Nav2's average;
//!                                  older than velocity_timeout: not used, the last
//!                                  speed sent instead)
//! Publishes   cmd_vel_smoothed     geometry_msgs/TwistStamped, every 1/smoothing_frequency s
//!                                  while there is a command (remapped to /drivers/nav/cmd_vel
//!                                  or /control/cmd_vel_smoothed): the speed within the
//!                                  limits, the turn rate from where the wheels can be
//!             car_cmd_smoothed     ackermann_msgs/AckermannDriveStamped, only with
//!                                  car_command true: the same command as an angle, with
//!                                  the twist's stamp (its twin; remapped to
//!                                  /drivers/nav/car_cmd or into the stop zone)
//! Serves      nothing; calls nothing.
//! Parameters  Nav2's own, read once at start: smoothing_frequency, feedback, max_velocity,
//!             min_velocity, max_accel, max_decel, deadband_velocity, velocity_timeout,
//!             odom_topic, enable_stamped_cmd_vel (true only),
//!             stamp_smoothed_velocity_with_smoothing_time; and the car's: vehicle_yaml
//!             (the car model's numbers; '' = aav_description's), steering_rate (rad/s; 0 =
//!             vehicle.yaml's steer_rate), min_speed_for_steering (ego's); car_command
//!             (false): read the follower's car command (1 Dec, the trajectories design).
//!
//! Not a lifecycle node: it runs from the start. The maths is the `car-smoother` crate;
//! this file only moves messages.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/velocity_smoother/health (DiagnosticArray, 1 Hz).

use std::sync::Arc;

use anyhow::Result;
use rclrs::{Context, CreateBasicExecutor};

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    // Ctrl-C, or launch stopping us: stop spinning, and exit cleanly.
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    smoother_node::run(&mut executor)
}
