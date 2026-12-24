"""
Scripted driver: an action server that drives a speed profile into /drivers/scripted/cmd_vel.

  ros2 launch aav_scripted scripted.launch.py
  ros2 action send_goal /scripted_drive aav_interfaces/action/ScriptedDrive \
    "{target_speed: 1.0, acceleration: 0.5, deceleration: 1.0, hold_time: 5.0}" --feedback

scripted_max_speed:= (m/s, default 2.0): goals asking for more are refused. It lives here,
not in scripted.yaml, where the node's own entry would win over this value. Its name is its
own: a plain max_speed would take the value an earlier launch file was given (empty in
car.launch.py and sim.launch.py, which no float can be).
sim.launch.py raises it to its sim_speed:=, in the simulator only, so a check can ask
for more than 2 m/s (sim-check --tight-turn). The car keeps 2.0.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scripted_max_speed', default_value='2.0'),
        Node(
            package='aav_scripted',
            executable='scripted_driver',
            name='scripted_driver',
            # Rust (17 Dec): with a namespace launch's dict wins over scripted.yaml in rclrs.
            namespace='/',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('aav_scripted'), 'config', 'scripted.yaml']),
                {'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'max_speed': ParameterValue(LaunchConfiguration('scripted_max_speed'),
                                             value_type=float)},
            ],
        ),
    ])
