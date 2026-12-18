"""
One virtual vehicle that is not our car, from its vehicle file (RavenBody, level B).

    ros2 launch aav_sim_models vehicle.launch.py car_file:=<file> [world:=road]
        [start_x:=0 start_y:=0 start_yaw:=0] [real_time_factor:=1.0]

The vehicle file (`aav_description` `car_file.py`) names the body and its physics:
`body: {urdf: rover.urdf}` with `physics: diff_drive` (step 7; `pixi run robot`). Ravensim
then runs that body in the world: its outline, wheels and sensors from the URDF, its own
lidar and IMU, and it takes a TwistStamped on `/control/sim/cmd_vel` (`docs/join-the-world.md`,
level B), stopping 0.2 s after the last one. Our own car (`physics: car_model`) is
`sim.launch.py`'s, with the whole stack; this file refuses it.

Starts      aav_simulator simulator (physics, urdf, world, start), and nothing else: no stack
Run it only through `tools/ros.sh --local`: it publishes /clock.
"""

import os

from aav_description import car_file
from aav_sim_models import worlds
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROVER = os.path.join('robots', 'rover', 'rover.yaml')


def simulator(context):
    share = get_package_share_directory('aav_sim_models')
    path = LaunchConfiguration('car_file').perform(context) or os.path.join(share, ROVER)
    car = car_file.load(path)
    physics = car.get('physics', 'car_model')
    if physics == 'car_model':
        raise ValueError(f'{path}: physics car_model is our car: start it with sim.launch.py')
    urdf = car_file.body_path(car, path)
    if urdf is None:
        raise ValueError(f'{path}: physics {physics} needs body: {{urdf: <file>}}')
    world = worlds.world_file(share, LaunchConfiguration('world').perform(context))
    models = [os.path.join(share, 'models')] + [
        p for p in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep) if p]
    number = {k: float(LaunchConfiguration(k).perform(context))
              for k in ('start_x', 'start_y', 'start_yaw', 'real_time_factor')}
    return [Node(package='aav_simulator', executable='simulator', name='simulator',
                 output='screen',
                 parameters=[{'world': world, 'models': ':'.join(models),
                              'physics': physics, 'urdf': urdf, **number}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_file', default_value='',
                              description="a vehicle file (default: the sample rover's)"),
        DeclareLaunchArgument('world', default_value='road'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0'),
        OpaqueFunction(function=simulator),
    ])
