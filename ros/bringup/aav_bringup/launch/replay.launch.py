"""
Re-run localization (and optionally Nav2) on a recorded drive, on any laptop.

  ros2 launch aav_bringup replay.launch.py [nav:=false]
  ros2 bag play <bag> --clock --topics /vehicle/odom /sensors/imu/data_raw \
      /sensors/gps/fix /sensors/gps/fix_velocity /tf_static

A bag from the simulator carries simulated time, so play its own /clock instead of
--clock:
  ros2 bag play <bag> --topics /clock /vehicle/odom /sensors/imu/data_raw \
      /sensors/gps/fix /sensors/gps/fix_velocity /tf_static

The bag (tools/record.sh) supplies the raw inputs and the clock; this file runs the
same IMU filter and EKFs as the car, so a config change can be tried on yesterday's
drive. To replay a drive's COMMANDS into the car instead, see tools/replay_commands.sh.

With virtual_things:=true (the peer-to-peer world, step 7) it runs aav_peer's
virtual_things on the bag's /world/virtual/bodies (the others' bodies as the car heard
them), so the virtual scan, list and markers are made again; with nav:=true navigation
reads them too. Play the bodies, not the bag's own virtual outputs:
  ros2 bag play <bag> --clock --topics ... /world/virtual/bodies

It also says, latched, on /system/source, that the sensors are a recording (REPLAY), so
the HUD shows a REPLAY banner: `ros2 topic pub` as the node replay_source.
"""

import os

from aav_description import vehicle
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# /system/source: what the bag plays (aav_interfaces/SensorSource REPLAY = 3). A bag of the
# car on its stands is announced REPLAY too, never STANDS (4): STANDS is live data only.
REPLAYED = (('odometry', '/vehicle/odom'), ('imu', '/sensors/imu/data_raw'),
            ('gps', '/sensors/gps/fix'))
ANNOUNCEMENT = ('{announcer: replay_source, sensors: ['
                + ', '.join(f"{{name: {n}, topic: '{t}', source: 3}}" for n, t in REPLAYED)
                + ']}')


def launch_setup(context):
    def share(p):
        return FindPackageShare(p).perform(context)

    def include(package, launch_file, **args):
        return IncludeLaunchDescription(
            os.path.join(share(package), 'launch', launch_file),
            launch_arguments={**args, 'use_sim_time': 'true'}.items())

    actions = [
        include('aav_description', 'description.launch.py'),
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
             name='imu_filter_madgwick',
             parameters=[os.path.join(share('aav_sensors'), 'config', 'imu_filter.yaml'),
                         {'use_sim_time': True}],
             remappings=[('imu/data_raw', '/sensors/imu/data_raw'),
                         ('imu/data', '/sensors/imu/data')]),
        include('aav_localization', 'localization.launch.py'),
        # The sensor mux checks that only the bag plays the sensors (REPLAY). No output
        # mux: a replay drives nothing.
        IncludeLaunchDescription(
            os.path.join(share('aav_io_mux'), 'launch', 'io_mux.launch.py'),
            launch_arguments={'target': '', 'source': 'replay'}.items()),
        # Latched, and again every 10 s (a late subscriber gets it either way).
        ExecuteProcess(name='replay_source', output='log', cmd=[
            'ros2', 'topic', 'pub', '-n', 'replay_source', '-r', '0.1',
            '--qos-reliability', 'reliable', '--qos-durability', 'transient_local',
            '--qos-depth', '1', '/system/source', 'aav_interfaces/msg/DataSource',
            ANNOUNCEMENT]),
    ]
    virtual = LaunchConfiguration('virtual_things').perform(context).lower() == 'true'
    if virtual:
        actions.append(virtual_things_node())
    if LaunchConfiguration('nav').perform(context).lower() == 'true':
        actions.append(include('aav_navigation', 'navigation.launch.py',
                               virtual_things=str(virtual).lower()))
    return actions


def virtual_things_node():
    """Return aav_peer's virtual_things on the bag's bodies, on the bag's clock."""
    cfg = vehicle.load()
    body = cfg['vehicle']['body']
    shape = {k: float(body[k]) for k in ('length', 'width', 'height', 'rear_overhang')}
    return Node(package='aav_peer', executable='virtual_things', name='virtual_things',
                output='screen',
                parameters=[{**shape, 'braking': float(cfg['actuators']['max_brake']),
                             'start_on': True, 'use_sim_time': True}])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('virtual_things', default_value='false',
                              description="true: virtual_things on the bag's "
                                          '/world/virtual/bodies (aav_peer)'),
        OpaqueFunction(function=launch_setup),
    ])
