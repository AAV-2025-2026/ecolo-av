"""
A virtual car's GPS part alone: the gps slot of a car file (the digital twin, step 2).

  ros2 launch aav_sim_models part_gps.launch.py [gps_part:=real|world|off]
      [use_sim_time:=true]

ravensim.launch.py includes this file, so the GPS starts exactly as before; the parts
keeper (step 3) will start it alone, as one slot's process group
(docs/designs/2026-12-03_digital-twin.md, sections 4 and 5).

  gps_part:=real    sim_gps as always (the default): Ravensim's fix, a 0.5 m
                    covariance, the Doppler velocity with 0.05 m/s noise
  gps_part:=world   sim_gps with gps_stddev 0 and gps_speed_stddev 0: no velocity
                    noise, a zero covariance
  gps_part:=off     nothing: no /sensors/gps/fix (the sensor watchdog then holds the car)

The antenna's place is vehicle.yaml's gps_link. sim_gps subscribes vehicle/sim/navsat and
/vehicle/sim/truth and publishes /sensors/gps/fix and /sensors/gps/fix_velocity
(aav_sim_models sim_gps.py).
"""

from aav_description import vehicle
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GPS_PARTS = ('real', 'world', 'off')


def check_gps_part(name):
    """Return gps_part:= checked: real, world or off."""
    name = name.strip().lower()
    if name not in GPS_PARTS:
        raise ValueError(f'gps_part:={name}: pick one of {", ".join(GPS_PARTS)}')
    return name


def gps_nodes(context):
    part = check_gps_part(LaunchConfiguration('gps_part').perform(context))
    if part == 'off':
        return []
    mount = vehicle.load()['sensors']['gps_link']['xyz']
    noise = {'gps_stddev': 0.0, 'gps_speed_stddev': 0.0} if part == 'world' else {}
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    return [Node(package='aav_sim_models', executable='sim_gps', name='sim_gps',
                 parameters=[{'antenna_x': float(mount[0]), 'antenna_y': float(mount[1]),
                              **noise},
                             {'use_sim_time': sim_time}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gps_part', default_value=GPS_PARTS[0],
                              description='real (sim_gps as always), world (no noise) or '
                                          'off (no GPS)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=gps_nodes),
    ])
