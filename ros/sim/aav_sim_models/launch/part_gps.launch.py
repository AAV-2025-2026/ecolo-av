"""
A virtual car's GPS part alone: the gps slot of a car file (the digital twin, step 2).

  ros2 launch aav_sim_models part_gps.launch.py [gps_part:=real|world|off]
      [use_sim_time:=true] [gps_announce_delay:=0.0]

ravensim.launch.py includes this file, so the GPS starts exactly as before; with
keeper_slots naming gps (sim.launch.py keeper:=true), the parts keeper starts it alone
instead, as one slot's process group (docs/designs/2026-12-03_digital-twin.md, sections
4 and 5).

  gps_part:=real    sim_gps as always (the default): Ravensim's fix, a 0.5 m
                    covariance, the Doppler velocity with 0.05 m/s noise
  gps_part:=world   sim_gps with gps_stddev 0 and gps_speed_stddev 0: no velocity
                    noise, a zero covariance. ravensim.launch.py also turns Ravensim's
                    own GPS noise off for it (simulator's gps_noise false; physics and
                    sensor parts, step 2), plain or measured. That is set when the
                    simulator starts: the parts keeper swapping to world later turns off
                    only sim_gps's

Under sensor_noise:=measured sim_gps passes on the simulator's status (FIX or NO_FIX)
and covariance, and sends no fix_velocity without a fix (sim_gps.py).
  gps_part:=off     nothing: no /sensors/gps/fix (the sensor watchdog then holds the car)

sim_gps announces itself SIM on /system/source. gps_announce_delay (s, 0: at once) is for
a test: a part whose announcement comes late (test_parts_keeper.py).

The antenna's place is vehicle.yaml's gps_link. sim_gps subscribes vehicle/sim/navsat and
/vehicle/sim/truth and publishes /sensors/gps/fix and /sensors/gps/fix_velocity
(aav_sim_models sim_gps.py).
"""

from aav_description import vehicle, watching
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
    delay = float(LaunchConfiguration('gps_announce_delay').perform(context) or 0.0)
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    # Rust (aav_sim_nodes): namespace='/' so these dicts reach it as they reach Python.
    return [Node(package='aav_sim_nodes', executable='sim_gps', name='sim_gps', namespace='/',
                 parameters=[{'antenna_x': float(mount[0]), 'antenna_y': float(mount[1]),
                              'announce_delay': delay, **noise},
                             {'use_sim_time': sim_time}, watched(context)])]


def watched(context):
    """
    Return watch:= and trace:= as node parameters (aav_watch).

    The parts keeper's own launch of this file is out of sim.launch.py's SetParameter's
    reach, so they come as its arguments; not declared here, so a parent's reach it too.
    """
    return watching.node_parameters(
        watching.from_configurations(context.launch_configurations))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gps_part', default_value=GPS_PARTS[0],
                              description='real (sim_gps as always), world (no noise) or '
                                          'off (no GPS)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gps_announce_delay', default_value='0.0',
                              description='s before sim_gps announces itself on '
                                          '/system/source: 0, at once (a test sets more)'),
        OpaqueFunction(function=gps_nodes),
    ])
