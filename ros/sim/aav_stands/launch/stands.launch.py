"""
The stands model: the real car on its stands, thinking it drives on the campus (step 7).

  ros2 launch aav_stands stands.launch.py [world:=] [start_x:= start_y:= start_yaw:=]
      [use_sim_time:=false]

car.launch.py stands_twin:=true includes this on the machine with the lidar (the Orin;
DQ6, Ben 3 Dec: the Orin may run a simulation, it still draws nothing); sim.launch.py
stands_twin:=true includes it for the virtual check (the simulator's car on its stands
plays the real one). docs/designs/2026-12-03_digital-twin.md, section 8.

  stands_twin   /vehicle/odom + /ego/actuator_cmd -> /vehicle/sim/truth, imu, navsat
  lidar_merge   /sensors/lidar/points_raw + /vehicle/sim/truth -> /sensors/lidar/points,
                /system/lidar_merge
  sim_imu       /vehicle/sim/imu -> /sensors/imu/data_raw (announced STANDS)
  sim_gps       /vehicle/sim/navsat -> /sensors/gps/fix (announced STANDS)

world: the campus's SDF file; empty, config/stands.yaml's (~/aav/maps/campus/campus.sdf,
copied there by pixi run campus --to-orin), else this computer's maps/campus/campus.sdf.
start_x, start_y, start_yaw: where the twin starts; empty, place.yaml's start beside the
world (pixi run campus writes it), else 0.
"""

import os

from aav_description import vehicle
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# Where the campus is on a laptop (pixi run campus), when the config's isn't there.
LOCAL_CAMPUS = os.path.join('maps', 'campus', 'campus.sdf')


def settings(path=None):
    """Return config/stands.yaml as a dict."""
    path = path or os.path.join(get_package_share_directory('aav_stands'), 'config',
                                'stands.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def campus_world(given, configured):
    """Return the campus's SDF file: given, else the config's, else this computer's."""
    for path in (given, configured, LOCAL_CAMPUS):
        if path and os.path.isfile(os.path.expanduser(path)):
            return os.path.abspath(os.path.expanduser(path))
    raise ValueError(f'stands: no campus world ({given or configured}). Build it with '
                     '`pixi run campus`; on the Orin, `pixi run campus --to-orin` from a '
                     'laptop')


def start_pose(world, given):
    """Return (x, y, yaw): each given, else place.yaml's start beside the world, else 0."""
    place = os.path.join(os.path.dirname(world), 'place.yaml')
    start = {}
    if os.path.isfile(place):
        with open(place) as f:
            start = (yaml.safe_load(f) or {}).get('start', {})
    keys = ('x', 'y', 'yaw')
    return tuple(float(g) if str(g).strip() else float(start.get(k, 0.0))
                 for g, k in zip(given, keys))


def flat_boxes(boxes):
    """Return the cut boxes as one flat list, six numbers a box (checked)."""
    flat = []
    for box in boxes or []:
        if len(box) != 6:
            raise ValueError(f'stands.yaml cut_boxes: six numbers a box, not {box}')
        flat += [float(n) for n in box]
    return flat


def model_paths():
    """model://: aav_sim_models's models, as Ravensim reads them."""
    return [os.path.join(get_package_share_directory('aav_sim_models'), 'models')]


def stands_nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    config = settings()
    world = campus_world(arg('world').strip(), config.get('world', ''))
    start = start_pose(world, (arg('start_x'), arg('start_y'), arg('start_yaw')))
    car = vehicle.load()
    v, mounts = car['vehicle'], car['sensors']
    sim_time = {'use_sim_time': arg('use_sim_time').lower() == 'true'}

    def mount(link, part):
        return [float(n) for n in mounts[link][part]]

    models = ':'.join(model_paths())
    merge = {'world': world, 'models': models,
             'lidar_xyz': mount('lidar_link', 'xyz'), 'lidar_rpy': mount('lidar_link', 'rpy'),
             'near_radius': float(config['near_radius']),
             'max_gap': float(config['max_gap'])}
    boxes = flat_boxes(config.get('cut_boxes'))
    if boxes:
        merge['cut_boxes'] = boxes
    gps = mount('gps_link', 'xyz')
    return [
        Node(package='aav_stands', executable='stands_twin', name='stands_twin', namespace='/',
             parameters=[{'world': world, 'models': models,
                          'vehicle_yaml': vehicle.config_path(),
                          'start_x': start[0], 'start_y': start[1], 'start_yaw': start[2],
                          'wheelbase': float(v['wheelbase']), 'track': float(v['track']),
                          'wheel_radius': float(v['wheel_diameter']) / 2.0,
                          'imu_xyz': mount('imu_link', 'xyz'),
                          'imu_rpy': mount('imu_link', 'rpy'),
                          'gps_xyz': gps,
                          'wheel_timeout': float(config['wheel_timeout'])}, sim_time]),
        Node(package='aav_stands', executable='lidar_merge', name='lidar_merge', namespace='/',
             parameters=[merge, sim_time]),
        # The IMU and GPS stand-ins, as in Ravensim, on the twin's readings. Both say
        # they are STANDS.
        Node(package='aav_sim_nodes', executable='sim_imu', name='sim_imu', namespace='/',
             parameters=[{'imu_x': mount('imu_link', 'xyz')[0], 'source': 'stands'},
                         sim_time]),
        Node(package='aav_sim_nodes', executable='sim_gps', name='sim_gps', namespace='/',
             parameters=[{'antenna_x': gps[0], 'antenna_y': gps[1], 'source': 'stands'},
                         sim_time]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='',
                              description="the campus's SDF file (empty: stands.yaml's, else "
                                          'maps/campus/campus.sdf here)'),
        DeclareLaunchArgument('start_x', default_value=''),
        DeclareLaunchArgument('start_y', default_value=''),
        DeclareLaunchArgument('start_yaw', default_value='',
                              description="the twin's start (empty: place.yaml's)"),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='false on the car (wall time); true for the '
                                          'virtual check in the simulator'),
        OpaqueFunction(function=stands_nodes),
    ])
