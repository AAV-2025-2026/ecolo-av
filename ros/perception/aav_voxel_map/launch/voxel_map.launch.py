"""
The one voxel map's node alone (aav_voxel_map voxel_map), without navigation.

For a profile such as the Lab on a bench with the real lidar. navigation.launch.py
voxel_map:=true starts the same node with the same parameters.

  ros2 launch aav_voxel_map voxel_map.launch.py [use_sim_time:=false] [lod_every:=5]
      [background:=] [background_frame:=base_link]

The lidar's mount and the car's outline come from vehicle.yaml; the band (min_height,
max_height: vehicle.obstacle_heights) as lidar_scan's. Without /localization/odom/local the
car is taken as still (a bench). Publishes /perception/voxel_map/cubes, ground, lod
(the map to look at: fine near, coarse far), status. background:= a baked voxels/
folder (the Lab's BAKE writes DIR/voxels/): the cubes not on it also go to
/perception/voxel_map/new; background_frame:= base_link (the Lab's room, the car still)
or map (a hall, the campus: placed with /localization/odom/global).
"""

from aav_description import vehicle
from aav_lidar.scan import body_box
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def parameters(cfg, lod_every=5, use_sim_time=False, background='',
               background_frame='base_link'):
    """Return the node's parameters from vehicle.yaml (cfg: vehicle.load())."""
    lidar = cfg['sensors']['lidar_link']
    low, high = vehicle.obstacle_heights(cfg['vehicle'])
    return {'use_sim_time': use_sim_time,
            'lidar_xyz': [float(x) for x in lidar['xyz']],
            'lidar_rpy': [float(x) for x in lidar['rpy']],
            'body': [float(x) for x in body_box(vehicle.footprint_points(cfg['vehicle']))],
            'min_height': float(low), 'max_height': float(high),
            'lod_every': int(lod_every), 'background': str(background),
            'background_frame': str(background_frame)}


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    return [Node(package='aav_voxel_map', executable='voxel_map', name='voxel_map',
                 output='screen',
                 parameters=[parameters(vehicle.load(), arg('lod_every'),
                                        arg('use_sim_time').lower() == 'true',
                                        arg('background'), arg('background_frame'))])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('lod_every', default_value='5',
                              description='clouds between two /perception/voxel_map/lod (5: '
                                          "2 Hz at the lidar's 10 Hz)"),
        DeclareLaunchArgument('background', default_value='',
                              description='a baked voxels/ folder (the Lab: DIR/voxels): the '
                                          'cubes not on it also on /perception/voxel_map/new'),
        DeclareLaunchArgument('background_frame', default_value='base_link',
                              description="the bake's frame: base_link (the Lab's room) or "
                                          'map (a hall, the campus)'),
        OpaqueFunction(function=nodes),
    ])
