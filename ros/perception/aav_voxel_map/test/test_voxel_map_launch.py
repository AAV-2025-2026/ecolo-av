"""aav_voxel_map's voxel_map.launch.py: the node alone, its car numbers from vehicle.yaml."""

import importlib.util
import os

import pytest

# Not pytest.importorskip: ROS's launch_testing plugin would skip the whole folder.
try:
    from aav_description import vehicle
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    vehicle = None

pytestmark = pytest.mark.skipif(vehicle is None, reason='needs ROS sourced: colcon test')


def load():
    path = os.path.join(get_package_share_directory('aav_voxel_map'), 'launch',
                        'voxel_map.launch.py')
    spec = importlib.util.spec_from_file_location('voxel_map_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_node_alone_takes_the_cars_numbers():
    cfg = vehicle.load()
    given = load().parameters(cfg, lod_every='2')
    assert given['lidar_xyz'] == [float(x) for x in cfg['sensors']['lidar_link']['xyz']]
    assert len(given['body']) == 3 and given['lod_every'] == 2
    # No baked place unless asked; the Lab's room is baked in base_link.
    assert (given['background'], given['background_frame']) == ('', 'base_link')
    lab = load().parameters(cfg, background='/lab/voxels', background_frame='base_link')
    assert lab['background'] == '/lab/voxels'
    assert given['min_height'] < given['max_height']
    assert given['use_sim_time'] is False
