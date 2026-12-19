"""
A node's own config file must not set what navigation.launch.py sets for it.

An entry under the node's own name beats the launch file's value whenever the launch
also sets a global parameter (use_sim_time): ego.launch.py found it first. Until 14 Nov
MPPI's own file set costmap_topic, so with costmap:=own it read Nav2's costmap topic,
which nobody published, and drove blind to it. No ROS needed.
"""

from pathlib import Path
import sys

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
ROS = PACKAGE.parents[1]
sys.path.insert(0, str(ROS / 'bringup' / 'aav_description'))
from aav_description import vehicle  # noqa: E402, I100 - from the source tree, above

# What the launch file adds beside vehicle.mpc_params (part_follower.launch.py).
MPC_EXTRA = {'use_sim_time', 'map_correction', 'car_topic', 'trajectory_topic',
             'corridor.lane_map', 'corridor.lanemap', 'corridor.half_width', 'barriers.topic'}


def flat(params, prefix=''):
    """Return a file's parameter names as ROS sees them: nested blocks as `a.b`."""
    names = set()
    for key, value in params.items():
        if isinstance(value, dict):
            names |= flat(value, f'{prefix}{key}.')
        else:
            names.add(prefix + key)
    return names


def test_flat_names_the_nested_parameters():
    # mpc.speed_loop (TODO 163) is the launch's: a nested key in a file must count.
    assert flat({'a': 1, 'mpc': {'speed_loop': 'x', 'q': [1]}}) == \
        {'a', 'mpc.speed_loop', 'mpc.q'}


def test_mpc_yaml_sets_nothing_the_launch_sets():
    own = yaml.safe_load((ROS / 'control' / 'aav_mpc' / 'config' / 'mpc.yaml')
                         .read_text())['mpc']['ros__parameters']
    nav2 = yaml.safe_load((PACKAGE / 'config' / 'nav2.yaml').read_text())
    cfg = vehicle.load(ROS / 'bringup' / 'aav_description' / 'config' / 'vehicle.yaml')
    ego = yaml.safe_load((ROS / 'control' / 'aav_ego' / 'config' / 'ego.yaml')
                         .read_text())['ego']['ros__parameters']
    launch = set(vehicle.mpc_params(nav2, cfg, ego)) | MPC_EXTRA
    both = sorted(flat(own) & launch)
    assert not both, f'config/mpc.yaml sets what the launch sets (the file wins): {both}'
