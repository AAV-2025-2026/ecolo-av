"""
part_localization.launch.py's start heading doubt (start_yaw_sigma:=) and ekf_global.yaml's gate.

No ROS runs: the launch file's own helpers and the config file, read.
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest
import yaml

SHARE = get_package_share_directory('aav_localization')


def load(name):
    path = os.path.join(SHARE, 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


PART = load('part_localization.launch.py')


def ekf_global():
    with open(os.path.join(SHARE, 'config', 'ekf_global.yaml')) as f:
        return yaml.safe_load(f)['ekf_global']['ros__parameters']


def doubt(sigma):
    context = LaunchContext()
    context.launch_configurations['start_yaw_sigma'] = sigma
    return PART.start_doubt(context)


def test_empty_keeps_the_files_doubt():
    assert doubt('') == {}


def test_a_known_start_sets_only_the_yaw():
    covariance = ekf_global()['initial_estimate_covariance']
    out = doubt('0.05')['initial_estimate_covariance']
    assert out[5] == pytest.approx(0.0025)
    assert [v for i, v in enumerate(out) if i != 5] == [
        float(v) for i, v in enumerate(covariance) if i != 5]


def test_a_doubt_must_be_above_zero():
    with pytest.raises(ValueError):
        doubt('0')


def test_the_gps_heading_is_gated():
    assert ekf_global()['imu1_pose_rejection_threshold'] == pytest.approx(5.0)
