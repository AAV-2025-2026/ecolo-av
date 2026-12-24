"""scripted.launch.py: the driver's top speed, whatever the launch files before it were given."""

import os

import pytest

try:
    from ament_index_python.resources import has_resource
    from launch import LaunchContext
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
except ImportError:
    LaunchContext = None

# Pixi's Jazzy alone (bare tools/test.sh) has no aav_scripted: it needs the workspace sourced.
pytestmark = pytest.mark.skipif(
    LaunchContext is None or not has_resource('packages', 'aav_scripted'),
    reason='needs the workspace sourced: colcon test')

LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch', 'scripted.launch.py')


def top_speed(**before):
    """Return the driver's max_speed when `before` is already set by earlier launch files."""
    context = LaunchContext()
    context.launch_configurations.update(before)
    for entity in PythonLaunchDescriptionSource(LAUNCH).get_launch_description(context).entities:
        if isinstance(entity, Node):
            return evaluate_parameters(context, entity._Node__parameters)[1]['max_speed']
        entity.execute(context)
    raise AssertionError('no node')


def test_an_earlier_files_max_speed_never_reaches_the_scripted_driver():
    # car.launch.py and sim.launch.py leave max_speed empty, and a launch file's arguments
    # stay set for the files included after it.
    assert top_speed() == 2.0
    assert top_speed(max_speed='') == 2.0
    assert top_speed(max_speed='0.3') == 2.0
    assert top_speed(scripted_max_speed='3.0') == 3.0
