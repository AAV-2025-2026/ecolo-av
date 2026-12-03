"""
Every node a launch file would start, its included files' too, without starting any.

For the launch tests: a launch file's own setup returns Nodes and IncludeLaunchDescriptions;
expand() opens each include as `ros2 launch` would (its arguments set into the same
launch configuration, its declared defaults, its OpaqueFunctions run), and keeps the
Nodes and processes it finds. Nothing is executed: no process, no ROS.
"""

from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration,
                            TimerAction)
from launch.utilities import perform_substitutions
from launch_ros.actions import Node


def expand(entities, context):
    """Return the Nodes and processes `entities` start, depth first, includes opened."""
    found = []
    for entity in entities or []:
        condition = getattr(entity, 'condition', None)
        if condition is not None and not condition.evaluate(context):
            continue
        if isinstance(entity, ExecuteProcess):      # a Node is one too
            found.append(entity)
        elif isinstance(entity, TimerAction):
            found += expand(entity.actions, context)
        elif isinstance(entity, (LaunchDescription, IncludeLaunchDescription, OpaqueFunction,
                                 DeclareLaunchArgument, SetLaunchConfiguration, GroupAction)):
            found += expand(entity.visit(context), context)
    return found


def identity(action):
    """Return a node's (package, executable, name); a process's ('', '', name)."""
    context = LaunchContext()
    if isinstance(action, Node):
        return (action.node_package, action.node_executable, action._Node__node_name)
    return ('', '', perform_substitutions(context, action.name))


def node_set(entities, context):
    """Return every (package, executable, name) `entities` start, includes opened."""
    return {identity(a) for a in expand(entities, context)}
