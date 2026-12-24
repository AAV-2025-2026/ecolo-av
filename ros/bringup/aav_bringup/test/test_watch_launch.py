"""
One switch watches a whole run: watch:= and trace:= (aav_watch, the design's step 6).

docs/designs/2026-12-21_watching-ros.md: step 5 measures the same run on and off.

Each test opens the launch as `ros2 launch` would (launch_tree's walk, includes opened),
carrying out every SetParameter on the way, and reads the node parameters each node would
start with. On (watch's default since 23 Dec, step 5), every node gets watch:=true, those
in the included files too, and the nodes started as processes or by the parts keeper get
it by hand; watch:=false sets nothing. Nothing starts: no ROS, no simulator.
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration,
                            TimerAction)
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, SetParameter
from launch_ros.utilities import evaluate_parameters
import pytest


def load(package, name):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


SIM = load('aav_bringup', 'sim.launch.py')
CAR = load('aav_bringup', 'car.launch.py')
NAV = load('aav_navigation', 'navigation.launch.py')
DETECTOR = load('aav_detector', 'detector.launch.py')
FOLLOWER = load('aav_navigation', 'part_follower.launch.py')
GPS = load('aav_sim_models', 'part_gps.launch.py')
IMU = load('aav_sim_models', 'part_imu.launch.py')
EMPTY_MAP = os.path.join(get_package_share_directory('aav_navigation'), 'maps', 'empty.yaml')

# The Rust nodes step 5 measures in a simulated run: each must get the switch.
WATCHED_IN_SIM = {'run_info', 'behaviour', 'simulator', 'sim_adapter', 'sim_imu', 'sim_gps'}


def context_for(launch_file, **args):
    """Return a launch context with the file's defaults, and these arguments on top."""
    context = LaunchContext()
    for declared in launch_file.generate_launch_description().get_launch_arguments():
        if declared.default_value is not None:
            context.launch_configurations[declared.name] = perform_substitutions(
                context, declared.default_value)
    context.launch_configurations.update(args)
    return context


def walk(entities, context, found):
    """Add (each node or process, the global parameters it would start with) to found."""
    for entity in entities or []:
        condition = getattr(entity, 'condition', None)
        if condition is not None and not condition.evaluate(context):
            continue
        if isinstance(entity, SetParameter):
            entity.visit(context)
        elif isinstance(entity, ExecuteProcess):      # a Node is one too
            given = dict(context.launch_configurations.get('global_params', []))
            found.append((entity, {k[0] if isinstance(k, tuple) else k: v
                                   for k, v in given.items()}))
        elif isinstance(entity, TimerAction):
            walk(entity.actions, context, found)
        elif isinstance(entity, (LaunchDescription, IncludeLaunchDescription, OpaqueFunction,
                                 DeclareLaunchArgument, SetLaunchConfiguration, GroupAction)):
            walk(entity.visit(context), context, found)
    return found


def opened(launch_file, setup, **args):
    """Return [(node or process, its global parameters)] for the launch, includes opened."""
    context = context_for(launch_file, **args)
    return walk(setup(context), context, []), context


def global_switches(given):
    """Return the watch switches among a node's global parameters, by name."""
    return {name: value for name, value in given.items() if name in ('watch', 'trace')}


def node_name(action):
    return action._Node__node_name if isinstance(action, Node) else None


def test_watch_on_by_default_and_off_sets_nothing():
    found, _ = opened(SIM, SIM.launch_setup)
    nodes = {node_name(a): given for a, given in found if isinstance(a, Node)}
    assert WATCHED_IN_SIM <= set(nodes)
    assert all(global_switches(given) == {'watch': True} for given in nodes.values())
    found, _ = opened(SIM, SIM.launch_setup, watch='false')
    assert found
    assert all(global_switches(given) == {} for _, given in found)


def test_watch_true_reaches_every_node_the_simulated_run_starts():
    found, _ = opened(SIM, SIM.launch_setup, watch='true')
    nodes = {node_name(a): given for a, given in found if isinstance(a, Node)}
    assert WATCHED_IN_SIM <= set(nodes)
    for name, given in nodes.items():
        assert global_switches(given) == {'watch': True}, name


def test_trace_rides_with_watch_and_both_reach_the_navigation_nodes():
    found, _ = opened(SIM, SIM.launch_setup, watch='true', trace='true')
    nodes = [a for a, _ in found if isinstance(a, Node)]
    # The navigation group (or its nodes), from navigation.launch.py, included.
    assert any(a.node_executable in ('nav_group', 'mpc') for a in nodes)
    assert all(global_switches(given) == {'watch': True, 'trace': True}
               for a, given in found if isinstance(a, Node))


@pytest.mark.parametrize('launch_file', [SIM, NAV])
def test_anything_but_true_or_false_stops_the_launch(launch_file):
    setup = SIM.launch_setup if launch_file is SIM else NAV.nodes
    with pytest.raises(ValueError, match='watch:=yes'):
        opened(launch_file, setup, watch='yes', map=EMPTY_MAP)


def test_navigation_alone_sets_it_for_its_own_nodes():
    found, _ = opened(NAV, NAV.nodes, watch='true', map=EMPTY_MAP)
    assert found
    assert all(global_switches(given) == {'watch': True} for _, given in found)
    found, _ = opened(NAV, NAV.nodes, watch='false', map=EMPTY_MAP)
    assert all(global_switches(given) == {} for _, given in found)


def test_the_car_sets_it_first_and_only_when_asked():
    actions = CAR.launch_setup(context_for(CAR, machine='all', watch='true'))
    first = actions[0]
    assert isinstance(first, SetParameter)
    assert perform_substitutions(LaunchContext(), list(first.name)) == 'watch'
    assert first.value is True
    off = CAR.launch_setup(context_for(CAR, machine='all', watch='false'))
    assert not any(isinstance(a, SetParameter) for a in off)
    default = CAR.launch_setup(context_for(CAR, machine='all'))
    assert isinstance(default[0], SetParameter) and default[0].value is True


def test_the_car_passes_its_switch_to_the_detector_and_the_streams_unchanged():
    # car.launch.py gives an included file every argument it declares, at its default; the
    # detector's and the streams' launch files declare no watch:=, so the car's own reaches
    # them (their processes are out of SetParameter's reach).
    for package, name in (('aav_detector', 'detector.launch.py'),
                          ('aav_camera_stream', 'camera_stream.launch.py')):
        declared = load(package, name).generate_launch_description().get_launch_arguments()
        assert not {'watch', 'trace'} & {d.name for d in declared}, name


def test_the_detector_process_gets_it_on_its_command_line(monkeypatch, tmp_path):
    model = tmp_path / 'model.onnx'
    model.write_text('')
    program = tmp_path / 'detector'
    program.write_text('')
    monkeypatch.setattr(DETECTOR, 'program', lambda: str(program))
    monkeypatch.setattr(DETECTOR.vehicle, 'detector_problem', lambda *a: '')

    def command(**args):
        context = context_for(DETECTOR, model=str(model), **args)
        process = next(a for a in DETECTOR.detector(context) if isinstance(a, ExecuteProcess))
        return [perform_substitutions(context, part) for part in process.cmd]

    assert 'watch:=true' not in command(watch='false')
    on = command()
    assert on[on.index('watch:=true') - 1] == '-p'


def test_the_parts_keeper_gives_each_part_it_holds_the_switch():
    found, _ = opened(SIM, SIM.launch_setup, keeper='true', watch='true')
    keeper = next(a for a, _ in found if node_name(a) == 'parts_keeper')
    entries = list(evaluate_parameters(LaunchContext(), keeper._Node__parameters)[0][
        'arguments'])
    held = {e.split(' ', 1)[0] for e in entries}
    assert held == {'gps', 'imu', 'follower'}
    assert {f'{slot} watch:=true' for slot in held} <= set(entries)
    found, _ = opened(SIM, SIM.launch_setup, keeper='true', watch='false')
    keeper = next(a for a, _ in found if node_name(a) == 'parts_keeper')
    entries = evaluate_parameters(LaunchContext(), keeper._Node__parameters)[0]['arguments']
    assert not any('watch:=true' in e for e in entries)
    assert {f'{slot} watch:=false' for slot in held} <= set(entries)


@pytest.mark.parametrize('part, setup', [(FOLLOWER, 'follower'), (GPS, 'gps_nodes'),
                                         (IMU, 'imu_nodes')])
def test_a_part_launched_alone_by_the_keeper_takes_the_switch_as_an_argument(part, setup):
    def given(**args):
        context = context_for(part, **args)
        (node,) = getattr(part, setup)(context)
        merged = {}
        for p in evaluate_parameters(context, node._Node__parameters):
            if isinstance(p, dict):
                merged.update(p)
        return global_switches(merged)

    assert given(watch='false') == {}
    assert given() == {'watch': True}
    assert given(watch='true') == {'watch': True}
    assert given(watch='true', trace='true') == {'watch': True, 'trace': True}
