"""
The car file (the digital twin, step 2): the default car files start exactly today's nodes.

docs/designs/2026-12-03_digital-twin.md, step 2. Each test opens every included launch
file (launch_tree.expand), as `ros2 launch` would, and compares what would start
(package, executable, name) with and without the default car file: the same nodes, but
for car_announcer, which only a car file starts. Nothing starts: no ROS, no simulator.
The part launch files (part_follower, part_gps, part_localization) are checked to start
their slot's node alone, as the parts keeper (step 3) will.
"""

import importlib.util
import os

from aav_description import car_file
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from launch_tree import expand, node_set
import pytest

ANNOUNCER = ('aav_parts', 'car_announcer', 'car_announcer')


def load(package, name):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


CAR = load('aav_bringup', 'car.launch.py')
SIM = load('aav_bringup', 'sim.launch.py')
FOLLOWER = load('aav_navigation', 'part_follower.launch.py')
GPS = load('aav_sim_models', 'part_gps.launch.py')
LOCALIZATION = load('aav_localization', 'part_localization.launch.py')


def context_for(launch_file, **args):
    """Return a launch context with the file's defaults, and these arguments on top."""
    context = LaunchContext()
    for declared in launch_file.generate_launch_description().get_launch_arguments():
        if declared.default_value is not None:
            context.launch_configurations[declared.name] = perform_substitutions(
                context, declared.default_value)
    context.launch_configurations.update(args)
    return context


def started(launch_file, **args):
    """Return every (package, executable, name) the launch would start, includes opened."""
    context = context_for(launch_file, **args)
    return node_set(launch_file.launch_setup(context), context)


def part(launch_file, **args):
    """Return the nodes a part launch file starts alone."""
    context = context_for(launch_file, **args)
    return expand(launch_file.generate_launch_description().entities, context)


@pytest.fixture
def nobody_there(monkeypatch):
    """Stand in for the domain check's probe, without ROS: nobody holds the domain."""
    from aav_io_mux import domains
    monkeypatch.setattr(domains, 'car_on', lambda domain: None)


@pytest.mark.parametrize('stack', ['ours', ''])
def test_the_virtual_car_file_starts_the_same_nodes(monkeypatch, nobody_there, stack):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    without = started(SIM, stack=stack)
    with_file = started(SIM, stack=stack, car_file=car_file.default_path('virtual'))
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in without
    assert ('aav_sim_models', 'sim_gps', 'sim_gps') in without
    assert ('robot_localization', 'ekf_node', 'ekf_global') in without
    assert with_file - without == {ANNOUNCER}
    assert without - with_file == set()


def test_the_real_car_file_starts_the_same_nodes_on_the_orin(monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    without = started(CAR, machine='orin')
    with_file = started(CAR, machine='orin', car_file=car_file.default_path('real'))
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in without
    assert ('robot_localization', 'ekf_node', 'ekf_global') in without
    assert with_file - without == {ANNOUNCER}
    assert without - with_file == set()


def a_car_file(tmp_path, kind, slots):
    path = tmp_path / 'car.yaml'
    path.write_text(f"name: test-1\ncolour: '#e6194b'\nkind: {kind}\nslots:\n{slots}")
    return str(path)


MPC_FOLLOWER = """  follower:
    part: mpc_lag_rs
    allowed: [mppi_lag, mpc_lag_rs]
    switch: tracker
    launch: aav_navigation/part_follower.launch.py
    topics: [/cmd_vel_nav]
"""


def test_a_car_files_part_reaches_the_launch_and_a_typed_switch_wins(
        monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path, 'virtual', MPC_FOLLOWER)
    nodes = started(SIM, car_file=path)
    assert ('aav_mpc_lag', 'mpc_lag_rs', 'mpc_lag_rs') in nodes
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') not in nodes
    typed = started(SIM, car_file=path, tracker='mppi_lag')
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in typed
    # A level typed by hand counts as typed: it wins over the car file too.
    by_level = started(SIM, car_file=path, steer='mppi_lag')
    assert ('aav_mppi_lag', 'mppi_lag', 'mppi_lag') in by_level


def test_the_gps_slot_can_be_left_empty(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path, 'virtual', """  gps:
    part: 'off'
    allowed: [real, world, 'off']
    switch: gps_part
    launch: aav_sim_models/part_gps.launch.py
    topics: [/sensors/gps/fix]
""")
    assert ('aav_sim_models', 'sim_gps', 'sim_gps') not in started(SIM, car_file=path)
    assert ('aav_sim_models', 'sim_gps', 'sim_gps') in started(SIM, car_file=path,
                                                               gps_part='real')


def test_a_car_file_may_set_only_a_switch_left_to_it(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = a_car_file(tmp_path, 'virtual', """  radar:
    part: 'on'
    allowed: ['on']
    switch: radar
    launch: aav_sim_models/part_gps.launch.py
    topics: [/sensors/radar/points]
""")
    with pytest.raises(ValueError, match='radar:=, which sim.launch.py does not take'):
        started(SIM, car_file=path)


def test_the_real_car_keeps_its_one_follower(monkeypatch, tmp_path, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    with pytest.raises(ValueError, match='the car runs mppi_lag only'):
        started(CAR, machine='orin', car_file=a_car_file(tmp_path, 'real', MPC_FOLLOWER))
    with pytest.raises(ValueError, match='the car runs mppi_lag only'):
        started(CAR, machine='orin', tracker='mpc_lag_rs')


def test_imu_false_turns_the_imu_off_on_the_car():
    # The IMU driver runs where the machine file has it (all; the Orin's is elsewhere).
    driver = ('aav_imu_yahboom', 'imu_node')
    assert driver in {n[:2] for n in started(CAR, machine='all')}
    assert driver not in {n[:2] for n in started(CAR, machine='all', imu='false')}


def names(nodes):
    return [a._Node__node_name for a in nodes if isinstance(a, Node)]


def test_each_part_launch_file_starts_its_slot_alone():
    assert names(part(FOLLOWER)) == ['mppi_lag']
    assert names(part(FOLLOWER, tracker='mpc_lag_rs')) == ['mpc_lag_rs']
    assert names(part(GPS)) == ['sim_gps']
    assert names(part(GPS, gps_part='world')) == ['sim_gps']
    assert names(part(GPS, gps_part='off')) == []
    with pytest.raises(ValueError, match='gps_part:=moon'):
        part(GPS, gps_part='moon')
    assert names(part(LOCALIZATION)) == ['ekf_global']
    assert names(part(LOCALIZATION, gps='false')) == []


KEEPER = ('aav_parts', 'parts_keeper', 'parts_keeper')


def keeper_parameters(launch_file, **args):
    """Return the parts keeper's parameters, or None when the launch starts none."""
    return node_parameters(launch_file, 'parts_keeper', **args)


def node_parameters(launch_file, executable, **args):
    """Return the first `executable` node's parameters, evaluated; None if none starts."""
    context = context_for(launch_file, **args)
    for action in expand(launch_file.launch_setup(context), context):
        if isinstance(action, Node) and action.node_executable == executable:
            return evaluate_parameters(context, action._Node__parameters)[0]
    return None


def test_with_the_keeper_it_starts_the_gps_and_the_follower_instead():
    # keeper:=true (step 3): the swappable slots are left to the keeper; the rest stays.
    without = started(SIM)
    with_keeper = started(SIM, keeper='true')
    assert without - with_keeper == {('aav_sim_models', 'sim_gps', 'sim_gps'),
                                     ('aav_mppi_lag', 'mppi_lag', 'mppi_lag')}
    assert with_keeper - without == {KEEPER}
    params = keeper_parameters(SIM, keeper='true')
    assert params['car_file'] == os.path.abspath(car_file.default_path('virtual'))
    entries = list(params['arguments'])
    # The same arguments the launch would have given the part's launch file.
    assert 'gps gps_part:=real' in entries and 'gps use_sim_time:=true' in entries
    assert 'follower tracker:=mppi_lag' in entries
    assert 'follower use_sim_time:=true' in entries
    assert not any(e.startswith('localization ') for e in entries)


def test_with_the_keeper_a_typed_part_reaches_it():
    params = keeper_parameters(SIM, keeper='true', gps_part='world', tracker='mpc_lag_rs')
    assert 'gps gps_part:=world' in params['arguments']
    assert 'follower tracker:=mpc_lag_rs' in params['arguments']


def test_no_keeper_without_navigation_holds_only_the_gps():
    params = keeper_parameters(SIM, keeper='true', nav='false')
    assert {e.split(' ')[0] for e in params['arguments']} == {'gps'}


def test_one_publisher_on_system_parts(monkeypatch, nobody_there):
    monkeypatch.setenv('ROS_DOMAIN_ID', '61')
    path = car_file.default_path('virtual')
    for keeper, says in (('false', True), ('true', False)):
        params = node_parameters(SIM, 'car_announcer', car_file=path, keeper=keeper)
        assert params['parts'] is says, keeper


def test_the_keeper_refuses_a_real_car_file(tmp_path):
    # The car file's own check refuses it first; the keeper's says so too.
    with pytest.raises(ValueError, match='is real'):
        started(SIM, keeper='true', car_file=a_car_file(tmp_path, 'real', MPC_FOLLOWER))


def test_an_empty_keeper_argument_is_the_part_launchs_own_default():
    # The keeper leaves an empty value out (ros2 launch refuses name:=), so the part's
    # launch file must take empty as its own default for each one.
    parts = {'gps': GPS, 'follower': FOLLOWER}
    params = keeper_parameters(SIM, keeper='true')
    for entry in params['arguments']:
        slot, argument = entry.split(' ', 1)
        name, value = argument.split(':=', 1)
        if value == '':
            defaults = {d.name: perform_substitutions(LaunchContext(), d.default_value)
                        for d in parts[slot].generate_launch_description()
                        .get_launch_arguments()}
            assert defaults[name] == '', f'{slot} {name}: its default is {defaults[name]!r}'
