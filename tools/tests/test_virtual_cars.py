"""tools/virtual_cars.py (the digital twin, step 5): domains, ports, car files, the command."""

import math
from pathlib import Path
import re
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import virtual_cars as vc  # noqa: E402, I100

ALLOWED = ['mppi_lag', 'mpc_lag_rs']


def test_domains_are_61_to_80_only_lowest_free_first():
    assert vc.pick_domains(2, lambda d: True) == [61, 62]
    assert vc.pick_domains(2, lambda d: d != 61) == [62, 63]
    assert vc.pick_domains(1, lambda d: True, taken={61, 62}) == [63]
    with pytest.raises(RuntimeError, match='61-80'):
        vc.pick_domains(2, lambda d: d == 80)
    with pytest.raises(ValueError, match='61-80'):
        vc.plan(['mppi_lag'], [42], ALLOWED)
    with pytest.raises(ValueError, match='61-80'):
        vc.plan(['mppi_lag'], [140], ALLOWED)


def test_each_car_its_own_name_colour_and_ports():
    cars = vc.plan(['mppi_lag', 'mpc_lag_rs', 'mppi_lag'], [61, 62, 63], ALLOWED)
    assert [c.name for c in cars] == ['mppi_lag-1', 'mpc_lag_rs-2', 'mppi_lag-3']
    assert [c.web_port for c in cars] == [8781, 8782, 8783]
    ports = [p for c in cars for p in (c.web_port, c.esp32_port)]
    assert len(set(ports)) == len(ports), 'every port unique'
    assert len({c.colour for c in cars}) == 3
    assert len({c.domain for c in cars}) == 3


def test_a_follower_the_car_file_does_not_allow_is_refused():
    with pytest.raises(ValueError, match='allows'):
        vc.plan(['stanley'], [61], ALLOWED)
    with pytest.raises(ValueError, match='at most'):
        vc.plan(['mppi_lag'] * 5, [61, 62, 63, 64, 65], ALLOWED)


def test_the_cars_start_side_by_side():
    cars = vc.plan(['mppi_lag', 'mpc_lag_rs'], [61, 62], ALLOWED, base=(10.0, 0.0, 0.0))
    assert cars[0].start is None, "the first keeps the world's own start"
    assert cars[1].start == pytest.approx((10.0, 5.0, 0.0))
    turned = vc.start_of((0.0, 0.0, math.pi / 2), 3, 5.0)
    assert turned == pytest.approx((-10.0, 0.0, math.pi / 2))


def test_each_car_gets_its_own_spot_along_the_goal():
    # 4 Dec: one goal for two cars, the second planned to the first's spot until it gave up.
    assert vc.goal_of((87.7, -72.6, 0.0), 1) == (87.7, -72.6, 0.0)
    assert vc.goal_of((87.7, -72.6, 0.0), 2) == pytest.approx((97.7, -72.6, 0.0))
    assert vc.goal_of((0.0, 0.0, math.pi / 2), 3) == pytest.approx((0.0, 20.0, math.pi / 2))


def test_every_car_runs_local_at_real_time_with_its_own_car_file():
    car = vc.plan(['mpc_lag_rs', 'mppi_lag'], [61, 62], ALLOWED, base=(0.0, 0.0, 0.0))[1]
    cmd = vc.command(car, '/tmp/x.yaml', 'campus', cameras=False, extra=['spot:=p4'])
    assert cmd[:2] == ['tools/ros.sh', '--local']
    for arg in ('setup:=car', 'car_file:=/tmp/x.yaml', 'world:=campus', 'web_port:=8782',
                'esp32_status_port:=8768', 'camera_lockstep:=false', 'real_time_factor:=1.0',
                'cameras:=false', 'spot:=p4', 'clock_hz:=200'):
        assert arg in cmd, arg
    assert 'cameras:=false' not in vc.command(car, 'x', 'campus', cameras=True, extra=[])
    text = vc.car_file_text(vc.CAR_FILE.read_text(), car)
    data = yaml.safe_load(text)
    assert (data['name'], data['colour'], data['kind']) == ('mppi_lag-2', car.colour, 'virtual')
    assert data['slots']['follower']['part'] == 'mppi_lag'
    assert data['slots']['follower']['allowed'] == ALLOWED


def test_the_task_runs_local():
    tasks = dict(re.findall(r'^([\w-]+) = \{ cmd = "([^"]*)"',
                            (vc.ROOT / 'pixi.toml').read_text(), re.M))
    assert tasks['virtualcars'].startswith('tools/ros.sh --local ')
    assert 'tools/virtual_cars.py' in tasks['virtualcars']


def test_a_goal_goes_to_each_car_once_through_its_sender():
    assert vc.parse_goal('87.7,-72.6') == (87.7, -72.6, 0.0)
    assert vc.parse_goal('1,2,0.5') == (1.0, 2.0, 0.5)
    with pytest.raises(ValueError):
        vc.parse_goal('1')
    cmd = vc.goal_command((87.7, -72.6, 0.0), others=1)
    assert cmd[1].endswith('tools/virtual_goal.py')
    assert cmd[2:] == ['87.7', '-72.6', '0.0', '--others', '1']
    # The sender sends once and never again: no retry loop in it.
    text = (vc.ROOT / 'tools/virtual_goal.py').read_text()
    assert text.count('send_goal_async') == 1


def test_a_goal_sender_waits_for_its_cars_nodes():
    # The domain check refuses a domain with any other node on it (4 Dec).
    assert not vc.launched('[INFO] [launch]: All log files can be found below /tmp\n')
    assert vc.launched('[INFO] [simulator-1]: process started with pid [123]\n')


def test_stop_waits_for_a_node_its_launch_left_behind():
    # A launch can end before its nodes (a DDS teardown that lingers): the car's whole
    # process group must be gone, or the node keeps the car's domain (4 Dec).
    import os
    import signal
    import subprocess
    import time
    leader = subprocess.Popen(
        [sys.executable, '-c',
         'import subprocess; print(subprocess.Popen(["sleep", "60"]).pid, flush=True)'],
        start_new_session=True, stdout=subprocess.PIPE, text=True)
    left = int(leader.stdout.readline())
    leader.wait()
    assert vc.group_alive(leader)
    handlers = signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM)
    try:
        start = time.monotonic()
        vc.stop([leader])
        assert time.monotonic() - start < 5.0
    finally:
        signal.signal(signal.SIGINT, handlers[0])
        signal.signal(signal.SIGTERM, handlers[1])
        try:
            os.kill(left, signal.SIGKILL)
        except ProcessLookupError:
            pass
    assert not vc.group_alive(leader)
