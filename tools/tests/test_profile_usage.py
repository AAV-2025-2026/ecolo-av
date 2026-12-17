"""The profiler's numbers: program names, CPU % from CPU seconds, the table."""

import profile_usage as pu

import pytest


@pytest.mark.parametrize('cmdline, name', [
    (['/w/install/aav_ego_rs/lib/aav_ego_rs/ego_node', '--ros-args'], 'ego_node'),
    (['/usr/bin/python3', '-u', '/w/install/aav_hud/lib/aav_hud/aav_web', '--port'],
     'aav_web'),
    (['python3', '/w/tools/virtual_cars.py', '--n'], 'virtual_cars'),
    (['/env/bin/python3.12', '/env/bin/ros2', 'launch', 'aav_bringup', 'sim.launch.py'],
     'launch sim.launch.py'),
    (['/env/bin/python3', '/env/bin/ros2', 'launch', 'aav_bringup', 'sim.launch.py',
      'world:=campus', 'sim_speed:=1.5'], 'launch sim.launch.py'),
    (['/env/bin/python3', '/env/bin/ros2', 'launch', '/w/launch/lab.launch.py', 'a:=b'],
     'launch lab.launch.py'),
    (['/env/bin/python3', '/env/bin/ros2', 'daemon', 'start'], 'ros2 daemon'),
    (['bash', '/w/tools/ros.sh', '--local'], 'ros.sh'),
    (['/bin/zsh', '-c', 'cd /w && pixi run profile | tail -9'], None),
    (['/bin/sh', '-c', '/w/install/x/lib/x/node --ros-args'], None),
    (['python3'], None),
    ([], None),
])
def test_a_program_is_named_by_what_it_runs(cmdline, name):
    assert pu.program_name(cmdline) == name


def test_cpu_is_cpu_seconds_over_the_time_between_samples():
    usage = pu.Usage()
    first = usage.add(10.0, [(1, 'ego', 5.0, 30.0)])
    assert first == {'ego': (None, 30.0)}           # the first look: memory only
    second = usage.add(11.0, [(1, 'ego', 5.5, 40.0)])
    assert second == {'ego': (pytest.approx(50.0), 40.0)}
    usage.add(12.0, [(1, 'ego', 6.5, 35.0)])
    ego = usage.programs['ego']
    assert ego.cpu == pytest.approx([50.0, 100.0])
    assert ego.mean_cpu == pytest.approx(75.0)
    assert ego.peak_cpu == pytest.approx(100.0)
    assert ego.peak_mb == 40.0


def test_two_of_one_name_add_up_and_a_new_pid_starts_fresh():
    usage = pu.Usage()
    usage.add(0.0, [(1, 'cam', 0.0, 10.0), (2, 'cam', 0.0, 10.0)])
    usage.add(1.0, [(1, 'cam', 0.2, 10.0), (2, 'cam', 0.3, 15.0)])
    assert usage.programs['cam'].cpu == pytest.approx([50.0])
    assert usage.programs['cam'].peak_mb == 25.0
    # pid 2 gone, pid 3 new: only pid 1's second counts this time
    usage.add(2.0, [(1, 'cam', 0.4, 10.0), (3, 'cam', 9.0, 10.0)])
    assert usage.programs['cam'].cpu[-1] == pytest.approx(20.0)


def test_the_table_puts_the_heaviest_first():
    usage = pu.Usage()
    usage.add(0.0, [(1, 'light', 0.0, 5.0), (2, 'heavy', 0.0, 500.0), (3, 'mid', 0.0, 50.0)])
    usage.add(1.0, [(1, 'light', 0.05, 5.0), (2, 'heavy', 0.9, 500.0), (3, 'mid', 0.3, 50.0)])
    assert [name for name, _ in usage.heaviest()] == ['heavy', 'mid', 'light']
    top = pu.table(usage, top=2).splitlines()
    assert top[2].startswith('| heavy | 90.0 |')
    assert top[3].startswith('| mid | 30.0 |')
    assert top[-1] == '| **all 3** | **125.0** | | **555** |'
