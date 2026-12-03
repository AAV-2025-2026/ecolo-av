"""The car file: today's defaults, the parts allowed, no lock as a slot, which wins."""

from aav_description import car_file, cars, setups, stacks, vehicle
import pytest

REAL = car_file.load(car_file.default_path(cars.REAL))
VIRTUAL = car_file.load(car_file.default_path(cars.VIRTUAL))
# sim.launch.py's fallbacks (STACK_FALLBACK, PART_FALLBACK) for the switches the files set.
# Every switch a stack may set, empty, as sim.launch.py declares them.
SIM_FALLBACK = {**{switch: '' for level in stacks.load()['levels'].values()
                   for option in level['options'].values() for switch in option},
                'tracker': vehicle.DEFAULT_TRACKER, 'ndt_ekf': vehicle.DEFAULT_NDT_EKF}


def file_with(slots, kind='virtual'):
    return f"name: test-1\ncolour: '#e6194b'\nkind: {kind}\nslots:\n{slots}"


FOLLOWER = """  follower:
    part: {part}
    allowed: [mppi_lag, mpc_lag_rs]
    switch: tracker
    launch: aav_navigation/part_follower.launch.py
    topics: [/cmd_vel_nav]
"""


def test_the_default_files_give_todays_defaults():
    # The simulator: what stack:=ours (the default) and the launch's fallback pick.
    league = stacks.load()
    ours = stacks.resolve(league, stacks.DEFAULT, {}, SIM_FALLBACK)
    virtual = car_file.arguments(VIRTUAL)
    assert virtual == {'tracker': ours['tracker'], 'gps_part': 'real',
                       'ndt_ekf': ours['ndt_ekf']}
    # The car: car.launch.py's fallbacks (CAR_FALLBACK).
    assert car_file.arguments(REAL) == {'tracker': vehicle.DEFAULT_TRACKER,
                                        'ndt_ekf': vehicle.DEFAULT_NDT_EKF,
                                        'imu': 'true', 'gps': 'true', 'lidar': 'true'}
    assert (REAL['kind'], VIRTUAL['kind']) == (cars.REAL, cars.VIRTUAL)


def test_with_the_default_file_the_stack_resolves_the_same():
    league = stacks.load()
    for stack in (stacks.DEFAULT, 'best', ''):
        plain = stacks.resolve(league, stack, {}, SIM_FALLBACK)
        filed = stacks.resolve(league, stack, {}, SIM_FALLBACK,
                               car=car_file.arguments(VIRTUAL))
        assert filed == plain


def test_every_slot_has_its_switch_and_topics():
    for car in (REAL, VIRTUAL):
        for slot in car['slots'].values():
            assert slot['switch'] and slot['topics']
            assert car_file.value(slot) is not None
    assert all(s['launch'] for s in VIRTUAL['slots'].values())
    assert car_file.stands_topics(REAL) == ['/sensors/imu/data_raw', '/sensors/gps/fix',
                                            '/sensors/lidar/points']
    assert car_file.stands_topics(VIRTUAL) == []


def test_a_part_maps_to_its_switch_value():
    localization = VIRTUAL['slots']['localization']
    assert car_file.value(localization, 'auto') == 'auto'
    assert car_file.value(localization, 'gps_ekf') == 'false'
    with pytest.raises(ValueError, match="part 'ndt' is not one of auto, gps_ekf"):
        car_file.value(localization, 'ndt')


def test_a_part_not_allowed_is_refused():
    with pytest.raises(ValueError, match="slot follower: part 'pure_pursuit' is not one of "
                                         'mppi_lag, mpc_lag_rs'):
        car_file.parse(file_with(FOLLOWER.format(part='pure_pursuit')))
    assert car_file.arguments(car_file.parse(file_with(FOLLOWER.format(
        part='mpc_lag_rs')))) == {'tracker': 'mpc_lag_rs'}


@pytest.mark.parametrize('lock', car_file.LOCKS)
def test_a_safety_lock_as_a_slot_is_refused(lock):
    with pytest.raises(ValueError, match=f'{lock} is a safety lock, never a slot'):
        car_file.parse(file_with(f"""  {lock}:
    part: 'off'
    allowed: ['off']
    switch: something
    launch: aav_safety/watchdog.launch.py
    topics: [/safety/x]
"""))


@pytest.mark.parametrize('switch', ['watchdog', 'geofence', 'stands', 'sensor_lock'])
def test_a_locks_switch_is_refused(switch):
    with pytest.raises(ValueError, match='belongs to a safety lock'):
        car_file.parse(file_with(f"""  quiet:
    part: 'false'
    allowed: ['false']
    switch: {switch}
    launch: aav_safety/watchdog.launch.py
    topics: [/safety/x]
"""))


@pytest.mark.parametrize('broken, why', [
    ("    stands: true\n", 'stands: true only on a real car'),
    ("    colour: red\n", 'unknown colour'),
    ("    ready_topic: /elsewhere\n", 'ready_topic /elsewhere is not one of its topics'),
])
def test_a_wrong_slot_is_refused(broken, why):
    with pytest.raises(ValueError, match=why):
        car_file.parse(file_with(FOLLOWER.format(part='mppi_lag') + broken))


def test_a_virtual_car_names_each_parts_launch_file():
    with pytest.raises(ValueError, match='names its part launch file'):
        car_file.parse(file_with(FOLLOWER.format(part='mppi_lag').replace(
            '    launch: aav_navigation/part_follower.launch.py\n', '')))


def test_two_slots_never_set_one_switch():
    with pytest.raises(ValueError, match='both set tracker:='):
        car_file.parse(file_with(FOLLOWER.format(part='mppi_lag')
                                 + FOLLOWER.format(part='mppi_lag').replace('follower',
                                                                            'second', 1)))


def test_a_file_with_no_slots_sets_nothing():
    car = car_file.parse("name: orin\ncolour: '#e6194b'\nkind: real\n")
    assert car['slots'] == {} and car_file.arguments(car) == {}


def test_typed_beats_car_file_beats_setup_beats_stack():
    # layered(): the first that gives one, highest first.
    assert car_file.layered('x', {'x': 'typed'}, {'x': 'file'}, fallback='f') == 'typed'
    assert car_file.layered('x', {'x': ''}, {'x': 'file'}, fallback='f') == 'file'
    assert car_file.layered('x', {}, {}, fallback='f') == 'f'
    # The car file over the set-up (setups.resolve), the hand over both.
    file = {'world': 'road'}
    assert setups.resolve('car', {}, car=file)['world'] == 'road'
    assert setups.resolve('car', {'world': 'test_lot'}, car=file)['world'] == 'test_lot'
    assert setups.resolve('car', {})['world'] == 'campus'
    # The car file over the stack (stacks.resolve), the hand over both.
    league = stacks.load()
    fallback = SIM_FALLBACK
    best = stacks.resolve(league, 'best', {}, fallback)
    assert best['tracker'] == 'mppi_lag'
    filed = stacks.resolve(league, 'best', {}, fallback, car={'tracker': 'mpc_lag_rs'})
    assert filed['tracker'] == 'mpc_lag_rs'
    typed = stacks.resolve(league, 'best', {'tracker': 'mppi_lag'}, fallback,
                           car={'tracker': 'mpc_lag_rs'})
    assert typed['tracker'] == 'mppi_lag'
    # A level typed by hand is typed: it beats the car file for every switch it sets.
    level = stacks.resolve(league, 'best', {}, fallback, levels={'steer': 'mppi_lag_1k'},
                           car={'tracker': 'mpc_lag_rs'})
    assert (level['tracker'], level['mppi_lag_batch']) == ('mppi_lag', '1000')


def test_a_switch_a_launch_doesnt_leave_to_the_file_is_refused():
    car_file.check_switches({'tracker': 'mppi_lag'}, ('tracker', 'ndt_ekf'), 'x.launch.py')
    with pytest.raises(ValueError, match='radar:=, which x.launch.py does not take'):
        car_file.check_switches({'radar': 'true'}, ('tracker',), 'x.launch.py')


def test_the_log_line_names_each_part():
    assert car_file.describe(VIRTUAL) == ("car 'mppi-1' (virtual): follower mppi_lag, "
                                          'gps real, localization auto')
