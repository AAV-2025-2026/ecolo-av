"""The car file's world: block and the map id (docs/designs/2026-12-14_p2p-world.md)."""

from aav_description import car_file, cars, world_map
import pytest


def test_no_block_is_no_peers_and_nobody_accepted():
    assert car_file.check_world(None, cars.REAL) == {'peers': [], 'accept': []}


def test_the_real_car_lists_peers_and_who_may_add_things():
    got = car_file.check_world({'peers': ['ben-mbp.local', '192.168.8.20'],
                                'accept': ['ben-mbp/crowd']}, cars.REAL)
    assert got == {'peers': ['ben-mbp.local', '192.168.8.20'], 'accept': ['ben-mbp/crowd']}


@pytest.mark.parametrize('spec', [
    {'peers': ['a;b']},                 # ';' is ROS_STATIC_PEERS's separator
    {'accept': ['no-slash']},           # a peer is 'computer/name'
    {'friends': []},                    # unknown key
])
def test_bad_world_blocks_are_refused(spec):
    with pytest.raises(ValueError):
        car_file.check_world(spec, cars.REAL)


def test_a_virtual_car_may_not_carry_an_allow_list():
    with pytest.raises(ValueError, match='accepts'):
        car_file.check_world({'accept': ['ben-mbp/crowd']}, cars.VIRTUAL)


def test_map_id_changes_with_the_world_file(tmp_path):
    world = tmp_path / 'lot.sdf'
    world.write_text('<sdf/>')
    first = world_map.map_id('lot', world_file=str(world))
    assert first.startswith('lot@') and len(first) == len('lot@') + world_map.HASH_DIGITS
    world.write_text('<sdf>cone</sdf>')
    assert world_map.map_id('lot', world_file=str(world)) != first
    assert world_map.map_id('lot') == 'lot@'


def test_the_place_datum_wins_over_navsat(tmp_path):
    navsat = tmp_path / 'navsat.yaml'
    navsat.write_text('navsat:\n  ros__parameters:\n    datum: [45.0, -75.0, 0.0]\n')
    assert world_map.datum(str(navsat)) == (45.0, -75.0)
    place = tmp_path / 'place.yaml'
    place.write_text('datum: [45.38, -75.69]\n')
    assert world_map.datum(str(navsat), str(place)) == (45.38, -75.69)
