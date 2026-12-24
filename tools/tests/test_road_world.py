"""The road world (tools/road_world.py): current in git, two lanes, nothing solid near the road."""

import road_world as rw
import yaml


def test_the_world_in_git_is_what_the_tool_makes():
    assert rw.differences(rw.everything()) == [], 'run: pixi run python3 tools/road_world.py'


def test_two_lanes_the_east_one_where_the_car_starts():
    lanes = yaml.safe_load(rw.lanes_yaml())
    (road,) = lanes['roads']
    assert (road['lanes'], road['oneway'], road['width']) == (2, False, 8.0)
    # The east lane's centre, halfway from the centre line to the right edge line: y = 0.
    middle = road['points'][0][1]
    lane = (road['width'] - 2 * road['edge_inset']) / 2
    assert middle - lane / 2 == rw.EAST_Y == 0.0
    assert lanes['stops'] == [{'x': rw.STOP_X, 'y': 0.0, 'heading': 0.0, 'road': 'road'}]


def test_nothing_solid_within_twelve_metres_of_the_tarmac():
    # The tests place their own things; the hard stop counts cubes 4 m either side.
    _, _, solids = rw.build()
    assert solids, 'trees and buildings'
    for name, x, y, hx, hy in solids:
        gap = min(abs(y - hy - rw.LEFT_EDGE) if y > rw.LEFT_EDGE else 1e9,
                  abs(rw.RIGHT_EDGE - (y + hy)) if y < rw.RIGHT_EDGE else 1e9)
        assert gap >= rw.TREES_OFF, (name, x, y)
