"""The latency chain's numbers: frames, the post in points, a grid and a plan, the table."""

import math

import latency

import pytest


def test_a_map_point_into_a_turned_frame():
    x, y = latency.to_frame(1.0, 1.0, (1.0, 0.0, math.pi / 2))
    assert (x, y) == (pytest.approx(1.0), pytest.approx(0.0))


def test_the_post_needs_enough_points_on_it_above_the_road():
    post = (10.0, 0.0)
    on = [(10.1, 0.1, 0.8)] * 5
    assert latency.on_post(on, post)
    assert not latency.on_post(on[:4], post)                      # too few
    assert not latency.on_post([(10.1, 0.1, 0.1)] * 9, post)      # the road
    assert not latency.on_post([(11.0, 0.0, 0.8)] * 9, post)      # beside it


def test_a_lethal_cell_near_the_post_marks_it():
    width, res, origin = 40, 0.1, (0.0, 0.0)
    cells = [0] * (width * width)
    post = (2.0, 2.0)
    assert not latency.grid_marks(cells, width, res, origin, post)
    cells[22 * width + 21] = 100                                  # (2.15, 2.25)
    assert latency.grid_marks(cells, width, res, origin, post)
    cells[22 * width + 21] = 50                                   # not lethal
    assert not latency.grid_marks(cells, width, res, origin, post)
    far = [0] * (width * width)
    far[39 * width + 39] = 100
    assert not latency.grid_marks(far, width, res, origin, post)
    assert not latency.grid_marks(cells, width, res, origin, (99.0, 99.0))  # off the grid


def test_the_post_goes_on_the_plan_ahead_of_the_car():
    path = [(0.0, 0.0), (5.0, 0.0), (5.0, 10.0)]
    x, y, yaw = latency.along(path, (0.2, 0.3), 8.0)
    assert (x, y, yaw) == (pytest.approx(5.0), pytest.approx(3.0), pytest.approx(math.pi / 2))
    x, y, _ = latency.along(path, (5.1, 1.0), 4.0)              # from the corner on
    assert (x, y) == (pytest.approx(5.0), pytest.approx(4.0))
    assert latency.along(path, (0.0, 0.0), 16.0) is None         # past its end
    assert latency.along([(0.0, 0.0)], (0.0, 0.0), 1.0) is None


def test_a_plan_goes_round_only_if_it_keeps_clear_all_along():
    post = (10.0, 0.0)
    straight = [(x * 0.5, 0.0) for x in range(41)]
    round_it = [(x * 0.5, 1.2 if 8 <= x * 0.5 <= 12 else 0.0) for x in range(41)]
    assert not latency.goes_round(straight, post)
    assert latency.goes_round(round_it, post)
    assert not latency.goes_round([], post)


def test_each_stage_is_timed_once_and_the_gaps_add_up():
    chain = latency.Chain(t0=100.0)
    assert not chain.saw('lidar', 99.0)           # before t0
    assert chain.saw('lidar', 100.1)
    assert not chain.saw('lidar', 100.5)          # once
    chain.saw('cubes', 100.25)
    chain.saw('plan', 101.25)                     # the costmap never
    rows = {name: (at, step) for name, _, at, step in chain.rows()}
    assert rows['lidar'] == (pytest.approx(0.1), pytest.approx(0.1))
    assert rows['cubes'] == (pytest.approx(0.25), pytest.approx(0.15))
    assert rows['costmap'] == (None, None)
    assert rows['plan'] == (pytest.approx(1.25), pytest.approx(1.0))
    assert not chain.done()
    text = latency.table(chain)
    assert '| costmap |' in text and '| never |' in text


def test_the_car_has_turned_once_its_heading_is_3_degrees_off_either_way():
    assert not latency.turned(0.04, 0.0)
    assert latency.turned(0.06, 0.0)
    assert latency.turned(-0.06, 0.0)
    assert not latency.turned(math.pi - 0.01, -math.pi + 0.01)   # across +-pi: 0.02 apart
