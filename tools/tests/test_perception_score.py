"""Perception's score: found, kept, first at, off, named, and the made-up things."""

import courses
import perception_score as ps

import pytest

AREA = [(0.0, -10.0), (100.0, -10.0), (100.0, 10.0), (0.0, 10.0)]


def truth_along(x0, x1, speed=1.0):
    """Return the car driving along y = 0 from x0 to x1, a row a second."""
    return [(float(t), x0 + speed * t, 0.0, 0.0) for t in range(int((x1 - x0) / speed) + 1)]


def test_names_by_kind():
    assert ps.named_right('car', 'truck')
    assert ps.named_right('person', 'person')
    assert ps.named_right('cone', 'traffic_cone')
    assert not ps.named_right('car', 'person')
    assert not ps.named_right('person', 'unknown')
    assert not ps.named_right('cone', '')


def test_a_thing_found_followed_and_named_from_20_m():
    car = ps.Placed('car', (30.0, 3.0))
    truth = truth_along(0.0, 40.0)
    messages = []
    for t in range(41):
        seen = [[7, 'car' if t >= 20 else 'unknown', 30.3, 3.0, 2.0, 1.0]] if t >= 15 else []
        messages.append([float(t), seen])
    assert ps.score([car], messages, truth, AREA) == []
    # in view from x = 10.2 (20 m away) to the end: t 11..40
    assert car.in_view == 30
    assert car.kept == 26                          # t 15..40
    assert car.first_at == pytest.approx(15.3, abs=0.01)   # at x 15, 15.3 m away
    assert car.off == pytest.approx([0.3] * 26)
    assert car.named == 21                         # t 20..40
    (kind, n, found, kept, first, off, named), = ps.rows([car])
    assert (kind, n, found) == ('car', 1, 1)
    assert kept == pytest.approx(100 * 26 / 30)
    assert named == pytest.approx(100 * 21 / 26)


def test_first_at_counts_a_thing_found_beyond_range_but_kept_only_within():
    cone = ps.Placed('cone', (40.0, 0.0))
    truth = truth_along(0.0, 40.0)
    messages = [[float(t), [[3, 'unknown', 40.2, 0.0, 0.3, 0.3]]] for t in range(41)]
    ps.score([cone], messages, truth, AREA)
    assert cone.first_at == pytest.approx(40.0)    # seen from the start, 40 m away
    assert cone.in_view == cone.kept == 21         # kept counts within 20 m only: t 20..40


def test_too_far_off_is_not_it_and_a_car_gets_more_room():
    person, car = ps.Placed('person', (10.0, 2.0)), ps.Placed('car', (20.0, 2.0))
    messages = [[0.0, [[1, 'person', 11.2, 2.0, 0.5, 0.5], [2, 'car', 21.2, 2.0, 2.0, 1.0]]]]
    ps.score([person, car], messages, [(0.0, 5.0, 0.0, 0.0)], AREA)
    assert not person.found        # 1.2 m: over MATCH
    assert car.found               # 1.2 m: within CAR_MATCH


def test_a_made_up_thing_counts_once_it_lasts_and_only_inside_the_area():
    cone = ps.Placed('cone', (10.0, 0.0))
    truth = truth_along(0.0, 10.0)
    ghost = [5, 'unknown', 50.0, 5.0, 0.5, 0.5]
    outside = [6, 'unknown', 50.0, 30.0, 0.5, 0.5]
    brief = [8, 'unknown', 60.0, 0.0, 0.5, 0.5]
    messages = [[float(t), [ghost, outside] + ([brief] if t < 2 else [])] for t in range(5)]
    assert ps.score([cone], messages, truth, AREA) == [5]


def test_the_table_says_each_kind_and_the_made_up():
    placed = [ps.Placed('car', (0.0, 0.0), in_view=10, kept=5, named=5, first_at=12.0,
                        off=[0.2] * 5),
              ps.Placed('cone', (5.0, 0.0), in_view=4)]
    text = ps.table(placed, [3, 4])
    assert '| car | 1 | 1 | 50 | 12.0 | 0.20 | 100 |' in text
    assert '| cone | 1 | 0 | 0 | - | - | - |' in text
    assert 'Made up: 2 things' in text


def test_the_perception_course_places_each_kind():
    course = courses.load('perception')
    kinds = [p.kind for p in ps.placed_things(course)]
    assert kinds.count('car') == 2 and kinds.count('person') == 2 and kinds.count('cone') == 2


def test_a_course_refuses_an_unknown_kind_or_a_thing_outside():
    data = {'name': 'x', 'lot': 'P5', 'corner': {'x': 199.3, 'y': 121.7, 'deg': 22.6},
            'area': [60, 36], 'start': {'x': 5, 'y': 6}, 'speed': 1.5,
            'gates': [{'x': 28, 'y': 6, 'width': 6}],
            'things': [{'kind': 'tractor', 'x': 10, 'y': 10}, {'kind': 'car', 'x': 70, 'y': 10}]}
    wrong = courses.problems(courses.read(data), courses.lots(), courses.body())
    assert any('kind tractor' in w for w in wrong)
    assert any('thing 2 (car) is outside' in w for w in wrong)
