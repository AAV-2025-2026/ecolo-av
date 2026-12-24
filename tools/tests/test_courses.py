"""tools/courses.py: the course file, what it refuses, and the score of a drive."""

import math
from pathlib import Path

import course_run
import courses
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]

CAR = (-0.4, 1.7, -0.5, 0.5)    # rear, front, right, left: a round-numbered car
S = yaml.safe_load((courses.FOLDER / 's-course.yaml').read_text())


def changed(tmp_path, **what):
    """Write the S-course with these keys changed; return the file."""
    path = tmp_path / 'mine.yaml'
    path.write_text(yaml.safe_dump({**S, **what}))
    return path


def along(course, points, step=0.1):
    """Return poses along straight lines between a course's points, 1 m/s, facing along."""
    poses, t = [], 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        yaw, long = math.atan2(by - ay, bx - ax), math.hypot(bx - ax, by - ay)
        for i in range(int(long / step) + 1):
            s = i * step
            p = course.corner.put(ax + s * math.cos(yaw), ay + s * math.sin(yaw), yaw)
            poses.append((t + s, p.x, p.y, p.yaw))
        t += long
    return poses


# Round the S through every gate, clear of every cone.
ROUND = [(5, 6), (52, 6), (52, 18), (8, 18), (8, 30), (50, 30)]


@pytest.fixture
def course():
    return courses.load('s-course', outline=CAR)


def test_every_course_in_the_folder_can_be_driven():
    assert 's-course' in courses.names()
    for name in courses.names():
        assert courses.load(name).name == name


def test_a_place_in_the_course_lands_on_the_lot(course):
    lot = courses.lots()[course.lot]
    assert courses.inside((course.start.x, course.start.y), lot)
    assert all(courses.inside(cone, lot) for cone in course.cones)
    ahead, side = course.corner.seen(course.start.x, course.start.y)
    assert (ahead, side) == pytest.approx((5.0, 6.0))
    assert len(course.goals()) == len(S['gates'])


def test_the_lots_outlines_are_openstreetmaps():
    path = ROOT / 'maps/osm/carleton.osm'
    if not path.is_file():
        pytest.skip('no maps/osm/carleton.osm on this computer')
    text = path.read_text()
    for name, lot in yaml.safe_load(courses.LOTS.read_text())['lots'].items():
        way = text.split(f'<way id="{lot["osm_way"]}"', 1)[1].split('</way>', 1)[0]
        assert f'v="{name}"' in way
        assert way.count('<nd ') == len(lot['outline']) + 1   # closed: the first again


@pytest.mark.parametrize('what, why', [
    ({'lot': 'P99'}, 'no lot P99'),
    ({'corner': {'x': 0, 'y': 0, 'deg': 0}}, 'not all inside lot P5'),
    ({'speed': 9.0}, 'speed 9 m/s'),
    ({'speed': 0}, 'speed 0 m/s'),
    ({'gates': []}, 'no gates'),
    ({'start': {'x': 0, 'y': 6, 'deg': 0}}, 'the start: the car there is not all inside'),
    ({'cones': [[28, 6]]}, 'the first straight: a cone 0.00 m from the car'),
    ({'cones': [[70, 6]]}, 'cone 1 is outside the area'),
    ({'gates': [{'x': 28, 'y': 6, 'deg': 0, 'width': 1.2}]}, 'too narrow for the car'),
    ({'area': None}, 'not a course'),
])
def test_a_bad_course_is_refused_with_the_reason(tmp_path, what, why):
    with pytest.raises(courses.BadCourse, match=why):
        courses.load(changed(tmp_path, **what), outline=CAR)


def test_an_unknown_course_names_the_ones_there_are():
    with pytest.raises(courses.BadCourse, match='s-course'):
        courses.load('no-such-course')


def test_an_edge_that_leaves_a_bent_lot_is_outside():
    bent = [(0, 0), (10, 0), (10, 10), (6, 10), (6, 4), (4, 4), (4, 10), (0, 10)]
    assert courses.within([(1, 1), (9, 1), (9, 3), (1, 3)], bent)
    # Every corner inside, but the top edge crosses the notch.
    assert not courses.within([(1, 1), (9, 1), (9, 8), (1, 8)], bent)


def test_round_the_s_passes(course):
    score = courses.score(course, along(course, ROUND), arrived=True, outline=CAR)
    assert score.ok, score.answers()
    assert score.passed == sorted(score.passed)
    assert score.metres == pytest.approx(157, abs=1)
    assert 4.0 < score.closest < 5.5
    assert score.off_end == pytest.approx((0.0, 0.0), abs=0.01)


def test_a_drive_that_stops_early_fails_only_the_gates_and_the_end(course):
    score = courses.score(course, along(course, ROUND[:3]), arrived=False, outline=CAR)
    assert [ok for _, ok, _ in score.answers()] == [True, False, True, True, False]
    assert len(score.passed) == 2


def test_a_short_cut_misses_the_gates_after_it(course):
    # From the first turn straight to the end: two gates are never crossed.
    points = [(5, 6), (52, 6), (52, 30), (50, 30)]
    score = courses.score(course, along(course, points), arrived=True, outline=CAR)
    assert len(score.passed) == 2 and not score.ok


def test_a_gate_crossed_the_wrong_way_does_not_count(course):
    back = along(course, [(30, 6), (6, 6)])
    assert courses.score(course, back, arrived=False, outline=CAR).passed == []


def test_the_cars_corner_touches_a_cone_though_its_middle_is_clear(course):
    # 0.6 m beside the row's middles: the side (0.5 m) is inside a cone's edge (0.15 m).
    score = courses.score(course, along(course, [(5, 11.4), (45, 11.4)]), False, CAR)
    assert score.touched == [1, 2, 3, 4, 5, 6] and not score.ok
    # ... and 0.8 m beside them it is not.
    score = courses.score(course, along(course, [(5, 11.2), (45, 11.2)]), False, CAR)
    assert score.touched == [] and score.closest == pytest.approx(0.15, abs=0.01)


def test_leaving_the_area_fails(course):
    score = courses.score(course, along(course, [(5, 6), (59, 6)]), False, CAR)
    assert score.left_area


def test_no_poses_is_no_pass(course):
    score = courses.score(course, [], arrived=False, outline=CAR)
    assert not score.ok and math.isinf(score.closest)


def test_a_cone_in_the_way_is_scored_too(course):
    more = course_run.with_cones(course, [course_run.in_the_way(course)])
    score = courses.score(more, along(course, ROUND), arrived=True, outline=CAR)
    assert score.touched == [13] and not score.ok


def test_the_fence_leaves_no_room_for_the_car(course):
    own = [course.corner.seen(x, y) for x, y in course_run.fence(course)]
    ys = [0.0] + [y for _, y in own] + [course.area[1]]
    assert max(b - a for a, b in zip(ys, ys[1:])) < 1.0      # the car is 1 m wide
    fenced = course_run.with_cones(course, course_run.fence(course))
    assert courses.score(fenced, along(course, ROUND), True, CAR).touched


def test_the_run_keeps_its_result_and_its_picture(course, tmp_path):
    poses = along(course, ROUND)
    score = courses.score(course, poses, arrived=True, outline=CAR)
    kept = course_run.result(course, score, 'mppi', '')
    assert kept['passed'] and kept['where'] == 'simulator' and len(kept['gates_at_s']) == 5
    assert yaml.safe_load(yaml.safe_dump(kept)) == kept
    course_run.picture(course, poses, score, tmp_path / 'path.png')
    assert (tmp_path / 'path.png').stat().st_size > 5000


def test_lots_from_osm_keeps_named_surface_lots_only():
    from types import SimpleNamespace as Area
    square = [(0.0, 0.0), (30.0, 0.0), (30.0, 30.0), (0.0, 30.0), (0.0, 0.0)]
    tiny = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0), (0.0, 0.0)]
    parking = {'amenity': 'parking'}
    areas = [
        Area(tags={**parking, 'name': 'P9'}, ring=square, key='w1'),
        Area(tags={**parking, 'name': 'P2', 'parking': 'surface'}, ring=square, key='w2'),
        Area(tags={**parking, 'name': 'P18', 'parking': 'multi-storey'}, ring=square, key='w3'),
        Area(tags=parking, ring=square, key='w4'),                          # no name
        Area(tags={**parking, 'name': 'P7'}, ring=tiny, key='w5'),          # a few bays
        Area(tags={**parking, 'name': 'P8'}, ring=square, key='r6.0'),      # a relation
        Area(tags={'name': 'P1'}, ring=square, key='w7'),                   # not parking
    ]
    found = courses.lots_from_osm(areas)
    assert list(found) == ['P2', 'P9']                  # in number order
    assert found['P9'] == {'osm_way': 1, 'outline': [[x, y] for x, y in square[:-1]]}
    again = yaml.safe_load(courses.lots_yaml(found))['lots']
    assert again == found


def test_every_course_lot_is_in_the_file():
    assert {'P1', 'P4', 'P5', 'P7'} <= set(courses.lots())


def test_a_walker_goes_to_and_fro_after_its_delay():
    w = courses.Walker('w', ((0.0, 0.0), (10.0, 0.0)), 2.0, start_after=5.0, then='back')
    assert w.at(3.0) == (0.0, 0.0, 0.0, 0.0)              # waiting
    assert w.at(7.5) == pytest.approx((5.0, 0.0, 2.0, 0.0))  # 2.5 s at 2 m/s
    assert w.at(12.5) == pytest.approx((5.0, 0.0, -2.0, 0.0))  # on its way back
    assert w.at(15.0 + 0.5)[0] == pytest.approx(1.0)        # a whole lap later, out again


def test_a_walker_that_stops_stays_at_its_last_point():
    w = courses.Walker('w', ((0.0, 0.0), (0.0, 4.0)), 1.0, then='stop')
    assert w.at(100.0) == (0.0, 4.0, 0.0, 0.0)
    loop = courses.Walker('w', ((0.0, 0.0), (4.0, 0.0), (4.0, 3.0)), 1.0, then='loop')
    assert loop.at(12.0 + 2.0)[:2] == pytest.approx((2.0, 0.0))   # 3 + 4 + 5 = 12 m a lap


def test_the_walker_course_carries_its_people_in_the_map_frame():
    course = courses.load('s-course-walker', outline=CAR)
    walker, = course.people
    assert walker.name == 'walker-1'
    assert (walker.speed, walker.start_after, walker.then) == (1.2, 5.0, 'back')
    assert [course.corner.seen(*p) for p in walker.path] == [pytest.approx((18, 1)),
                                                             pytest.approx((18, 10))]


@pytest.mark.parametrize('person, why', [
    ({'id': 'p', 'path': [[18, 1]], 'speed': 1}, 'p: a path needs two points'),
    ({'id': 'p', 'path': [[18, 1], [18, 50]], 'speed': 1}, 'p: its path leaves the area'),
    ({'id': 'p', 'path': [[18, 1], [18, 9]], 'speed': 9}, 'p: speed 9 m/s'),
    ({'id': 'p', 'path': [[18, 1], [18, 9]], 'speed': 1, 'then': 'fly'}, 'p: then fly'),
    ({'id': 'p', 'path': [[18, 1], [18, 9]], 'speed': 1, 'start_after': -1},
     'p: start_after -1'),
])
def test_a_bad_person_is_refused_with_the_reason(tmp_path, person, why):
    with pytest.raises(courses.BadCourse, match=why):
        courses.load(changed(tmp_path, people=[person]), outline=CAR)


def test_the_page_lists_every_lot_and_course_with_what_is_wrong():
    out = courses.page()
    assert len(out['lots']) == len(courses.lots())
    by_name = {c['name']: c for c in out['courses']}
    assert by_name['s-course']['wrong'] == [] and by_name['s-course']['lot'] == 'P5'
    assert by_name['s-course-walker']['people'][0]['id'] == 'walker-1'
    assert len(by_name['s-course']['cones']) == 12


def test_a_checkout_without_the_campus_world_says_what_to_run(tmp_path, monkeypatch, capsys):
    """A new worktree has no campus world (it is made, not in git): say so, no false score."""
    monkeypatch.setattr(course_run, 'ROOT', tmp_path)
    assert course_run.main(['s-course', '--out', str(tmp_path / 'run')]) == course_run.CAN_NOT
    assert 'pixi run campus' in capsys.readouterr().err


def test_the_fence_is_lethal_just_outside_the_area_and_free_inside():
    """The area's edge goes to the costmaps: the planner keeps the car in (s-course-walker)."""
    course = courses.load('s-course-walker')
    g = courses.fence(course)
    long, wide = course.area

    def cost(x, y):
        """Return the fence's cost at a point given in the course's own frame."""
        p = course.corner.put(x, y)
        i = int((p.x - g.origin[0]) / g.resolution)
        j = int((p.y - g.origin[1]) / g.resolution)
        assert 0 <= i < g.width and 0 <= j < g.height
        return g.costs[j * g.width + i]

    assert len(g.costs) == g.width * g.height
    for x, y in ((0.3, 0.3), (long / 2, wide / 2), (long - 0.3, wide - 0.3)):
        assert cost(x, y) == 0
    for x, y in ((-0.3, wide / 2), (long + 0.3, wide / 2), (long / 2, -0.3),
                 (long / 2, wide + 0.3), (-1.5, -1.5)):
        assert cost(x, y) == courses.LETHAL
    # The start, every gate and the people's paths are inside: nothing the course asks
    # for is fenced off.
    for p in [course.start] + [gate.pose for gate in course.gates]:
        i = int((p.x - g.origin[0]) / g.resolution)
        j = int((p.y - g.origin[1]) / g.resolution)
        assert g.costs[j * g.width + i] == 0


def test_a_lost_spawn_reply_is_asked_again():
    answer = courses.spawn_answer
    assert answer(1, courses.SPAWN_OK) == 'placed'
    assert answer(1, None) == 'again'                    # no reply in time
    assert answer(2, courses.SPAWN_NAME_TAKEN) == 'placed'   # the first try landed
    assert answer(1, courses.SPAWN_NAME_TAKEN) == 'again'    # an old run's: ask again...
    assert answer(courses.SPAWN_TRIES, None) == 'failed'     # ...but only so often
    assert answer(courses.SPAWN_TRIES, 5) == 'failed'


def test_a_person_hit_fails_the_run_in_a_big_red_line(course, tmp_path):
    poses = along(course, ROUND)
    hit = courses.Hit('walker-1', 'person', poses[40][0], 1.4, poses[40][1], poses[40][2])
    score = courses.score(course, poses, arrived=True, outline=CAR, contacts=[hit])
    assert not score.ok, 'every gate passed, and still a fail'
    assert score.answers()[0] == ('No person hit?', False, 'HIT walker-1')
    assert score.hit_line() == 'A PERSON WAS HIT: walker-1 at 1.4 m/s, 4.0 s in'
    lines = course_run.table(score, colour=True)
    assert lines[0].startswith(course_run.RED) and 'A PERSON WAS HIT' in lines[0]
    assert 'A PERSON WAS HIT' in course_run.table(score)[0]
    kept = course_run.result(course, score, 'mpc', '')
    assert kept['HIT'] == score.hit_line() and kept['people_hit'][0]['name'] == 'walker-1'
    assert list(kept)[:5] == ['course', 'where', 'follower', 'passed', 'why']
    course_run.picture(course, poses, score, tmp_path / 'path.png')
    assert (tmp_path / 'path.png').stat().st_size > 5000


def test_no_contact_scores_as_before(course):
    poses = along(course, ROUND)
    before = courses.score(course, poses, arrived=True, outline=CAR)
    after = courses.score(course, poses, arrived=True, outline=CAR, contacts=[],
                          cones_now={f'course_cone_{i}': c
                                     for i, c in enumerate(course.cones, 1)})
    assert after == before and after.ok


def test_a_cone_the_car_pushed_is_touched_and_says_how_far(course):
    poses = along(course, ROUND)
    x, y = course.cones[2]
    pushed = courses.Hit('course_cone_3', 'pushed', poses[10][0], 1.0, x, y)
    score = courses.score(course, poses, arrived=True, outline=CAR, contacts=[pushed],
                          cones_now={'course_cone_3': (x + 0.6, y + 0.8), 'walker-1': (0, 0)})
    assert score.touched == [3] and not score.ok
    assert score.pushed == {3: pytest.approx(1.0)}
    assert any('cone 3 1.00 m' in line for line in course_run.table(score))
    assert course_run.result(course, score, 'mpc', '')['cones_pushed_m'] == {3: 1.0}


def test_a_wall_stopped_at_is_listed_and_fails_the_run(course):
    poses = along(course, ROUND)
    wall = courses.Hit('world', 'wall', poses[5][0], 0.8)
    score = courses.score(course, poses, arrived=True, outline=CAR, contacts=[wall])
    assert not score.ok and score.walls == [wall]
    assert course_run.result(course, score, 'mpc', '')['stopped_against'] == ['world']


def test_the_contacts_kept_read_back(tmp_path):
    (tmp_path / 'contacts.jsonl').write_text(
        '{"t": 3.0, "other": "walker-1", "kind": "person", "speed": 1.2, "x": 1.0, '
        '"y": 2.0, "impulse": 0.0}\n')
    (tmp_path / 'cones.json').write_text('{"course_cone_1": [1.0, 2.0]}')
    assert course_run.read_contacts(tmp_path / 'contacts.jsonl') == [
        courses.Hit('walker-1', 'person', 3.0, 1.2, 1.0, 2.0)]
    assert course_run.read_cones(tmp_path / 'cones.json') == {'course_cone_1': (1.0, 2.0)}
    assert course_run.read_contacts(tmp_path / 'none.jsonl') == []
    assert course_run.read_cones(tmp_path / 'none.json') == {}
