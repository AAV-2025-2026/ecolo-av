"""crowd.py: a course's people as the crowd's parameters (no ROS)."""

import json

import courses
import crowd


def test_the_walker_course_gives_its_walker_in_the_map_frame():
    course = courses.load('s-course-walker')
    walkers = json.loads(crowd.walkers_json(course))
    assert [w['id'] for w in walkers] == ['walker-1']
    w = walkers[0]
    assert (w['speed'], w['start_after'], w['then']) == (1.2, 5.0, 'back')
    assert [tuple(p) for p in w['path']] == list(course.people[0].path)


def test_a_person_standing_is_a_walker_that_stops_at_once():
    p = crowd.person_json('20,5', 1)
    assert p['id'] == 'person-1' and p['then'] == 'stop'
    assert p['path'][0] == [20.0, 5.0]


def test_print_gives_every_parameter_and_stays_local(capsys):
    assert crowd.main(['--person', '20,5', '--print']) == 0
    lines = capsys.readouterr().out.splitlines()
    names = [line.split(':=')[0] for line in lines]
    assert names == ['peer', 'walkers', 'cones', 'map_id', 'datum_lat', 'datum_lon',
                     'world_range', 'world_peers', 'world_domain']
    assert 'world_range:=LOCALHOST' in lines
    assert lines[0].endswith('/crowd')
