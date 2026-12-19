"""The nightly scores' numbers: reading a run, the CSV, the nights, the graph."""

import nightly_scores as scores

import pytest

COURSE = {
    'course': 's-course', 'passed': True, 'why': '',
    'answers': [{'question': 'Through every gate, in order?', 'passed': True,
                 'what': '5 of 5'},
                {'question': 'No cone touched?', 'passed': True, 'what': 'none'}],
    'closest_m': 3.172, 'seconds': 113.2,
}

PARKED = (
    'PASS  start-up (parked car): ... navigation is up\n'
    'PASS  parked car: the lidar had it 17.8 m away (0.99 m off its middle); the camera '
    'named it a vehicle 17.8 m away; its box 4.5 m long at most, 4.5 m once named (its '
    "middle 0.70 m off the car's at the closest); went round it and reached the goal; "
    '1.26 m clear at the closest, 0.00 m/s at the slowest beside it\n')


def test_a_course_gives_its_gates_time_and_closest():
    assert scores.from_course(COURSE) == ('1', '5/5', '113.2', '3.17', '')


def test_a_course_with_no_result_has_no_score():
    assert scores.from_course(None) == ('', '', '', '', 'no score')


def test_a_failed_course_keeps_its_numbers():
    failed = dict(COURSE, passed=False, why='the navigator gave up')
    failed['answers'] = [dict(COURSE['answers'][0], what='3 of 5')]
    assert scores.from_course(failed) == ('0', '3/5', '113.2', '3.17', 'the navigator gave up')


def test_the_parked_car_named_round_it_and_its_box():
    assert scores.from_parked(PARKED) == (
        '1', 'named', '1.26', '4.5', 'went round it and reached the goal')


def test_the_parked_car_never_named_fails_with_its_clearance():
    out = ('FAIL  parked car: the lidar had it 17.0 m away (1.0 m off its middle); never '
           "named a vehicle (its names: ['unknown']); its box 0.6 m long at most, never "
           'named; stopped before it; 2.10 m clear at the closest')
    assert scores.from_parked(out) == ('0', 'not named', '2.10', '', 'stopped before it')


def test_the_parked_car_not_run_has_no_score():
    out = 'FAIL  parked car: NOT RUN: no models/rf-detr-nano.onnx in this checkout'
    passed, gates, _, _, note = scores.from_parked(out)
    assert (passed, gates) == ('', '')
    assert note.startswith('NOT RUN')
    assert scores.from_parked('nothing printed')[-1] == 'no score'


def test_rows_go_to_the_csv_under_one_header(tmp_path):
    table = tmp_path / 'nightly' / 'scores.csv'
    scores.append(table, scores.Row('2026-12-17 02:00', 'abc', 's-course', 1, passed='1',
                                    time_s='113.2'))
    scores.append(table, scores.Row('2026-12-17 02:05', 'abc', 's-course', 2, passed='0'))
    lines = table.read_text().splitlines()
    assert lines[0].split(',') == scores.COLUMNS
    assert len(lines) == 3
    rows = scores.read(table)
    assert [r['passed'] for r in rows] == ['1', '0']
    assert scores.read(tmp_path / 'none.csv') == []


def rows():
    def row(date, test, n, passed, time_s='', closest=''):
        return {'date': date, 'test': test, 'run': str(n), 'passed': passed,
                'time_s': time_s, 'closest_m': closest, 'gates': '', 'box_m': ''}
    return [row('2026-12-16 02:00', 's-course', 1, '1', '110.0', '3.1'),
            row('2026-12-16 02:05', 's-course', 2, '', ''),
            row('2026-12-17 02:00', 's-course', 1, '0', '130.0', '2.0'),
            row('2026-12-17 02:10', 'parked-car', 1, '1', '', '1.2')]


def test_nights_count_passes_out_of_every_run():
    got = scores.nights(rows(), 's-course')
    assert [(d, p, n) for d, p, n, _ in got] == [('2026-12-16', 1, 2), ('2026-12-17', 0, 1)]
    assert got[0][3][0] == (110.0, 3.1, True)
    assert got[0][3][1] == (None, None, False)


def test_a_nights_summary_has_a_line_a_test():
    lines = scores.summary(rows(), '2026-12-17 01:59')
    assert lines[0].startswith('s-course: 0 of 1 passed (FAIL, 130.0 s, 2.0 m closest')
    assert lines[1].startswith('parked-car: 1 of 1 passed')


def test_the_graph_is_drawn(tmp_path):
    pytest.importorskip('matplotlib')
    picture = scores.draw(rows(), tmp_path / 'scores.png')
    assert picture.stat().st_size > 1000
    assert scores.draw([], tmp_path / 'none.png') is None
