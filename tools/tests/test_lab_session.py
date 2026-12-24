"""lab_session.py's reading of the hidden numbers and of a fit's lines (no ROS)."""

import lab_session


def test_the_hidden_numbers_are_read():
    assert lab_session.hidden_numbers('steer_lag=0.25,steer_dead_time=0.04') == {
        'steer_lag': 0.25, 'steer_dead_time': 0.04}
    assert lab_session.hidden_numbers('') == {}


def test_a_fits_lines_give_the_numbers_found():
    lines = ['steer_lag: 0.262         # s, car-fit lag, residual 4 % of the spread',
             'steer_dead_time: 0.030   # s', '# verdict: slower sweeps (0.29 s ...): ...']
    assert lab_session.found_numbers(lines) == {'steer_lag': 0.262, 'steer_dead_time': 0.03}


def test_the_runs_are_read_from_a_snapshot():
    assert lab_session.lab_runs(None) == {}
    assert lab_session.lab_runs({'places': {'lab_runs': {'steer': []}}}) == {'steer': []}
