"""After the nightly drives: the benchmarks every night, the profile on Sundays (R8)."""

import datetime

import nightly


def test_the_benchmarks_every_night_and_the_profile_on_sundays():
    monday, sunday = datetime.date(2026, 12, 21), datetime.date(2026, 12, 27)
    assert [name for name, _ in nightly.extras(monday)] == ['benchmark']
    assert [name for name, _ in nightly.extras(sunday)] == ['benchmark', 'profile']
    profile = dict(nightly.extras(sunday))['profile']
    assert profile[1] == '--local' and profile[-1].endswith('tools/profile_run.py')
