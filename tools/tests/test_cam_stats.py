"""cam_stats.py: the numbers behind pixi run cam-check."""

from cam_stats import CamStats, percentile, seen_words


def test_percentile_nearest_rank():
    assert percentile([], 0.5) == 0.0
    assert percentile([3.0, 1.0, 2.0], 0.5) == 2.0
    assert percentile(list(range(1, 101)), 0.95) == 95


def test_seen_words_most_first():
    assert seen_words([]) == 'nothing'
    assert seen_words(['cup', 'person', 'person']) == '2 person, 1 cup'


def test_a_run_summed_up():
    stats = CamStats()
    for i in range(11):
        labels = ['person', 'person'] if i == 5 else (['person'] if i < 8 else ['cup'])
        stats.add(now=10.0 + 0.1 * i, stamp=10.0 + 0.1 * i - 0.04, labels=labels)
    s = stats.summary()
    assert s['pictures'] == 11
    assert abs(s['per_second'] - 10.0) < 1e-6
    assert abs(s['ms_median'] - 40.0) < 0.1
    assert s['pictures_with'] == {'person': 8, 'cup': 3}
    assert s['boxes']['person'] == 9
    assert s['most_people'] == 2
    assert stats.people_now() == 0
    assert abs(stats.rate() - 10.0) < 1e-6
    assert 'now: 1 cup' in stats.line()


def test_a_late_picture_never_counts_below_zero():
    stats = CamStats()
    stats.add(now=1.0, stamp=2.0, labels=[])
    assert stats.summary()['ms_median'] == 0.0
