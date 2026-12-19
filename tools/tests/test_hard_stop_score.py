"""tools/hard_stop_score.py: the level body against the true sway, the ground ring."""

import math

from hard_stop_score import ahead, ring_scores, sway_scores, verdict

DEG = math.radians(1.0)


def stop(level_gain, lag=0.0):
    """Make a damped nose-down swing after the e-stop; the level body scaled and late."""
    def true(at):
        if at < 0:
            return 0.0
        swing = math.exp(-1.5 * at) * math.sin(6.0 * at + 0.6) / math.sin(0.6)
        return -1.26 * DEG * swing * (1 - math.exp(-20 * at))

    return [(i * 0.02, true(i * 0.02), level_gain * true(i * 0.02 - lag))
            for i in range(-50, 200)]


def test_a_level_body_that_follows_scores_near_zero():
    s = sway_scores(stop(1.0))
    assert s['true_peak_deg'] == s['level_body_peak_deg']
    assert s['rms_error_deg'] == 0.0 and s['peak_error_pct'] == 0.0


def test_one_reading_high_is_caught():
    s = sway_scores(stop(1.45))           # 18 Dec: 1.83° against 1.26°
    assert 44 < s['peak_error_pct'] < 46
    assert '+45 %' in verdict(s, {})


def test_late_is_a_bigger_rms_not_a_bigger_peak():
    late = sway_scores(stop(1.0, lag=0.17))
    assert late['rms_error_deg'] > 0.1
    assert abs(late['peak_error_pct']) < 10


def test_silence_and_the_window():
    assert sway_scores([(0.5, DEG, float('nan'))]) == {}
    assert sway_scores([(-2.0, DEG, DEG), (5.0, DEG, DEG)]) == {}
    assert 'said nothing' in verdict({}, {})


def test_the_ring_counts_only_the_road_ahead():
    assert ahead([(1.0, 0.0, 0.1), (5.0, 3.9, 0.1), (5.0, 4.1, 0.1), (31.0, 0.0, 0.1)]) == 1
    clouds = ([{'phase': 'steady', 'ahead': 0}] * 3 + [{'phase': 'stop', 'ahead': 7}]
              + [{'phase': 'after', 'ahead': 0}])
    ring = ring_scores(clouds)
    assert ring['stop']['ahead_max'] == 7 and ring['steady']['ahead_max'] == 0
    assert 'ground ring: 7' in verdict(sway_scores(stop(1.0)), ring)
    assert verdict(sway_scores(stop(1.0)), ring_scores([{'phase': 'stop', 'ahead': 0}])) is None
