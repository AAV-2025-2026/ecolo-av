"""tools/hard_stop_score.py: the level body against the true sway, the ground ring."""

import math
import random

from hard_stop_score import (ahead, bias_verdict, gyro_noise, pool, replay_samples, ring_scores,
                             RUN_SPREAD, runs_bias, seeds_summary, seeds_verdict, stutter,
                             sway_scores, true_pitch_rates, verdict, with_gyro_noise)
import pytest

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
    # The car's own lane: the stop sign's post at y -2 is beside it.
    assert ahead([(1.0, 0.0, 0.1), (5.0, 1.4, 0.1), (5.0, -2.0, 0.1), (31.0, 0.0, 0.1)]) == 1
    clouds = ([{'phase': 'steady', 'ahead': 0}] * 3 + [{'phase': 'stop', 'ahead': 17}]
              + [{'phase': 'after', 'ahead': 0}])
    ring = ring_scores(clouds)
    assert ring['stop']['ahead_max'] == 17 and ring['steady']['ahead_max'] == 0
    assert 'ground ring: 17' in verdict(sway_scores(stop(1.0)), ring)
    assert verdict(sway_scores(stop(1.0)), ring_scores([{'phase': 'stop', 'ahead': 0}])) is None
    # 20 Dec: the stop sign's post alone, 23 steady and 26 stopping, is no ring.
    post = ring_scores([{'phase': 'steady', 'ahead': 23}, {'phase': 'stop', 'ahead': 26}])
    assert verdict(sway_scores(stop(1.0)), post) is None


def recording(sigma=0.02, seed=5, n=500, dt=0.02):
    """Make a raw.json's IMU: a pitch swinging at 1 Hz, the gyro reading its rate plus noise."""
    draw = random.Random(seed)
    pitch = [0.02 * math.sin(2 * math.pi * i * dt) for i in range(n)]
    imu, true = [], []
    for i in range(n):
        t = 10.0 + i * dt
        rate = (pitch[i] - pitch[i - 1]) / dt if i else 0.0
        imu.append((t, 0.001, rate + draw.gauss(0.0, sigma), 0.0, 0.1, 0.0, 9.81))
        true.append((t, pitch[i]))
    return {'imu': imu, 'imu_true': true, 't0': 12.0}


def test_the_gyro_noise_is_found_and_swapped():
    raw = recording()
    rates = true_pitch_rates(raw)
    assert rates[0] is None and all(r is not None for r in rates[1:])
    rms = math.sqrt(sum(n * n for n in gyro_noise(raw)) / len(gyro_noise(raw)))
    assert 0.018 < rms < 0.022                      # Ravensim's plain gyro: 0.02 rad/s
    clean = with_gyro_noise(raw, None)
    assert gyro_noise(clean) == [0.0] * 499
    assert clean['imu'][7][1] == raw['imu'][7][1]    # the other axes as recorded
    fresh = with_gyro_noise(raw, 3)
    assert fresh == with_gyro_noise(raw, 3) != with_gyro_noise(raw, 4)
    rms = math.sqrt(sum(n * n for n in gyro_noise(fresh)) / 499)
    assert 0.018 < rms < 0.022
    assert gyro_noise(fresh) != gyro_noise(raw)
    assert raw['imu'][7] == recording()['imu'][7]    # the recording left as it was


def test_a_reading_with_no_true_pitch_keeps_its_own():
    raw = recording(n=10)
    del raw['imu_true'][4]
    rates = true_pitch_rates(raw)
    assert rates[4] is None and rates[5] is None and rates[6] is not None
    assert with_gyro_noise(raw, None)['imu'][4][2] == raw['imu'][4][2]


def test_the_replays_csv_is_read():
    csv = 't,true,level,tilt,slope,predicted\n-0.5,0.0,0.001,0,0,0\n0.3,-0.02,-0.019,0,0,0\n'
    assert replay_samples(csv) == [(-0.5, 0.0, 0.001), (0.3, -0.02, -0.019)]
    assert sway_scores(replay_samples(csv))['peak_error_pct'] == pytest.approx(-5.0)


def test_the_verdict_is_the_mean_over_seeds():
    # 20 Dec, s404 replayed with seeds 1-8: one run anywhere from -35 to +31 %.
    s = seeds_summary([9.0, 11.6, 31.1, -2.9, 14.5, -7.5, -34.8, -1.7])
    assert s['runs'] == 8 and s['within'] == 4
    assert s['mean_pct'] == pytest.approx(2.41, abs=0.01)
    assert s['spread_pct'] == pytest.approx(19.4, abs=0.1)
    assert s['mean_uncertainty_pct'] == pytest.approx(s['spread_pct'] / math.sqrt(8))
    assert seeds_verdict(s) is None
    high = seeds_summary([12.0, 14.0, 9.0, None])
    assert high['runs'] == 3 and '+12 %' in seeds_verdict(high)
    assert seeds_summary([]) == {} and 'nothing replayed' in seeds_verdict({})
    assert seeds_summary([4.0])['spread_pct'] == 0.0


def test_runs_pool_their_replays():
    def one(fresh, model, live, ring=None):
        return {'seed': 1, 'sway': {'peak_error_pct': live}, 'ring_verdict': ring,
                'replays': {'fresh_noise': seeds_summary(fresh), 'model_pct': model}}

    s = pool([one([20.0, 4.0], 8.0, 1.0), one([-6.0, 2.0], -2.0, -13.0)])
    assert s['fresh_noise_pct']['runs'] == 4 and s['fresh_noise_pct']['mean_pct'] == 5.0
    assert s['model_pct']['mean_pct'] == 3.0 and s['live_pct']['within'] == 1
    assert s['verdict'] == 'good'
    s = pool([one([20.0, 14.0], 8.0, 1.0, 'a ground ring: 3'), one([], None, None)])
    assert '+17 %' in s['verdict'] and 'a ground ring: 3' in s['verdict']
    assert 'nothing replayed' in pool([one([], None, None)])['verdict']


def test_the_verdict_knows_its_runs_share_their_noise():
    # 22 Dec: one run's 64 replays moved ±8 % run to run, not the ±2.5 % they'd say alone.
    b = runs_bias([6.0, 2.0, 10.0])
    assert b['runs'] == 3 and b['mean_pct'] == pytest.approx(6.0)
    assert b['run_spread_pct'] == pytest.approx(4.0)
    assert b['uncertainty_pct'] == pytest.approx(4.0 / math.sqrt(3))
    assert not b['sure'] and bias_verdict(b) is None
    # Too few runs to know their spread: never under RUN_SPREAD a run.
    one = runs_bias([1.0])
    assert one['uncertainty_pct'] == pytest.approx(RUN_SPREAD) and one['sure']
    assert runs_bias([5.0, 5.0])['uncertainty_pct'] == pytest.approx(RUN_SPREAD / math.sqrt(2))
    high = runs_bias([14.0, 12.0, None])
    assert high['runs'] == 2 and '+13 %' in bias_verdict(high)
    assert runs_bias([]) == {} and 'nothing replayed' in bias_verdict({})


def test_the_pooled_verdict_is_the_mean_of_the_runs_means():
    def one(fresh, model=0.0, live=0.0):
        return {'seed': 1, 'sway': {'peak_error_pct': live}, 'ring_verdict': None,
                'replays': {'fresh_noise': seeds_summary(fresh), 'model_pct': model}}

    # Three replays in one run, one in the other: each run counts once.
    s = pool([one([11.0, 12.0, 13.0]), one([2.0])])
    assert s['bias_pct']['mean_pct'] == pytest.approx(7.0)
    assert s['fresh_noise_pct']['mean_pct'] == pytest.approx(9.5)
    assert s['verdict'] == 'good'


def test_a_stop_in_fits_is_left_out():
    # Braking at 1.6 m/s² every 20 ms: smooth. One step held (the brake late): a fit.
    smooth = [(30.0 + 0.02 * i, 3.0 - 0.032 * i) for i in range(100)]
    assert stutter(smooth, 30.0) == pytest.approx(0.0, abs=1e-9)
    fits = [(t, v + (0.03 if i == 40 else 0.0)) for i, (t, v) in enumerate(smooth)]
    assert stutter(fits, 30.0) == pytest.approx(3.0)
    assert stutter([], 30.0) is None

    def one(mean, jerk):
        return {'seed': mean, 'sway': {'peak_error_pct': mean}, 'ring_verdict': None,
                'stutter_mps2': jerk,
                'replays': {'fresh_noise': seeds_summary([mean]), 'model_pct': mean}}

    s = pool([one(4.0, 0.04), one(30.0, 3.0), one(6.0, None)])
    assert s['stuttered'] == [30.0] and s['bias_pct']['mean_pct'] == pytest.approx(5.0)
    assert s['verdict'] == 'good'
    assert 'every stop stuttered' in pool([one(4.0, 3.0)])['verdict']
