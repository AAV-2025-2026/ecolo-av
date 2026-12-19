"""allan_core: known noise comes back off the curve; repeats are counted, never dropped."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import allan_core as core  # noqa: E402
import numpy as np  # noqa: E402

RATE = 200.0


def stream(white, walk, seconds=600, rate=RATE, seed=1):
    """Make a rate signal: white noise (units/sqrt(Hz)) plus a random-walk bias (units/s/√Hz)."""
    rng = np.random.default_rng(seed)
    n = int(seconds * rate)
    dt = 1.0 / rate
    noise = white / np.sqrt(dt) * rng.standard_normal(n)
    bias = np.cumsum(walk * np.sqrt(dt) * rng.standard_normal(n))
    return noise + bias


def test_design_stream_comes_back():
    # The design's test: 600 s at 200 Hz, seed 1; white within 10 %, walk within 30 %.
    white, walk = 0.003, 0.003
    tau, ad, _ = core.adev(stream(white, walk), RATE)
    f = core.fit(tau, ad)
    assert abs(f['white'] / white - 1) < 0.10, f
    assert f['walk_reached'], f
    assert abs(f['walk'] / walk - 1) < 0.30, f
    assert f['instability_reached'], f    # the curve turns up: its floor is inside


def test_white_alone_has_its_slope_and_no_walk():
    tau, ad, err = core.adev(stream(0.01, 0.0, seconds=300), RATE)
    s = core.slopes(tau, ad)
    assert np.all(np.abs(s[:len(s) // 2] + 0.5) < 0.1)
    assert np.all(err > 0) and np.all(err < ad)
    f = core.fit(tau, ad)
    assert abs(f['white'] / 0.01 - 1) < 0.10
    assert not f['walk_reached']          # only an upper bound, and said so
    assert not f['instability_reached']   # pure white noise keeps falling
    assert 'upper bound' in f['walk_from']


def test_a_walk_bound_never_rises_above_the_curve():
    # White noise plus a 10 Hz tone: the tone's hump rises at short taus like a walk.
    n = int(600 * RATE)
    tt = np.arange(n) / RATE
    x = 0.002 * np.sin(2 * np.pi * 10.0 * tt) + stream(0.0001, 0.0, seconds=600)
    tau, ad, _ = core.adev(x, RATE)
    f = core.fit(tau, ad)
    assert not f['walk_reached']
    line = f['walk'] * np.sqrt(tau / 3.0)
    assert np.all(line <= ad * (1 + 1e-9))          # a bound: under the curve everywhere
    assert np.isclose(line, ad, rtol=1e-9).any()     # and the tightest: it touches it


def test_held_values_keep_white_above_tau_min():
    # The Yahboom sends each value 4 times: the curve bends below ~20 ms, not above.
    x = stream(0.003, 0.0, seconds=300, rate=50.0)
    held = np.repeat(x, 4)
    tau, ad, _ = core.adev(held, RATE)
    f = core.fit(tau, ad, tau_min=10 * 4 / RATE)
    assert abs(f['white'] / 0.003 - 1) < 0.10, f


def test_quality_counts_repeats_without_dropping_them():
    n = 2000
    t = np.arange(n) / RATE
    rows = np.repeat(np.random.default_rng(2).standard_normal((n // 4, 6)), 4, axis=0)
    rows[:, 2] = 0.0                       # gz zeroed when still
    q = core.quality(t, rows)
    assert q['samples'] == n               # nothing dropped
    assert q['runs'] == {4: n // 4}
    assert abs(q['new_rate'] - RATE / 4) < 1
    assert q['held']
    assert q['suppressed'] == ['gz']
    assert q['zeros']['gz'] == 1.0
    assert q['gaps'] == 0 and q['non_increasing'] == 0 and q['missing'] == 0


def test_quality_finds_gaps_and_bad_stamps():
    t = np.arange(1000) / RATE
    t[500:] += 0.1                         # a 100 ms gap: 20 samples missing
    t[700] = t[699]                        # a repeated stamp
    rows = np.random.default_rng(3).standard_normal((1000, 6))
    rows[10, 0] = np.nan
    q = core.quality(t, rows)
    assert q['gaps'] == 1
    assert q['non_increasing'] == 1
    assert q['missing'] == 20
    assert q['not_finite'] == 1
    assert not q['held']


def test_model_leaves_out_suppressed_axes_and_marks_bounds():
    fits = {a: {'white': 1.0, 'walk': 2.0, 'walk_reached': True} for a in core.AXES}
    fits['gz'] = {'white': 9.0, 'walk': 9.0, 'walk_reached': True}
    fits['ay']['walk_reached'] = False
    m = core.model(fits, suppressed=['gz'], source='test')
    assert m['gyro_white'] == 1.0          # gz's 9.0 left out
    assert m['accel_white'] == 1.0
    assert 'upper bound on ay' in m['notes']['accel']
    assert 'gz' not in m['notes']['gyro']
    assert 'gyro_white' not in core.model(fits, suppressed=['gx', 'gy', 'gz'])
    fits['gx'] = {'white': 5.0, 'white_clean': False, 'walk': 2.0, 'walk_reached': True}
    m = core.model(fits, suppressed=['gz'])
    assert m['gyro_white'] == 1.0          # gx's unclean 5.0 left out while gy is clean
    assert 'white without gx' in m['notes']['gyro']


def test_tilt_of_gravity():
    roll, pitch, g = core.tilt([0.0, 0.0, 9.80665])
    assert roll == 0.0 and pitch == 0.0 and abs(g - 9.80665) < 1e-12
    roll, _, _ = core.tilt([0.0, 9.80665 * np.sin(0.1), 9.80665 * np.cos(0.1)])
    assert abs(roll - 0.1) < 1e-12


def test_tone_is_found_and_sized():
    rng = np.random.default_rng(4)
    n = 60000
    tt = np.arange(n) / RATE
    x = 0.05 * np.sin(2 * np.pi * 10.0 * tt) + 0.01 * rng.standard_normal(n)
    tn = core.tone(x, RATE)
    assert abs(tn['freq'] - 10.0) < 0.002
    assert abs(tn['amplitude'] / 0.05 - 1) < 0.02
    assert tn['share'] > 0.9 and tn['prominence'] > 1000
    quiet = core.tone(0.01 * rng.standard_normal(n), RATE)
    assert quiet['share'] < 0.01 and quiet['prominence'] < 100


def test_tone_keeps_its_size_on_a_long_record():
    # Two hours: the frequency must be found to well under 1/7200 Hz (found on 17 Dec).
    n = int(7200 * RATE)
    tt = np.arange(n) / RATE
    x = (0.05 * np.sin(2 * np.pi * 10.00002 * tt)
         + 0.01 * np.random.default_rng(5).standard_normal(n))
    tn = core.tone(x, RATE)
    assert abs(tn['amplitude'] / 0.05 - 1) < 0.02, tn
    assert abs(tn['freq'] - 10.00002) < 1e-5, tn
    # The module's clock wanders: sample k is not at k / rate. With the stamps, still found.
    stamps = tt * (1 + 2e-4 * np.sin(2 * np.pi * tt / 3600.0))
    y = 0.05 * np.sin(2 * np.pi * 10.0 * stamps)
    assert core.tone(y, RATE, t=stamps)['amplitude'] > 0.049
    assert core.tone(y, RATE)['amplitude'] < 0.045   # what went wrong without them


def test_a_slow_bump_does_not_pass_for_white_noise():
    # gx on 17 Dec: a hump at tau 5-10 s whose falling side has slope -1/2 too.
    n = int(3600 * RATE)
    tt = np.arange(n) / RATE
    x = stream(0.0001, 0.0, seconds=3600) + 0.0004 * np.sign(np.sin(2 * np.pi * tt / 20.0))
    tau, ad, _ = core.adev(x, RATE)
    f = core.fit(tau, ad)
    assert abs(f['white'] / 0.0001 - 1) < 0.15, f
    assert f['white_clean'], f


def test_whole_periods_hide_a_tone_without_subtracting_it():
    # 17 Dec: a steady 10 Hz tone ten times the white noise's spread on each reading.
    n = int(1800 * RATE)
    tt = np.arange(n) / RATE
    white = 0.0006
    x = stream(white, 0.0, seconds=1800) + 0.055 * np.sin(2 * np.pi * 10.0 * tt + 0.3)
    tau, ad, _ = core.adev(x, RATE)
    plain = core.fit(tau, ad, tau_min=0.2)
    tau_n, ad_n, _ = core.adev(x, RATE, period=0.1)
    assert np.allclose(np.round(tau_n / 0.1), tau_n / 0.1)
    nulled = core.fit(tau_n, ad_n, tau_min=0.2)
    assert abs(nulled['white'] / white - 1) < 0.10, nulled
    assert plain['white'] > 1.1 * white, plain    # the tone inflates the plain curve
