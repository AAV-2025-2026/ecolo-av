"""
Allan deviation for the IMU's noise (T6.5): no ROS, no files; tested in tools/tests.

tools/allan.py reads a still recording and hands its samples here. The design:
docs/designs/2026-12-06_physics-and-sensor-parts.md, section 7 (step 0).

  adev(x, rate)          the overlapping Allan deviation of one axis, at log-spaced taus;
                         with period=, only at whole multiples of a tone's period, where
                         a steady tone adds nothing (the noise without it, unsubtracted)
  fit(taus, ad, ...)     white noise, bias instability and bias random walk off the curve
  quality(t, samples)    the recording's health: rate, stamp steps, gaps, repeated
                         samples, exact zeros. It counts repeats; it never drops them
                         (a real reading may repeat by quantization)
  tone(x, rate)          the strongest spectral line and its share of the spread: a
                         periodic disturbance (T6.5 found one at 10 Hz) bends the curve
                         and is not sensor noise, so it is reported, never subtracted
  model(fits, ...)       the sensor model file's numbers (imu_yahboom.yaml's keys)

Units: a gyro axis in rad/s gives white noise in rad/s/sqrt(Hz) and the walk in
rad/s^2/sqrt(Hz); an accelerometer axis in m/s^2 gives m/s^2/sqrt(Hz) and m/s^3/sqrt(Hz).
The same numbers as Kalibr's IMU noise model, which Ravensim's sim-core uses.

How each number is read off the curve (IEEE Std 952-1997, annex C):
  white (N)    the -1/2 slope's line at tau = 1 s: sigma(tau) * sqrt(tau), taken on the
               first stretch (shortest taus) where the curve's slope is near -1/2
  instability  the curve's minimum / 0.664, and the tau where it sits; "not reached"
               while the curve still falls at the longest tau (an upper bound then)
  walk (K)     the +1/2 slope's line at tau = 3 s: sigma(tau) * sqrt(3 / tau), taken where
               the slope is near +1/2 (the last such stretch). If the curve never
               turns up that steeply, the walk is "not reached": the number given is
               then an upper bound
"""

import math

import numpy as np

AXES = ('gx', 'gy', 'gz', 'ax', 'ay', 'az')
SLOPE_TOL = 0.15     # how far from -1/2 or +1/2 a stretch of the curve may be


def adev(x, rate, points=60, min_clusters=9, period=None):
    """
    Return the overlapping Allan deviation of samples x taken at `rate` Hz.

    Return (taus, adevs, errs): taus in s, adevs in x's units, errs the 1-sigma
    uncertainty of each point (sigma / sqrt(2 (N/m - 1)), N samples, m per cluster).
    The longest tau keeps at least `min_clusters` clusters.

    period: only taus that are whole multiples of it (s). A steady sine of that period
    adds nothing to the Allan deviation there (its average over a whole number of cycles
    is zero), so the curve shows the noise without it, and nothing is subtracted.
    """
    x = np.asarray(x, dtype=float)
    n = len(x)
    if n < 3 * min_clusters:
        raise ValueError(f'{n} samples: too few for an Allan deviation')
    theta = np.concatenate(([0.0], np.cumsum(x))) / rate
    m_max = max(1, n // min_clusters)
    if period is None:
        ms = np.unique(np.logspace(0, math.log10(m_max), points).astype(int))
    else:
        k_max = max(1, int(m_max / (period * rate)))
        ks = np.unique(np.logspace(0, math.log10(k_max), points).astype(int))
        ms = np.unique(np.round(ks * period * rate).astype(int))
        ms = ms[(ms >= 1) & (ms <= m_max)]
    taus, devs, errs = [], [], []
    for m in ms:
        tau = m / rate
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        var = np.sum(d * d) / (2 * tau * tau * len(d))
        sigma = math.sqrt(var)
        taus.append(tau)
        devs.append(sigma)
        errs.append(sigma / math.sqrt(2 * max(n / m - 1, 1)))
    return np.array(taus), np.array(devs), np.array(errs)


def slopes(taus, ad):
    """Return the curve's local log-log slope at each point (central differences)."""
    return np.gradient(np.log(ad), np.log(taus))


def _first_run(mask, length=3):
    """Only the first run of at least `length` True values in mask (else the mask as is)."""
    mask = np.asarray(mask, dtype=bool)
    i = 0
    while i < len(mask):
        if mask[i]:
            j = i
            while j < len(mask) and mask[j]:
                j += 1
            if j - i >= length:
                out = np.zeros_like(mask)
                out[i:j] = True
                return out
            i = j
        else:
            i += 1
    return mask


def fit(taus, ad, tau_min=0.0, walk_window=(None, None), white_max_tau=10.0):
    """
    White noise, bias instability and bias random walk off one Allan curve.

    tau_min: ignore shorter taus (a module that holds each value for several frames bends
    the curve there). white_max_tau: white noise is looked for only up to here.
    walk_window: (lo, hi) in s for the walk's +1/2 stretch; None = any.
    Return a dict; 'white_from' and 'walk_from' say how each number was read.
    """
    taus = np.asarray(taus, dtype=float)
    ad = np.asarray(ad, dtype=float)
    ok = (taus >= tau_min) & (ad > 0)
    t, a = taus[ok], ad[ok]
    if len(t) < 3:
        raise ValueError('too few taus left to fit')
    s = slopes(t, a)
    out = {}

    # White noise shows at the short taus: take the FIRST stretch of -1/2 (a slow bump
    # further on has a falling side of -1/2 too, and is not white noise).
    white = _first_run((np.abs(s + 0.5) <= SLOPE_TOL) & (t <= white_max_tau))
    out['white_clean'] = bool(white.any())
    if white.any():
        out['white'] = float(np.median(a[white] * np.sqrt(t[white])))
        out['white_from'] = (f'-1/2 slope over tau {t[white].min():.3g}-'
                             f'{t[white].max():.3g} s ({int(white.sum())} points)')
    else:
        out['white'] = float(np.interp(0.0, np.log(t), a))
        out['white_from'] = ('no -1/2 stretch up to tau ' f'{white_max_tau:g} s: the curve at '
                             'tau = 1 s, which holds more than white noise (an upper bound)')

    i = int(np.argmin(a))
    out['instability'] = float(a[i] / 0.664)
    out['instability_tau'] = float(t[i])
    # At the longest tau the curve may still be falling: then the floor is lower still.
    out['instability_reached'] = bool(i < len(t) - 1 and s[-1] > -SLOPE_TOL)

    lo, hi = walk_window
    win = np.ones_like(t, dtype=bool)
    if lo is not None:
        win &= t >= lo
    if hi is not None:
        win &= t <= hi
    # The walk shows at the long taus: the LAST stretch of +1/2.
    walk = _first_run((win & (np.abs(s - 0.5) <= SLOPE_TOL) & (t > t[i]))[::-1])[::-1]
    if walk.any():
        out['walk'] = float(np.median(a[walk] * np.sqrt(3.0 / t[walk])))
        out['walk_from'] = (f'+1/2 slope over tau {t[walk].min():.3g}-'
                            f'{t[walk].max():.3g} s ({int(walk.sum())} points)')
        out['walk_reached'] = True
    else:
        # No walk seen: it can't be more than the whole curve at any tau, so the
        # tightest bound is the smallest sigma(tau) * sqrt(3 / tau): a +1/2 line that
        # touches the curve from below and nowhere rises above it (17 Dec: the largest
        # was taken before, a line through the short-tau hump, 100 times too loose).
        tail = t[win] if win.any() else t
        atail = a[win] if win.any() else a
        k = int(np.argmin(atail * np.sqrt(3.0 / tail)))
        out['walk'] = float(atail[k] * np.sqrt(3.0 / tail[k]))
        out['walk_from'] = (f'no +1/2 stretch: an upper bound, the curve at tau '
                            f'{tail[k]:.3g} s')
        out['walk_reached'] = False
    out['slope_last'] = float(s[-1])
    return out


def tone(x, rate, t=None, segment=4096, floor=0.1):
    """
    Find the strongest line in x's spectrum (Welch, Hann window), above `floor` Hz.

    t: the samples' stamps (s). Give them for a long record: the IMU's own clock wanders,
    so sample numbers drift off real time and a steady tone would average itself away.

    Return {'freq': Hz, 'amplitude': the sine's peak (x's units), 'share': the fraction of
    x's variance it holds, 'prominence': its power over the spectrum's median}. A pure
    noise stream has a prominence of tens; a real tone, thousands or more.
    """
    x = np.asarray(x, dtype=float)
    x = x - x.mean()
    seg = min(segment, len(x))
    k = len(x) // seg
    win = np.hanning(seg)
    spec = np.mean([np.abs(np.fft.rfft(x[j * seg:(j + 1) * seg] * win)) ** 2
                    for j in range(k)], axis=0)
    freqs = np.fft.rfftfreq(seg, 1.0 / rate)
    spec[freqs < floor] = 0.0
    i = int(np.argmax(spec))
    # The line's frequency, refined on the whole record until the step is well under
    # 1 / (the record's length): a long record needs the frequency that exactly, or the
    # sine averages itself away and its amplitude comes out too small.
    tt = np.arange(len(x)) / rate if t is None else np.asarray(t, dtype=float) - t[0]
    centre, half = freqs[i], rate / seg
    while True:
        grid = centre + np.linspace(-half, half, 21)
        mags = [abs(np.mean(x * np.exp(-2j * np.pi * f * tt))) for f in grid]
        j = int(np.argmax(mags))
        centre = grid[j]
        if half / 10.0 < 0.05 / max(tt[-1], 1.0 / rate):
            break
        half /= 5.0
    amp = 2.0 * mags[j]
    var = float(np.var(x))
    median = float(np.median(spec[spec > 0])) if np.any(spec > 0) else 0.0
    return {'freq': float(centre), 'amplitude': amp,
            'share': (amp * amp / 2.0) / var if var > 0 else 0.0,
            'prominence': float(spec[i] / median) if median > 0 else 0.0}


def runs(samples):
    """Lengths of runs of identical consecutive rows (all axes equal)."""
    s = np.asarray(samples)
    same = np.all(s[1:] == s[:-1], axis=1)
    lengths, k = [], 1
    for eq in same:
        if eq:
            k += 1
        else:
            lengths.append(k)
            k = 1
    lengths.append(k)
    return lengths


def quality(t, samples, expect_rate=200.0, gap=0.02):
    """
    Check the recording's health. t: stamps (s); samples: rows of (gx, gy, gz, ax, ay, az).

    Nothing is removed. 'held' means the module repeats each value for several frames
    (the new-value rate is well under the message rate); 'suppressed' lists axes the
    module zeroes when still (mostly exact zeros, or no spread at all).
    """
    t = np.asarray(t, dtype=float)
    s = np.asarray(samples, dtype=float)
    n = len(t)
    span = float(t[-1] - t[0])
    dt = np.diff(t)
    lengths = runs(s)
    hist = {}
    for k in lengths:
        hist[k] = hist.get(k, 0) + 1
    rate = (n - 1) / span if span > 0 else float('nan')
    new_rate = len(lengths) / span if span > 0 else float('nan')
    finite = np.isfinite(s).all(axis=1)
    zeros = {a: float(np.mean(s[:, i] == 0.0)) for i, a in enumerate(AXES)}
    spread = {a: float(np.std(s[finite, i])) for i, a in enumerate(AXES)}
    suppressed = [a for a in AXES if zeros[a] > 0.5 or spread[a] == 0.0]
    return {
        'samples': n,
        'seconds': span,
        'rate': rate,
        'step_median': float(np.median(dt)),
        'step_min': float(dt.min()),
        'step_max': float(dt.max()),
        'non_increasing': int(np.sum(dt <= 0)),
        'gaps': int(np.sum(dt > gap)),
        'missing': max(0, int(round(span * expect_rate)) + 1 - n),
        'not_finite': int(n - finite.sum()),
        'new_values': len(lengths),
        'new_rate': new_rate,
        'runs': dict(sorted(hist.items())),
        'held': bool(new_rate < 0.5 * rate),
        'zeros': zeros,
        'spread': spread,
        'suppressed': suppressed,
        'mean': {a: float(np.mean(s[finite, i])) for i, a in enumerate(AXES)},
    }


def tilt(mean_accel):
    """Roll and pitch (rad) of the measured gravity, and its length (m/s^2)."""
    ax, ay, az = mean_accel
    g = math.sqrt(ax * ax + ay * ay + az * az)
    return math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az)), g


def model(fits, suppressed=(), source='GUESS'):
    """
    Return imu_yahboom.yaml's measured keys from each axis's fit.

    Each is the worst (largest) axis of its sensor, leaving out axes the module
    suppresses, and leaving out a white noise with no clean -1/2 stretch while another
    axis has one. A walk that was not reached is an upper bound, marked so. Keys an Allan
    curve can't give (bias_start, gm) are left out: the caller keeps the file's own.
    """
    out = {'source': source}
    notes = {}
    for sensor, axes in (('gyro', AXES[:3]), ('accel', AXES[3:])):
        used = [a for a in axes if a in fits and a not in suppressed]
        if not used:
            notes[sensor] = 'every axis suppressed or missing: not measured'
            continue
        clean = [a for a in used if fits[a].get('white_clean', True)] or used
        out[f'{sensor}_white'] = max(fits[a]['white'] for a in clean)
        out[f'{sensor}_bias_walk'] = max(fits[a]['walk'] for a in used)
        bound = [a for a in used if not fits[a]['walk_reached']]
        unclean = [a for a in used if a not in clean]
        notes[sensor] = (f'axes {", ".join(used)}'
                         + (f'; white without {", ".join(unclean)} (no clean stretch)'
                            if unclean else '')
                         + (f'; walk an upper bound on {", ".join(bound)}' if bound else ''))
    out['notes'] = notes
    return out
