"""
The hard stop's scores, with no ROS.

How well the level body follows the body's real sway, and how many cubes the voxel map
puts on the empty road ahead (the false ground ring).

`tools/hard_stop.py` records; this scores what it recorded. Angles in radians in,
degrees out (people read degrees).

One run's peak is mostly Ravensim's gyro noise (19 Dec: ±20-25 % a run), so the verdict
is on the **mean over seeds**: the recorded run (`raw.json`) replayed through the level
body (`level-core`'s `replay` example) N times, each with a fresh draw of the gyro's
pitch-axis noise, and once with no gyro noise (the model's own error). Over several live
runs (`pool`) the verdict is the mean of the runs' means, known to their spread
(`runs_bias`, 22 Dec): a run's replays share the rest of its noise.

    python3 tools/hard_stop_score.py RAW.json [--replays 64] [--first-seed 1]
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
import random
import subprocess
import sys
import tempfile
from typing import Iterable, Optional, Sequence

PHASES = ('steady', 'stop', 'after')
WINDOW = (-1.0, 4.0)        # s about the e-stop: the sway's swing and its settling
# Cubes: the road world's stop sign post alone moved the most ahead by a few (20 Dec:
# 18 to 33, steady or stopping, in 11 runs); a ring would be a band of road.
RING_MARGIN = 10
# m: the ring is looked for in the car's own lane, less its lines. A ring is a band across
# the road; the stop sign's post (y -2) beside it is not, and stood 6 to 12 m ahead once
# the stop moved back off the stop line (22 Dec: 30 to 41 cubes "ahead" with the car still).
LANE_HALF = 1.5
# m/s² from one truth step (20 ms) to the next: a stop smoother than this is the hard
# stop asked for. Ravensim's own stop changes by 0.085 at most, as its brake builds (all
# 19 smooth stops, 20-22 Dec); on a busy computer its brake came in fits (22 Dec: 0.19 to
# 3.4, the sway with them, 8 stops of 14), not the drive to judge.
STUTTER = 0.12
GYRO_PLAIN = 0.02           # rad/s a reading: Ravensim's gyro, `sensor_noise:=plain`
# %: how far one live run's replay mean moves run to run (22 Dec: 13 recorded stops, the
# push from the wheels, on even tarmac). Its 64 replays redraw only the gyro's noise; the
# rest of that run's noise (the accelerometer's, the stop's timing) they all share.
RUN_SPREAD = 3.7
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LEVEL = os.path.join(ROOT, 'ros', 'pose', 'aav_level_body')


def sway_scores(samples: Iterable[Sequence[float]]) -> dict:
    """
    Score the level body's pitch against the body's true sway.

    samples: (t from the e-stop, true sway, level body's pitch), radians; a nan pitch is a
    moment the level body said nothing and is left out. Returns the true peak, the level
    body's peak and the RMS difference, in degrees, over WINDOW; {} with nothing to score.
    """
    kept = [(true, level) for t, true, level in samples
            if WINDOW[0] < t < WINDOW[1] and not math.isnan(level)]
    if not kept:
        return {}
    true_peak = max(abs(true) for true, _ in kept)
    level_peak = max(abs(level) for _, level in kept)
    rms = math.sqrt(sum((true - level) ** 2 for true, level in kept) / len(kept))
    return {
        'samples': len(kept),
        'true_peak_deg': math.degrees(true_peak),
        'level_body_peak_deg': math.degrees(level_peak),
        'peak_error_pct': (100.0 * (level_peak - true_peak) / true_peak) if true_peak else None,
        'rms_error_deg': math.degrees(rms),
    }


def ahead(points: Iterable[Sequence[float]], near: float = 2.0, far: float = 30.0,
          half_width: float = LANE_HALF) -> int:
    """Count the cubes on the lane ahead: x in (near, far) m, |y| under half_width m."""
    return sum(1 for x, y, *_ in points if near < x < far and abs(y) < half_width)


def ring_scores(clouds: Iterable[dict]) -> dict:
    """
    Count the cubes ahead in each phase: steady at speed, stopping, after.

    clouds: {'phase', 'ahead'} each. An empty road ahead should have none in any phase:
    cubes while stopping and none steady is the false ground ring.
    """
    out: dict = {}
    for phase in PHASES:
        counts = [c['ahead'] for c in clouds if c['phase'] == phase]
        if counts:
            out[phase] = {'clouds': len(counts), 'ahead_max': max(counts),
                          'ahead_mean': sum(counts) / len(counts)}
    return out


def verdict(sway: dict, ring: dict, peak_limit_pct: float = 10.0,
            ring_margin: int = RING_MARGIN) -> Optional[str]:
    """
    Say what is wrong with the stop, in a line; None when it is good.

    A ground ring is more than `ring_margin` cubes ahead while stopping than steady.
    """
    if not sway:
        return 'the level body said nothing (level_body:=true?)'
    if sway['peak_error_pct'] is not None and abs(sway['peak_error_pct']) > peak_limit_pct:
        return (f"the level body's peak is {sway['peak_error_pct']:+.0f} % off the true "
                f'sway (limit {peak_limit_pct:.0f} %)')
    stop = ring.get('stop', {}).get('ahead_max', 0)
    steady = ring.get('steady', {}).get('ahead_max', 0)
    if stop > steady + ring_margin:
        return f'a ground ring: {stop} cubes ahead while stopping, {steady} steady'
    return None


def stutter(truth: Iterable[Sequence[float]], t0: float, until: float = 2.0,
            moving: float = 0.3) -> Optional[float]:
    """
    Return how much the stop's deceleration jumped from one truth step to the next, m/s².

    truth: (stamp, speed, ...) rows; looked at from the e-stop to `until` s after it, while
    faster than `moving` m/s. None with too few rows.
    """
    rows = sorted((r[0], r[1]) for r in truth if t0 <= r[0] <= t0 + until and r[1] > moving)
    accels = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(rows, rows[1:]) if b[0] > a[0]]
    steps = [abs(b - a) for a, b in zip(accels, accels[1:])]
    return max(steps) if steps else None


def true_pitch_rates(raw: dict) -> list:
    """
    Return the IMU's true pitch rate at each reading, rad/s.

    Its true pitch's change since the last reading (`imu_true`, Ravensim's own
    orientation, matched by stamp). Ravensim's gyro reads the same turn since the last
    reading, plus its noise. None where a reading has no true pitch at it or before it.
    """
    pitch = {round(t, 6): p for t, p in raw.get('imu_true', [])}
    rates, last = [], None
    for row in raw.get('imu', []):
        here = pitch.get(round(row[0], 6))
        rates.append(None if here is None or last is None or row[0] <= last[0]
                     else (here - last[1]) / (row[0] - last[0]))
        last = None if here is None else (row[0], here)
    return rates


def gyro_noise(raw: dict) -> list:
    """Return the gyro's pitch-axis noise in a recording: its reading less the true rate."""
    return [row[2] - rate for row, rate in zip(raw.get('imu', []), true_pitch_rates(raw))
            if rate is not None]


def with_gyro_noise(raw: dict, seed: Optional[int], sigma: float = GYRO_PLAIN) -> dict:
    """
    Return the recording with its gyro's pitch-axis noise swapped.

    A fresh draw of `sigma` (rad/s) from `seed`, or none at all (`seed` None: the true
    turn rate). Readings with no true rate keep theirs.
    """
    out = copy.deepcopy(raw)
    out['imu'] = [list(row) for row in out.get('imu', [])]
    draw = random.Random(seed)
    for row, rate in zip(out.get('imu', []), true_pitch_rates(raw)):
        if rate is not None:
            row[2] = rate + (draw.gauss(0.0, sigma) if seed is not None else 0.0)
    return out


def replay_samples(csv: str) -> list:
    """Read the replay's CSV: (t from the e-stop, true sway, level body's pitch), rad."""
    rows = [line.split(',') for line in csv.strip().splitlines()[1:]]
    return [(float(r[0]), float(r[1]), float(r[2])) for r in rows if len(r) >= 3]


def seeds_summary(errors: Sequence[float], limit_pct: float = 10.0) -> dict:
    """
    Sum up the peak's error over seeds, %.

    Each, the mean, the spread (one sigma), the mean's own uncertainty
    (spread / sqrt(runs)) and how many runs are within the limit.
    """
    errors = [e for e in errors if e is not None]
    if not errors:
        return {}
    mean = sum(errors) / len(errors)
    spread = (math.sqrt(sum((e - mean) ** 2 for e in errors) / (len(errors) - 1))
              if len(errors) > 1 else 0.0)
    return {'runs': len(errors), 'errors_pct': [round(e, 2) for e in errors],
            'mean_pct': mean, 'spread_pct': spread,
            'mean_uncertainty_pct': spread / math.sqrt(len(errors)),
            'within': sum(1 for e in errors if abs(e) <= limit_pct)}


def seeds_verdict(summary: dict, limit_pct: float = 10.0) -> Optional[str]:
    """Say what is wrong with the mean over seeds, in a line; None when it is good."""
    if not summary:
        return 'nothing replayed (no IMU or no level body in raw.json?)'
    if abs(summary['mean_pct']) > limit_pct:
        return (f"the level body's peak is {summary['mean_pct']:+.0f} % off the true sway "
                f"on the mean of {summary['runs']} seeds (limit {limit_pct:.0f} %)")
    return None


def runs_bias(run_means: Sequence[Optional[float]], limit_pct: float = 10.0,
              floor_pct: float = RUN_SPREAD) -> dict:
    """
    Return the verdict's number: the mean over live runs of each run's replay mean, %.

    A run's replays all share that run's own noise but the gyro's: they are one draw of
    it, not 64 (22 Dec: one run's mean moved ±8 % run to run, where 64 replays alone
    would say ±2.5). So the mean is known to the runs' spread / sqrt(runs), the spread
    never taken under `floor_pct` (two or three runs can't measure their own). `sure`:
    the limit is 2 of those away, so another set of runs would say the same.
    """
    means = [m for m in run_means if m is not None]
    if not means:
        return {}
    n = len(means)
    mean = sum(means) / n
    spread = (math.sqrt(sum((m - mean) ** 2 for m in means) / (n - 1)) if n > 1 else 0.0)
    uncertainty = max(spread, floor_pct) / math.sqrt(n)
    return {'runs': n, 'run_means_pct': [round(m, 2) for m in means], 'mean_pct': mean,
            'run_spread_pct': spread, 'uncertainty_pct': uncertainty,
            'sure': abs(abs(mean) - limit_pct) >= 2.0 * uncertainty}


def bias_verdict(bias: dict, limit_pct: float = 10.0) -> Optional[str]:
    """Say what is wrong with the mean over live runs, in a line; None when it is good."""
    if not bias:
        return 'nothing replayed (no IMU or no level body in raw.json?)'
    if abs(bias['mean_pct']) > limit_pct:
        return (f"the level body's peak is {bias['mean_pct']:+.0f} % "
                f"(±{bias['uncertainty_pct']:.0f}) off the true sway on the mean of "
                f"{bias['runs']} live run{'' if bias['runs'] == 1 else 's'} "
                f'(limit {limit_pct:.0f} %)')
    return None


def pool(runs: Sequence[dict], limit_pct: float = 10.0) -> dict:
    """
    Put every live run's scores together (`hard_stop.py --runs N`).

    The verdict: the mean over runs of each run's replay mean, with its uncertainty from
    the runs' spread (`runs_bias`). Beside it the replays' errors pooled (one replay's
    spread), the model's error and the live peak's, and each run's ring. A run whose stop
    stuttered (`stutter` over STUTTER) is listed and left out of the numbers.
    """
    stuttered = [r for r in runs if (r.get('stutter_mps2') or 0.0) > STUTTER]
    judged = [r for r in runs if r not in stuttered]
    fresh = [e for r in judged for e in r.get('replays', {}).get('fresh_noise', {})
             .get('errors_pct', [])]
    summary = {
        'runs': len(runs),
        'seeds': [r.get('seed') for r in runs],
        'stuttered': [r.get('seed') for r in stuttered],
        'bias_pct': runs_bias([r.get('replays', {}).get('fresh_noise', {}).get('mean_pct')
                               for r in judged], limit_pct),
        'live_pct': seeds_summary([r.get('sway', {}).get('peak_error_pct') for r in judged],
                                  limit_pct),
        'fresh_noise_pct': seeds_summary(fresh, limit_pct),
        'model_pct': seeds_summary([r.get('replays', {}).get('model_pct') for r in judged],
                                   limit_pct),
    }
    problems = [bias_verdict(summary['bias_pct'], limit_pct) if judged else
                f'every stop stuttered (Ravensim behind a busy computer; '
                f'over {STUTTER} m/s² a step)']
    problems += [r.get('ring_verdict') for r in runs]
    summary['verdict'] = '; '.join(dict.fromkeys(p for p in problems if p)) or 'good'
    return summary


def replayer() -> str:
    """Build `level-core`'s replay example (if it needs it) and return its path."""
    subprocess.run(['cargo', 'build', '--release', '--locked', '--quiet', '-p', 'level-core',
                    '--example', 'replay'], cwd=LEVEL, check=True)
    return os.path.join(LEVEL, 'target', 'release', 'examples', 'replay')


def replay(raw: dict, binary: str) -> dict:
    """Play a recording through the level body with no ROS; return its sway scores."""
    with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
        json.dump(raw, f)
    try:
        out = subprocess.run([binary, f.name], check=True, capture_output=True, text=True)
    finally:
        os.unlink(f.name)
    return sway_scores(replay_samples(out.stdout))


def over_seeds(raw: dict, replays: int = 64, first_seed: int = 1,
               limit_pct: float = 10.0) -> dict:
    """
    Replay a recording: as it came, then over fresh seeds, then with no gyro noise.

    `replays` times with fresh gyro noise (the verdict's mean), and once with none (the
    model's own error).
    """
    binary = replayer()
    noisy = [replay(with_gyro_noise(raw, seed), binary)
             for seed in range(first_seed, first_seed + replays)]
    summary = seeds_summary([s.get('peak_error_pct') for s in noisy], limit_pct)
    noise = gyro_noise(raw)
    return {
        'as_recorded_pct': replay(raw, binary).get('peak_error_pct'),
        'seeds': list(range(first_seed, first_seed + replays)),
        'fresh_noise': summary,
        'model_pct': replay(with_gyro_noise(raw, None), binary).get('peak_error_pct'),
        'recorded_gyro_noise': (math.sqrt(sum(n * n for n in noise) / len(noise))
                                if noise else None),
        'verdict': seeds_verdict(summary, limit_pct) or 'good',
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='A recorded hard stop, replayed over seeds')
    parser.add_argument('raw', help="hard_stop.py's raw.json")
    parser.add_argument('--replays', type=int, default=64,
                        help='fresh gyro noise draws (64: the mean known to about 2.5 %%)')
    parser.add_argument('--first-seed', type=int, default=1)
    args = parser.parse_args(argv)
    with open(args.raw) as f:
        result = over_seeds(json.load(f), args.replays, args.first_seed)
    print(json.dumps(result, indent=1))
    print(f"hard stop, {args.replays} seeds: {result['verdict']}")
    return 0 if result['verdict'] == 'good' else 1


if __name__ == '__main__':
    sys.exit(main())
