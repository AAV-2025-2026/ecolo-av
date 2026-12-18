#!/usr/bin/env python3
"""
Fit the body on springs from a recorded drive: each spring's frequency and damping.

The body's pitch and roll answer the car's acceleration as spring-dampers
(docs/vehicle-model.md, "The body on springs"; car-model springs.rs):

    pitch:  theta'' + 2 zeta w theta' + w^2 theta = -(h / r^2) a      a = forward accel
    roll:   phi''   + 2 zeta w phi'   + w^2 phi   = +(h / r^2) a_y    a_y = speed x yaw rate
    mast:   delta'' + 2 zeta w delta' + w^2 delta = -theta'' - a / L  (the IMU on a mast)

Given the drive's samples (time, the IMU's roll and pitch rates, the speed, and the yaw
rate or the steering), this finds the steps in the push (a hard stop, a step steer) and
fits each equation by least squares over the samples round those steps: the rate's change
against the rate, the angle (the rate summed, plus one unknown start per step), and the
push. Out come w (the frequency), zeta (the damping), and from h / r^2 the radius of
gyration r, with h the centre of mass's height. The body is fitted on the rates smoothed
over a mast's swing (the push smoothed the same way), then the body and the mast together
on the step responses themselves (the model run through the drive, from rest). Heave needs
the ground's own rise (a kerb of known height): not fitted here.

    pixi run python3 tools/fit_springs.py drive.csv            # print vehicle.yaml's lines
    pixi run python3 tools/fit_springs.py drive.csv --json

The CSV has a header and the columns t (s), gyro_x, gyro_y (rad/s: roll and pitch rate,
base_link's axes), speed (m/s, measured or commanded), and gyro_z (rad/s) or steer (rad,
the commanded steering; then --wheelbase). Make it from a bag with any CSV export of
/sensors/imu/data and /vehicle/odom (or the commanded speed and steering) on one clock.

No ROS: lists in, numbers out (`fit`), and the file reader. Tested on synthetic drives in
tools/tests/test_fit_springs.py.
"""
import argparse
import csv
from dataclasses import asdict, dataclass
import importlib
import json
import math
import sys
from typing import List, Optional, Sequence

import step_response

WINDOW_BEFORE = 0.3        # s of samples before each step in the push
WINDOW_AFTER = 3.0         # s after it: a 1-2 Hz body settles in that
LEAST_PUSH = 0.5           # m/s^2: a smaller jump in the push is not a step
MAST_SMOOTH = 0.12         # s: the body's rates averaged over this, a mast's swing or so


@dataclass(frozen=True)
class Spring:
    """One fitted spring: what vehicle.yaml's body_springs: takes, and how well it fits."""

    frequency: float           # Hz
    damping: float             # zeta
    gain: float                # h / r^2 (1/m) for the body; 1 / L for a mast
    steps: int                 # how many steps it was fitted on
    rms: float                 # rad/s^2: what the fit leaves unexplained
    why: str = ''              # why it is missing or doubtful, in words

    def gyration(self, cg_height: float) -> Optional[float]:
        """Return r (m) from h / r^2, or None when the gain says nothing."""
        if self.gain <= 0.0 or cg_height <= 0.0:
            return None
        return math.sqrt(cg_height / self.gain)


@dataclass(frozen=True)
class Fit:
    """The whole drive's answer."""

    pitch: Optional[Spring]
    roll: Optional[Spring]
    mast_pitch: Optional[Spring]
    mast_roll: Optional[Spring]


def smooth(values: Sequence[float], n: int) -> List[float]:
    """Return a centred running mean over n samples (n <= 1: the values as they are)."""
    if n <= 1:
        return list(values)
    half = n // 2
    sums = [0.0]
    for v in values:
        sums.append(sums[-1] + v)
    out = []
    for i in range(len(values)):
        lo, hi = max(0, i - half), min(len(values), i + half + 1)
        out.append((sums[hi] - sums[lo]) / (hi - lo))
    return out


def derivative(t: Sequence[float], values: Sequence[float]) -> List[float]:
    """Return d(values)/dt by central differences (one-sided at the ends)."""
    n = len(values)
    if n < 2:
        return [0.0] * n
    out = []
    for i in range(n):
        lo, hi = max(0, i - 1), min(n - 1, i + 1)
        out.append((values[hi] - values[lo]) / (t[hi] - t[lo]))
    return out


def solve(a: List[List[float]], b: List[float]) -> Optional[List[float]]:
    """Return x with a x = b (Gaussian elimination, partial pivoting); None if singular."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-12:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        for r in range(n):
            if r != col:
                k = m[r][col] / m[col][col]
                m[r] = [x - k * y for x, y in zip(m[r], m[col])]
    return [m[i][n] / m[i][i] for i in range(n)]


def least_squares(rows: List[List[float]], y: List[float]) -> Optional[List[float]]:
    """Return the x that best fits rows x = y (the normal equations)."""
    if not rows:
        return None
    k = len(rows[0])
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(k)] for i in range(k)]
    aty = [sum(r[i] * v for r, v in zip(rows, y)) for i in range(k)]
    return solve(ata, aty)


def windows(t: Sequence[float], push: Sequence[float]) -> List[range]:
    """Return the sample ranges round each step in the push (step_response.steps)."""
    found = step_response.steps(list(push), LEAST_PUSH)
    out: List[range] = []
    for step in found:
        at = t[step.first]
        lo = next((i for i, x in enumerate(t) if x >= at - WINDOW_BEFORE), 0)
        hi = next((i for i, x in enumerate(t) if x > at + WINDOW_AFTER), len(t))
        if out and lo < out[-1].stop:
            lo = out[-1].stop
        if hi - lo > 10:
            out.append(range(lo, hi))
    return out


def fit_spring(t: Sequence[float], rate: Sequence[float], push: Sequence[float],
               extra: Optional[Sequence[float]] = None,
               spans: Optional[List[range]] = None) -> Optional[Spring]:
    """
    Fit x'' = c1 x' + c2 x + c3 push (+ c4 extra) round the push's steps.

    rate is x' (rad/s). x is the rate summed within each step's window, plus one unknown
    start a window. Returns the spring with frequency sqrt(-c2) / 2 pi, damping
    -c1 / (2 w), gain c3 (its sign as the equation's), or None with no steps.
    """
    spans = spans if spans is not None else windows(t, push)
    if not spans:
        return None
    accel = derivative(t, rate)
    rows, y = [], []
    for w, span in enumerate(spans):
        angle = 0.0
        for i in span:
            if i > span.start:
                angle += 0.5 * (rate[i] + rate[i - 1]) * (t[i] - t[i - 1])
            start = [0.0] * len(spans)
            start[w] = 1.0
            row = [rate[i], angle, push[i]] + ([extra[i]] if extra is not None else [])
            rows.append(row + start)
            y.append(accel[i])
    x = least_squares(rows, y)
    if x is None:
        return Spring(0.0, 0.0, 0.0, len(spans), 0.0, 'the samples hold no swing to fit')
    c1, c2, c3 = x[0], x[1], x[2]
    rms = math.sqrt(sum((sum(a * b for a, b in zip(r, x)) - v) ** 2
                        for r, v in zip(rows, y)) / len(y))
    if c2 >= 0.0:
        return Spring(0.0, 0.0, c3, len(spans), rms, 'no spring: the angle does not pull back')
    w = math.sqrt(-c2)
    return Spring(w / (2.0 * math.pi), -c1 / (2.0 * w), c3, len(spans), rms)


def fit(t: Sequence[float], gyro_x: Sequence[float], gyro_y: Sequence[float],
        speed: Sequence[float], yaw_rate: Sequence[float],
        mast_smooth: float = MAST_SMOOTH) -> Fit:
    """
    Fit pitch, roll and the mast from one drive that starts parked.

    t (s, evenly spaced), gyro_x and gyro_y (roll and pitch rate, rad/s), speed (m/s),
    yaw_rate (rad/s), on one clock. Two passes an axis: the body by least squares on the
    rates smoothed over a mast's swing (`fit_spring`, the push smoothed the same way), then
    the body and its mast together by least squares on the step responses themselves: the
    model run through the whole drive, its rate against the IMU's round each step
    (`refine`). Pitch's gain is h / r^2 (the push's sign taken out), roll's the same.
    """
    dt = (t[-1] - t[0]) / max(1, len(t) - 1) if len(t) > 1 else 0.0
    n = max(1, round(mast_smooth / dt)) if dt > 0 else 1
    accel = derivative(t, speed)
    lateral = [v * r for v, r in zip(speed, yaw_rate)]
    out = []
    # pitch: f = -(h / r^2) a; roll: f = +(h / r^2) a_y. The mast: -body'' + sign push / L.
    for rate, push, sign in ((gyro_y, accel, -1.0), (gyro_x, lateral, 1.0)):
        spans = windows(t, push)
        first = fit_spring(t, smooth(rate, n), smooth(push, n), spans=spans)
        if first is None or not first.frequency:
            out.append((first, None))
            continue
        first = Spring(first.frequency, first.damping, sign * first.gain, first.steps,
                       first.rms, first.why)
        out.append(refine(t, rate, push, sign, spans, first) if dt > 0 else (first, None))
    (pitch, mast_pitch), (roll, mast_roll) = out
    return Fit(pitch, roll, mast_pitch, mast_roll)


def expm(m: List[List[float]]) -> List[List[float]]:
    """Return e^m for a small square matrix (Taylor series after scaling, then squaring)."""
    size = len(m)
    norm = max(sum(abs(x) for x in row) for row in m)
    halvings = max(0, math.ceil(math.log2(norm)) + 1) if norm > 0 else 0
    a = [[x / 2 ** halvings for x in row] for row in m]

    def mul(p, q):
        return [[sum(p[i][k] * q[k][j] for k in range(size)) for j in range(size)]
                for i in range(size)]

    result = [[float(i == j) for j in range(size)] for i in range(size)]
    term = [row[:] for row in result]
    for k in range(1, 16):
        term = [[x / k for x in row] for row in mul(term, a)]
        result = [[x + y for x, y in zip(r, s)] for r, s in zip(result, term)]
    for _ in range(halvings):
        result = mul(result, result)
    return result


def held(frequency: float, damping: float, h: float):
    """
    Return the spring stepped exactly over h with its force held: (phi, gamma).

    x'' + 2 zeta w x' + w^2 x = f; the next (x, x') = phi (x, x') + gamma f.
    """
    w = 2.0 * math.pi * frequency
    e = expm([[0.0, h, 0.0], [-w * w * h, -2.0 * damping * w * h, h], [0.0, 0.0, 0.0]])
    return (e[0][0], e[0][1], e[1][0], e[1][1]), (e[0][2], e[1][2])


def response(t, push, sign, p) -> List[float]:
    """Return the IMU's rate the model gives: the body's rate and its mast's, from rest."""
    fb, zb, gain, fm, zm, inv_l = p
    h = (t[-1] - t[0]) / max(1, len(t) - 1)
    (b00, b01, b10, b11), (bg0, bg1) = held(fb, zb, h)
    wb = 2.0 * math.pi * fb
    mast = fm > 0.0
    if mast:
        (m00, m01, m10, m11), (mg0, mg1) = held(fm, zm, h)
    x = v = mx = mv = 0.0
    out = []
    for u in push:
        f = sign * gain * u
        body_accel = f - 2.0 * zb * wb * v - wb * wb * x
        if mast:
            g = -body_accel + sign * inv_l * u
            mx, mv = m00 * mx + m01 * mv + mg0 * g, m10 * mx + m11 * mv + mg1 * g
        x, v = b00 * x + b01 * v + bg0 * f, b10 * x + b11 * v + bg1 * f
        out.append(v + mv)
    return out


def refine(t, rate, push, sign, spans, first: Spring):
    """
    Fit the body and its mast by least squares on the step responses.

    Nelder-Mead over (body Hz, zeta, h / r^2, mast Hz, zeta, 1 / L), from the body alone
    refined and the best mast on a grid. Returns (body, mast); the mast's frequency is 0,
    with why, when it explains little (no mast).
    """
    seen = sorted({i for span in spans for i in span})

    def cost(p):
        if p[0] <= 0.05 or not 0.0 < p[1] < 3.0 or p[2] <= 0.0 or p[3] < 0.0 \
                or not 0.0 <= p[4] < 3.0 or p[5] < 0.0:
            return float('inf')
        model = response(t, push, sign, p)
        return sum((rate[i] - model[i]) ** 2 for i in seen)

    body = nelder_mead(lambda q: cost(q + [0.0, 0.0, 0.0]),
                       [first.frequency, first.damping, first.gain])
    alone = cost(body + [0.0, 0.0, 0.0])
    body_rms = math.sqrt(alone / max(1, len(seen)))
    grid = [body + [fm, 0.1, inv_l] for fm in range(3, 21) for inv_l in (0.5, 1.0, 2.0, 4.0)]
    best = nelder_mead(cost, min(grid, key=cost))
    rms = math.sqrt(cost(best) / max(1, len(seen)))
    nyquist = 0.5 * (len(t) - 1) / (t[-1] - t[0])
    if cost(best) > 0.8 * alone or best[3] > 0.5 * nyquist:
        return Spring(body[0], body[1], body[2], len(spans), body_rms), \
            Spring(0.0, 0.0, 0.0, len(spans), body_rms, 'no mast seen: the body alone fits')
    return Spring(best[0], best[1], best[2], len(spans), rms), \
        Spring(best[3], best[4], best[5], len(spans), rms)


def nelder_mead(cost, start: List[float], steps: int = 600, tolerance: float = 1e-10):
    """Return the point near start where cost is least (Nelder and Mead's simplex)."""
    n = len(start)
    simplex = [list(start)]
    for k in range(n):
        p = list(start)
        p[k] = p[k] * 1.1 if p[k] else 0.05
        simplex.append(p)
    scores = [cost(p) for p in simplex]
    for _ in range(steps):
        order = sorted(range(n + 1), key=lambda i: scores[i])
        simplex = [simplex[i] for i in order]
        scores = [scores[i] for i in order]
        if abs(scores[-1] - scores[0]) <= tolerance * (abs(scores[0]) + tolerance):
            break
        centre = [sum(p[k] for p in simplex[:-1]) / n for k in range(n)]
        worst = simplex[-1]

        def toward(share):
            return [c + share * (w - c) for c, w in zip(centre, worst)]

        reflected = toward(-1.0)
        r = cost(reflected)
        if r < scores[0]:
            expanded = toward(-2.0)
            e = cost(expanded)
            simplex[-1], scores[-1] = (expanded, e) if e < r else (reflected, r)
        elif r < scores[-2]:
            simplex[-1], scores[-1] = reflected, r
        else:
            inside = toward(0.5)
            c = cost(inside)
            if c < scores[-1]:
                simplex[-1], scores[-1] = inside, c
            else:
                best = simplex[0]
                simplex = [best] + [[b + 0.5 * (x - b) for b, x in zip(best, p)]
                                    for p in simplex[1:]]
                scores = [scores[0]] + [cost(p) for p in simplex[1:]]
    return simplex[min(range(n + 1), key=lambda i: scores[i])]


def read_csv(path: str, wheelbase: float):
    """Return (t, gyro_x, gyro_y, speed, yaw_rate) from the drive's CSV."""
    with open(path, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'{path}: no samples')
    cols = rows[0].keys()
    need = {'t', 'gyro_x', 'gyro_y', 'speed'}
    if not need <= set(cols) or not ({'gyro_z', 'steer'} & set(cols)):
        raise ValueError(f'{path}: needs columns t, gyro_x, gyro_y, speed, and gyro_z or steer')

    def col(name):
        return [float(r[name]) for r in rows]

    speed = col('speed')
    if 'gyro_z' in cols:
        yaw_rate = col('gyro_z')
    else:
        yaw_rate = [v * math.tan(s) / wheelbase for v, s in zip(speed, col('steer'))]
    return col('t'), col('gyro_x'), col('gyro_y'), speed, yaw_rate


def yaml_lines(found: Fit, cg_height: float) -> List[str]:
    """Return vehicle.yaml's body_springs: lines for what was fitted."""
    out = ['body_springs:']
    for name, spring in (('pitch', found.pitch), ('roll', found.roll)):
        if spring is None or not spring.frequency:
            why = spring.why if spring else 'no step in its push'
            out.append(f'  # {name}: not fitted ({why})')
            continue
        r = spring.gyration(cg_height)
        out += [f'  {name}:',
                f'    frequency: {spring.frequency:.2f}   # Hz, fitted on {spring.steps} steps',
                f'    damping: {spring.damping:.2f}',
                f'    gyration: {r:.2f}' if r else '    # gyration: not fitted (no push seen)']
    masts = [s for s in (found.mast_pitch, found.mast_roll) if s and s.frequency]
    if masts:
        best = max(masts, key=lambda s: s.steps)
        length = 1.0 / best.gain if best.gain > 0 else None
        out += ['  mounts:', '    imu_link:',
                f'      frequency: {best.frequency:.2f}',
                f'      damping: {best.damping:.2f}',
                f'      length: {length:.2f}' if length else '      # length: not fitted']
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('csv', help='the drive: t, gyro_x, gyro_y, speed, gyro_z or steer')
    parser.add_argument('--cg-height', type=float, default=None,
                        help="m: the centre of mass's height (vehicle.yaml's by default)")
    parser.add_argument('--wheelbase', type=float, default=None,
                        help="m, with steer (vehicle.yaml's by default)")
    parser.add_argument('--json', action='store_true', help='the fit as JSON')
    args = parser.parse_args(argv)
    cg_height, wheelbase = args.cg_height, args.wheelbase
    if cg_height is None or wheelbase is None:
        importlib.import_module('_source_tree')   # aav_description from the source tree
        from aav_description import vehicle
        v = vehicle.load()['vehicle']
        cg_height = cg_height if cg_height is not None else v['centre_of_mass']['height']
        wheelbase = wheelbase if wheelbase is not None else v['wheelbase']
    try:
        found = fit(*read_csv(args.csv, wheelbase))
    except ValueError as e:
        print(f'fit_springs: {e}', file=sys.stderr)
        return 2
    if args.json:
        print(json.dumps({k: (asdict(s) if s else None) for k, s in
                          (('pitch', found.pitch), ('roll', found.roll),
                           ('mast_pitch', found.mast_pitch), ('mast_roll', found.mast_roll))},
                         indent=2))
    else:
        print('\n'.join(yaml_lines(found, cg_height)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
