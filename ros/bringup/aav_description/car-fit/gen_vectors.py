#!/usr/bin/env python3
"""
Write car-fit's shared vectors: the Python tools' answers, for the Rust to match.

    python3 ros/bringup/aav_description/car-fit/gen_vectors.py

Runs tools/allan_core.py (Betsi's, T6.5) and tools/fit_springs.py on streams made from a
small seeded generator (SplitMix64 and Box-Muller: car-fit's src/gauss.rs has the same
lines), so the file holds answers, not samples. tests/vectors.rs makes the same streams in
Rust and checks every number to 1e-9. Run it again after changing either tool.
"""

import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parents[3] / 'tools'
sys.path.insert(0, str(TOOLS))
import allan_core as core  # noqa: E402
import fit_springs as fs  # noqa: E402
import numpy as np  # noqa: E402

MASK = (1 << 64) - 1
RATE = 200.0


class Gauss:
    """SplitMix64 and Box-Muller: car-fit's gauss.rs, line for line."""

    def __init__(self, seed):
        self.state = seed & MASK

    def next_u64(self):
        """Return the next 64 bits."""
        self.state = (self.state + 0x9E3779B97F4A7C15) & MASK
        z = self.state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
        return z ^ (z >> 31)

    def uniform(self):
        """Return a uniform in [0, 1)."""
        return (self.next_u64() >> 11) * (1.0 / 9007199254740992.0)

    def normal(self):
        """Return one standard normal."""
        u1 = 1.0 - self.uniform()
        u2 = self.uniform()
        return math.sqrt(-2.0 * math.log(u1)) * math.cos(2.0 * math.pi * u2)

    def normals(self, n):
        """Return n standard normals."""
        return [self.normal() for _ in range(n)]


def stream(white, walk, seconds, rate=RATE, seed=1):
    """White noise plus a random-walk bias, as test_allan.py's (its own generator)."""
    g = Gauss(seed)
    n = int(seconds * rate)
    dt = 1.0 / rate
    noise = white / math.sqrt(dt) * np.array(g.normals(n))
    bias = np.cumsum(walk * math.sqrt(dt) * np.array(g.normals(n)))
    return noise + bias


def sine(amp, freq, n, phase=0.0, rate=RATE):
    """Return amp sin(2 pi freq t + phase) at rate Hz, n samples."""
    return amp * np.sin(2 * np.pi * freq * (np.arange(n) / rate) + phase)


def curve(x, rate=RATE, period=None):
    """Return adev's answer as lists."""
    tau, ad, err = core.adev(x, rate, period=period)
    return {'taus': tau.tolist(), 'devs': ad.tolist(), 'errs': err.tolist()}


def fitted(c, tau_min=0.0):
    """Return fit's numbers (its words left out)."""
    f = core.fit(np.array(c['taus']), np.array(c['devs']), tau_min=tau_min)
    return {k: v for k, v in f.items() if not k.endswith('_from')}


def allan_cases():
    """Return the Allan maths' cases: the streams' recipes and the Python's answers."""
    cases = []
    recipes = [
        {'name': 'white_walk', 'white': 0.003, 'walk': 0.003, 'seconds': 600, 'seed': 1},
        {'name': 'white_only', 'white': 0.01, 'walk': 0.0, 'seconds': 300, 'seed': 2},
        {'name': 'tone', 'white': 0.0001, 'walk': 0.0, 'seconds': 300, 'seed': 3,
         'tone': [0.002, 10.0, 0.0]},
        {'name': 'tone_phase', 'white': 0.0006, 'walk': 0.0, 'seconds': 300, 'seed': 4,
         'tone': [0.055, 10.0, 0.3], 'period': 0.1, 'tau_min': 0.2},
        {'name': 'held', 'white': 0.003, 'walk': 0.0, 'seconds': 120, 'seed': 5,
         'rate': 50.0, 'repeat': 4, 'tau_min': 0.2},
    ]
    for r in recipes:
        x = stream(r['white'], r['walk'], r['seconds'], rate=r.get('rate', RATE),
                   seed=r['seed'])
        if 'repeat' in r:
            x = np.repeat(x, r['repeat'])
        if 'tone' in r:
            amp, freq, phase = r['tone']
            x = x + sine(amp, freq, len(x), phase)
        c = curve(x, period=r.get('period'))
        case = dict(r, curve=c, fit=fitted(c, r.get('tau_min', 0.0)))
        if 'period' in r:
            plain = curve(x)
            case['plain_fit'] = fitted(plain, r.get('tau_min', 0.0))
        tn = core.tone(x, RATE)
        case['tone_found'] = tn
        cases.append(case)
    return cases


def quality_case():
    """Return a recording with gaps, a repeated stamp, a NaN and held values, answered."""
    n = 2000
    g = Gauss(9)
    t = np.arange(n) / RATE
    t[1500:] += 0.1
    t[1700] = t[1699]
    rows = np.repeat(np.array(g.normals(n // 4 * 6)).reshape(n // 4, 6), 4, axis=0)
    rows[:, 2] = 0.0
    rows[10, 0] = np.nan
    q = core.quality(t, rows)
    q['runs'] = {str(k): v for k, v in q['runs'].items()}
    return {'n': n, 'seed': 9, 'quality': q}


def tone_case():
    """Return a long tone with stamps that wander, answered."""
    n = 60000
    tt = np.arange(n) / RATE
    stamps = tt * (1 + 2e-4 * np.sin(2 * np.pi * tt / 60.0))
    x = 0.05 * np.sin(2 * np.pi * 10.0 * stamps) + 0.01 * np.array(Gauss(11).normals(n))
    return {'n': n, 'seed': 11, 'with_stamps': core.tone(x, RATE, t=stamps),
            'without': core.tone(x, RATE)}


def model_case(cases):
    """Return model()'s answer on the cases' fits as six axes."""
    fits = {a: cases[i % len(cases)]['fit'] for i, a in enumerate(core.AXES)}
    out = core.model(fits, suppressed=['gz'])
    return {'suppressed': ['gz'], 'model': out}


DT = 0.005
H = 0.55
BODY = {'pitch': (1.8, 0.4, 0.6), 'roll': (2.2, 0.3, 0.4)}
MAST = (8.0, 0.08, 0.3)


def drive(seconds=40.0, noise=0.0, mast=True, seed=3):
    """Return test_fit_springs.py's drive, its noise from the shared generator."""
    g = Gauss(seed)
    n = round(seconds / DT)
    t = [i * DT for i in range(n)]

    def speed_at(x):
        for start in (0.0, 12.0):
            if start <= x < start + 1.0:
                return 3.0 * (x - start)
            if start + 1.0 <= x < start + 8.0:
                return 3.0
            if start + 8.0 <= x < start + 9.0:
                return 3.0 - 3.0 * (x - start - 8.0)
        return 2.0 if x >= 25.0 else 0.0 if x < 24.0 else 2.0 * (x - 24.0)

    def yaw_at(x):
        return 0.6 if 28.0 <= x < 32.0 else -0.6 if 34.0 <= x < 37.0 else 0.0

    speed = [speed_at(x) for x in t]
    yaw = [yaw_at(x) for x in t]
    accel = fs.derivative(t, speed)
    state = {k: [0.0, 0.0, 0.0] for k in ('pitch', 'roll', 'mp', 'mr')}
    gx, gy = [], []
    m_w = 2 * math.pi * MAST[0]

    def step(s, w, z, force, h):
        for _ in range(5):
            s[2] = force - 2 * z * w * s[1] - w * w * s[0]
            s[1] += s[2] * h
            s[0] += s[1] * h

    for i in range(n):
        lat = speed[i] * yaw[i]
        for name, push in (('pitch', -accel[i]), ('roll', lat)):
            f, z, r = BODY[name]
            w = 2 * math.pi * f
            step(state[name], w, z, H / (r * r) * push, DT / 5)
        if mast:
            step(state['mp'], m_w, MAST[1], -state['pitch'][2] - accel[i] / MAST[2], DT / 5)
            step(state['mr'], m_w, MAST[1], -state['roll'][2] + lat / MAST[2], DT / 5)
        gy.append(state['pitch'][1] + state['mp'][1] + g.normal() * noise)
        gx.append(state['roll'][1] + state['mr'][1] + g.normal() * noise)
    return t, gx, gy, speed, yaw


def spring_dict(s):
    """Return a Spring's numbers, None as None."""
    if s is None:
        return None
    return {'frequency': s.frequency, 'damping': s.damping, 'gain': s.gain,
            'steps': s.steps, 'rms': s.rms, 'doubtful': bool(s.why)}


def springs_cases():
    """Return fit_springs' answers on two drives."""
    out = []
    for name, kw, smooth in (('no_mast', {'mast': False}, 0.0),
                             ('noisy_mast', {'noise': 0.002}, fs.MAST_SMOOTH)):
        found = fs.fit(*drive(**kw), mast_smooth=smooth)
        out.append({'name': name, 'drive': kw, 'mast_smooth': smooth,
                    'fit': {k: spring_dict(getattr(found, k))
                            for k in ('pitch', 'roll', 'mast_pitch', 'mast_roll')},
                    'yaml': fs.yaml_lines(found, H)})
    return out


def main():
    """Write tests/vectors.json."""
    g = Gauss(0)
    first = [g.next_u64() for _ in range(3)]
    cases = allan_cases()
    vectors = {
        'gauss': {'seed': 0, 'u64': [str(v) for v in first],
                  'normals_seed_5': Gauss(5).normals(5)},
        'allan': cases,
        'quality': quality_case(),
        'tone': tone_case(),
        'model': model_case(cases),
        'springs': springs_cases(),
    }
    path = HERE / 'tests' / 'vectors.json'
    path.write_text(json.dumps(vectors, indent=1, allow_nan=True) + '\n', encoding='utf-8')
    print(f'{path}: written')


if __name__ == '__main__':
    main()
