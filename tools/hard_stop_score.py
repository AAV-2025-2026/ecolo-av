"""
The hard stop's scores, with no ROS.

How well the level body follows the body's real sway, and how many cubes the voxel map
puts on the empty road ahead (the false ground ring).

`tools/hard_stop.py` records; this scores what it recorded. Angles in radians in,
degrees out (people read degrees).
"""

from __future__ import annotations

import math
from typing import Iterable, Optional, Sequence

PHASES = ('steady', 'stop', 'after')
WINDOW = (-1.0, 4.0)        # s about the e-stop: the sway's swing and its settling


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
          half_width: float = 4.0) -> int:
    """Count the cubes on the road ahead: x in (near, far) m, |y| under half_width m."""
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


def verdict(sway: dict, ring: dict, peak_limit_pct: float = 10.0) -> Optional[str]:
    """Say what is wrong with the stop, in a line; None when it is good."""
    if not sway:
        return 'the level body said nothing (level_body:=true?)'
    if sway['peak_error_pct'] is not None and abs(sway['peak_error_pct']) > peak_limit_pct:
        return (f"the level body's peak is {sway['peak_error_pct']:+.0f} % off the true "
                f'sway (limit {peak_limit_pct:.0f} %)')
    stop = ring.get('stop', {}).get('ahead_max', 0)
    steady = ring.get('steady', {}).get('ahead_max', 0)
    if stop > steady:
        return f'a ground ring: {stop} cubes ahead while stopping, {steady} steady'
    return None
