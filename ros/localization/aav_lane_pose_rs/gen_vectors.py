#!/usr/bin/env python3
"""
Write lane-fix's agreement vectors from aav_lane_pose's lane_fix.py.

seen_from on lines both, one or none; across_covariance; the lane map's roads_at on five
maps (a straight road, a bend, a crossing, a one-way street, a short road); and runs of
LanePose.update on those maps under four settings: pictures near the truth (most pass),
others off it (each gate refuses some), every fix and reason, and the counts' summary.
The Rust (crates/lane-fix, tests/vectors.rs) must give the same answers: the reasons and
roads the same, the numbers within 1e-9.

Writes ros/localization/aav_lane_pose_rs/crates/lane-fix/tests/vectors.json:

  python3 ros/localization/aav_lane_pose_rs/gen_vectors.py
"""

from dataclasses import asdict
import json
import math
from pathlib import Path
import random
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / 'aav_lane_pose'),
                str(HERE.parents[1] / 'bringup' / 'aav_description')]

from aav_description.lane_map import LaneMap, Road  # noqa: E402
from aav_lane_pose.lane_fix import (across_covariance, LanePose, Line, Seen,  # noqa: E402
                                    seen_from, Settings)

OUT = HERE / 'crates' / 'lane-fix' / 'tests' / 'vectors.json'


def arc(name, radius, start, end, width, lanes=0, oneway=False):
    points = tuple((radius * math.cos(math.radians(d)), radius * math.sin(math.radians(d)))
                   for d in range(start, end + 1, 3))
    return Road(name, points, width, lanes, oneway)


MAPS = {
    'road': [Road('road', ((-20.0, 0.0), (100.0, 0.0)), 4.5, lanes=1)],
    'arc': [arc('arc', 40.0, 0, 90, 7.0)],
    'crossing': [Road('road', ((-20.0, 0.0), (100.0, 0.0)), 8.0, lanes=2),
                 Road('cross', ((40.0, -30.0), (40.0, 0.0), (40.0, 30.0)), 7.0)],
    'oneway': [Road('oneway', ((0.0, 0.0), (30.0, 10.0), (80.0, 10.0), (120.0, 40.0)), 9.0,
                    lanes=2, oneway=True)],
    'short': [Road('short', ((0.0, 0.0), (14.0, 0.0)), 4.5, lanes=1),
              Road('', ((0.0, 50.0), (60.0, 50.0)), 6.0)],
}

SETTINGS = [Settings(),
            Settings(step=2.5, ahead=8.0, behind=0.0, max_innovation=0.5, jump_window=0.5),
            Settings(min_confidence=0.2, max_heading=0.5, max_heading_gap=0.2,
                     max_bend_gap=0.02, width_tolerance=1.5, max_jump=1.0),
            Settings(sigma_both=0.1, sigma_one=0.4, sigma_along=20.0, sigma_yaw=0.1,
                     step=3.0, ahead=6.0, behind=2.0)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def road_dict(r):
    return {'name': r.name, 'points': [list(p) for p in r.points], 'width': r.width,
            'lanes': r.lanes, 'oneway': r.oneway, 'edge_inset': r.edge_inset}


def seen_dict(s):
    return None if s is None else asdict(s)


def lines(rng):
    def one():
        return Line(rng.uniform(-0.02, 0.02), rng.uniform(-0.5, 0.5), rng.uniform(-3.0, 3.0))
    out = []
    for _ in range(1500):
        left = one() if rng.random() < 0.75 else None
        right = one() if rng.random() < 0.75 else None
        width, lc, rc = rng.uniform(2.0, 5.0), rng.random(), rng.random()
        out.append({'left': None if left is None else asdict(left),
                    'right': None if right is None else asdict(right),
                    'width': width, 'lc': lc, 'rc': rc,
                    'seen': seen_dict(seen_from(left, right, width, lc, rc))})
    return out


def covariances(rng):
    out = []
    for _ in range(300):
        args = [rng.uniform(-4.0, 4.0), rng.uniform(0.01, 1.0), rng.uniform(1.0, 80.0),
                rng.uniform(0.0, 0.3)]
        out.append({'args': args, 'cov': list(across_covariance(*args))})
    return out


def somewhere(rng, roads):
    """Return a pose on (or just off) a road, along it or against it."""
    road = rng.choice(roads)
    i = rng.randrange(len(road.points) - 1)
    (ax, ay), (bx, by) = road.points[i], road.points[i + 1]
    t = rng.random()
    h = math.atan2(by - ay, bx - ax)
    side = rng.uniform(-road.width / 2.0 - 1.5, road.width / 2.0 + 1.5)
    x = ax + t * (bx - ax) - side * math.sin(h)
    y = ay + t * (by - ay) + side * math.cos(h)
    if rng.random() < 0.5:
        h += math.pi
    return x, y, wrap(h + rng.gauss(0.0, 0.03 if rng.random() < 0.8 else 0.5))


def roads_at(rng):
    out = []
    for name, roads in MAPS.items():
        lanes = LaneMap(roads)
        for _ in range(200):
            x, y, _ = somewhere(rng, roads)
            if rng.random() < 0.1:
                x, y = rng.uniform(-50, 150), rng.uniform(-50, 80)
            out.append({'map': name, 'x': x, 'y': y,
                        'roads': [r.name for r in lanes.roads_at(x, y)]})
    return out


def picture(rng, lanes, gate, pose):
    """Return what the camera says: near the truth most of the time, wrong some of it."""
    if rng.random() < 0.05:
        return None
    x, y, yaw = pose
    width = 3.5
    lane = lanes.lane_at(x, y, yaw)
    if lane is None:
        offset, psi, bend = rng.uniform(-2, 2), rng.uniform(-0.4, 0.4), 0.0
    else:
        nx, ny = -math.sin(lane.heading), math.cos(lane.heading)
        offset = (x - lane.x) * nx + (y - lane.y) * ny
        psi = wrap(yaw - lane.heading)
        bend = gate._bend(lane) or 0.0
        width = lane.left_soft + lane.right_soft
    near = rng.random() < 0.7
    noise = 0.02 if near else 0.6
    two = rng.random() < 0.7
    if near and rng.random() < 0.15:     # the other lane's lines: the innovation gate
        offset += rng.choice([-1.0, 1.0]) * rng.uniform(1.6, 3.5)
    elif near and rng.random() < 0.15:   # a kerb or a crack taken for a line: the width gate
        width += rng.choice([-1.0, 1.0]) * rng.uniform(0.7, 2.0)
    return Seen(offset=offset + rng.gauss(0.0, noise),
                heading=psi + rng.gauss(0.0, noise / 20.0 if near else 0.15),
                width=width + rng.gauss(0.0, noise),
                lines=2 if two else 1,
                confidence=rng.uniform(0.6, 1.0) if near else rng.random(),
                curvature=bend + rng.gauss(0.0, 0.0005 if near else 0.01))


def runs(rng):
    out = []
    for name, roads in MAPS.items():
        for si, settings in enumerate(SETTINGS):
            lanes = LaneMap(roads)
            gate = LanePose(lanes, settings)
            t = rng.uniform(0.0, 100.0)
            steps = []
            for _ in range(250):
                t += rng.choice([0.05, 0.1, 0.3, 2.0, 2.0, -0.5])
                pose = somewhere(rng, roads)
                seen = picture(rng, lanes, gate, pose)
                fix, why = gate.update(t, pose, seen)
                steps.append({'t': t, 'pose': list(pose), 'seen': seen_dict(seen), 'why': why,
                              'fix': None if fix is None else {
                                  'x': fix.x, 'y': fix.y, 'yaw': fix.yaw,
                                  'covariance': list(fix.covariance),
                                  'offset': fix.offset, 'road': fix.road}})
            out.append({'map': name, 'settings': si, 'steps': steps,
                        'summary': gate.summary(), 'again': gate.summary()})
    return out


def build():
    """Return the vectors: aav_lane_pose's test reruns it."""
    rng = random.Random(155)
    return {'note': 'Written by gen_vectors.py from aav_lane_pose lane_fix.py; do not edit.',
            'maps': {k: [road_dict(r) for r in v] for k, v in MAPS.items()},
            'settings': [asdict(s) for s in SETTINGS],
            'lines': lines(rng), 'covariances': covariances(rng),
            'roads_at': roads_at(rng), 'runs': runs(rng)}


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(build(), separators=(',', ':')) + '\n')
    print(f'wrote {OUT}')


if __name__ == '__main__':
    main()
