#!/usr/bin/env python3
"""
Score perception against the simulator's truth (0.7, P7).

What the things list found, how well, what it named, and what it made up.

    pixi run perception                  # drive tools/courses/perception.yaml, cameras on; score
    pixi run perception --runs 3         # three drives, one table each, then all together
    pixi run perception --score DIR      # score a course run's folder again, no drive

The course places things of known kinds (`things:`: parked cars, people, and its
cones) and the car drives past them. The run keeps every /world/things message in the map
frame (`course_run.py`'s `things.jsonl`). Each placed thing is then asked, over the
messages while the car was within RANGE m of it:

| Column | Means |
|---|---|
| found | some thing was within MATCH m of its middle at least once |
| kept | the share of those messages that had it |
| first at | how far the car was when it was first found, at any distance (m); no more than
| | the distance at the start, where the run's messages begin |
| off | the mean distance from its middle to the thing that had it (m) |
| named | the share of those that named it right (`NAMES`: a car is car, truck, bus or |
| | vehicle; a person is person; a cone is any name with cone) |

**Made up**: a thing inside the course's area, MATCH m or more from everything placed, in
FALSE_LEAST messages or more (one id counted once).

| Also counted | Means |
|---|---|
| turned boxes | the messages (and things) where a vehicle-named box within TURN_REACH m of a
| | placed car lies across it: its long side more than 45° from the car's way |
| moving statics | things moving MOVING m/s or more in FALSE_LEAST messages or more: everything the
| | perception course places stands still (a course with walkers counts them too) |
| each placed thing | kept, off, named and turned, one row each: the car seen from behind apart |

**On the car's true pose** (19 Dec): the things are tracked in odom and the run turned them
into the map frame by the localization's map -> odom, so a map -> odom jump (1-2 m late in
the perception course's runs) moved every thing with it and was scored as perception's.
Where a run kept the frames (`course_run.watch_things`, 19 Dec), the things are put on the
car's true pose instead (`on_truth`): the score is perception's alone. Older runs are scored
as they were kept.

Ravensim's cones are plain: the camera's detector (COCO) can't name them. Its person is a
figure since 19 Dec (models/person; a grey post before, named 0 %), so the car's and the
person's "named" say something in the simulator. On the real car the
same table comes from hand-labelled frames (P7's second half, later).

Into the course's own folder: `perception.md`. With --runs, `~/aav-tests/perception/<time>/`
holds the runs and `perception.md` (every run's table, then all of them together).
The maths here has no ROS (`tests/test_perception_score.py`).
"""

import argparse
import bisect
import csv
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import statistics
import sys
import time

import courses
import results
import results_import

RANGE = 20.0        # m: a thing counts while the car is this near it
MATCH = 1.0         # m: a thing this near a placed thing's middle is it (a car: CAR_MATCH)
CAR_MATCH = 1.5     # m: a car's box is 2 m long: its middle wanders more
FALSE_LEAST = 3     # messages: a made-up thing must last this long to count
TURN_REACH = 3.0    # m: a vehicle box this near a placed car's middle may be it, turned
MOVING = 0.5        # m/s: faster, a thing moves (things-core's still_speed)
OUT = Path.home() / 'aav-tests' / 'perception'
NAMED = ('things:=true', 'things_names:=true')   # sim.launch.py: things take the detector's names

NAMES = {
    'car': ('car', 'truck', 'bus', 'vehicle'),
    'person': ('person', 'pedestrian'),
    'cone': ('cone',),
}


def named_right(kind, name):
    """Return True when the things list's `name` is right for a placed `kind`."""
    name = (name or '').lower()
    if kind == 'cone':
        return 'cone' in name
    return name in NAMES.get(kind, ())


@dataclass
class Placed:
    """One placed thing and what the things list did with it."""

    kind: str
    middle: tuple
    heading: float = None   # rad, map: the way it faces (a car's length lies along it)
    in_view: int = 0
    kept: int = 0
    named: int = 0
    first_at: float = None
    off: list = field(default_factory=list)
    turned: int = 0         # messages with a vehicle box across it (`oddities`)
    turned_ids: set = field(default_factory=set)

    @property
    def found(self):
        return self.kept > 0


def placed_things(course):
    """Return a Placed for each of the course's things and cones."""
    return ([Placed(t.kind, t.middle(), t.pose.yaw if t.kind == 'car' else None)
             for t in course.things] +
            [Placed('cone', c) for c in course.cones])


def pose_at(truth, t):
    """Return the car's (x, y, yaw) nearest time `t`; `truth` sorted rows of (s, x, y, yaw)."""
    if not truth:
        return None
    i = bisect.bisect_left(truth, (t,))
    near = min((j for j in (i - 1, i) if 0 <= j < len(truth)),
               key=lambda j: abs(truth[j][0] - t))
    return truth[near][1:4]


def car_at(truth, t):
    """Return the car's (x, y) nearest time `t`; `truth` sorted rows of (s, x, y, yaw)."""
    pose = pose_at(truth, t)
    return None if pose is None else pose[:2]


def compose(a, b):
    """Return the 2D pose a * b; each (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    """Return the 2D pose a's inverse."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def on_truth(messages, truth):
    """
    Return `messages` with each thing put on the car's true pose instead of map -> odom.

    A message that kept its frames ({'map_odom', 'odom_base'}, 19 Dec): odom is placed so
    the car (odom -> base_link) sits on its truth at the message's time, and each thing,
    its speed and its box's axes move with it. A message without frames stays as it is.
    """
    out = []
    for t, things, *rest in messages:
        frames = rest[0] if rest else None
        car = pose_at(truth, t)
        if not frames or car is None:
            out.append([t, things, *rest])
            continue
        true_odom = compose(car, inverse(frames['odom_base']))
        move = compose(true_odom, inverse(frames['map_odom']))
        c, s = math.cos(move[2]), math.sin(move[2])
        moved = []
        for thing in things:
            x, y, *_ = compose(move, (thing[2], thing[3], 0.0))
            row = list(thing[:2]) + [x, y] + list(thing[4:6])
            if len(thing) >= 8:
                row += [c * thing[6] - s * thing[7], s * thing[6] + c * thing[7], *thing[8:]]
            moved.append(row)
        out.append([t, moved, {**frames, 'map_odom': list(true_odom)}])
    return out


def score(placed, messages, truth, area):
    """
    Score `placed` (Placed each, filled in) against `messages`; return the made-up ids.

    `messages`: [[t, [[id, kind, x, y, length, width], ...]], ...] in the map frame;
    `truth`: the car's (s, x, y, yaw) rows, sorted; `area`: the course's ring (map frame).
    """
    made_up = {}
    for t, things, *_ in messages:
        car = car_at(truth, t)
        if car is None:
            continue
        for p in placed:
            here = math.hypot(p.middle[0] - car[0], p.middle[1] - car[1])
            reach = CAR_MATCH if p.kind == 'car' else MATCH
            best = min(((math.hypot(x - p.middle[0], y - p.middle[1]), kind)
                        for _, kind, x, y, *_ in things), default=None)
            had = best is not None and best[0] <= reach
            # First at: however far, so it says how far perception reaches (within
            # RANGE only, it was never more than RANGE).
            if had and p.first_at is None:
                p.first_at = here
            if here > RANGE:
                continue
            p.in_view += 1
            if not had:
                continue
            p.kept += 1
            p.off.append(best[0])
            p.named += named_right(p.kind, best[1])
        for thing_id, _, x, y, *_ in things:
            if not courses.inside((x, y), area):
                continue
            if all(math.hypot(x - p.middle[0], y - p.middle[1]) >=
                   (CAR_MATCH if p.kind == 'car' else MATCH) for p in placed):
                made_up[thing_id] = made_up.get(thing_id, 0) + 1
    return sorted(i for i, n in made_up.items() if n >= FALSE_LEAST)


def across(a, b):
    """Return True when two ways (rad) differ by more than 45°, either end of each alike."""
    d = (a - b) % math.pi
    return math.pi / 4 < d < 3 * math.pi / 4


def oddities(placed, messages):
    """
    Count turned boxes into `placed`'s cars; return the moving statics' ids.

    A box lies along odom's axes: its long side's way in the map frame is map -> odom's yaw
    (the message's frames), or that plus 90° when it is wider than long. A message without
    frames counts no turned box. Moving: MOVING m/s or more (vx, vy kept since 19 Dec).
    """
    moving = {}
    for t, things, *rest in messages:
        axis = rest[0]['map_odom'][2] if rest and rest[0] else None
        for thing in things:
            thing_id, kind, x, y, length, width, *speed = thing
            if len(speed) >= 2 and math.hypot(speed[0], speed[1]) >= MOVING:
                moving[thing_id] = moving.get(thing_id, 0) + 1
            if axis is None or not named_right('car', kind):
                continue
            if max(length, width) < 1.5 * min(length, width):
                continue        # near square: no way to tell
            way = axis + (0.0 if length >= width else math.pi / 2)
            for p in placed:
                if (p.heading is not None and
                        math.hypot(x - p.middle[0], y - p.middle[1]) <= TURN_REACH and
                        across(way, p.heading)):
                    p.turned += 1
                    p.turned_ids.add(thing_id)
    return sorted(i for i, n in moving.items() if n >= FALSE_LEAST)


def rows(placed):
    """Return one row a kind: (kind, placed, found, kept %, first at m, off m, named %)."""
    out = []
    for kind in dict.fromkeys(p.kind for p in placed):
        mine = [p for p in placed if p.kind == kind]
        seen = sum(p.in_view for p in mine)
        kept = sum(p.kept for p in mine)
        firsts = [p.first_at for p in mine if p.first_at is not None]
        offs = [o for p in mine for o in p.off]
        out.append((kind, len(mine), sum(p.found for p in mine),
                    100.0 * kept / seen if seen else None,
                    statistics.median(firsts) if firsts else None,
                    statistics.mean(offs) if offs else None,
                    100.0 * sum(p.named for p in mine) / kept if kept else None))
    return out


def each(placed):
    """Return one Markdown row a placed thing: where, kept, off, named, turned."""
    def num(v, digits=0):
        return '-' if v is None else f'{v:.{digits}f}'

    lines = ['| Thing | At (x, y) | Kept % | Off (m) | Named % | Turned |',
             '|---|---|---:|---:|---:|---:|']
    for n, p in enumerate(placed, 1):
        kept = 100.0 * p.kept / p.in_view if p.in_view else None
        named = 100.0 * p.named / p.kept if p.kept else None
        off = statistics.mean(p.off) if p.off else None
        turned = f'{p.turned} ({len(p.turned_ids)})' if p.heading is not None else '-'
        lines.append(f'| {n} {p.kind} | {p.middle[0]:.1f}, {p.middle[1]:.1f} | {num(kept)} | '
                     f'{num(off, 2)} | {num(named)} | {turned} |')
    return '\n'.join(lines)


def table(placed, made_up, moving=None, as_kept=None):
    """
    Return the score as Markdown.

    `moving`: the moving statics' ids (`oddities`); `as_kept`: the made-up count in the
    map frame, where the things were put on the car's true pose (`on_truth`).
    """
    def num(v, digits=0):
        return '-' if v is None else f'{v:.{digits}f}'

    lines = ['| Kind | Placed | Found | Kept % | First at (m) | Off (m) | Named % |',
             '|---|---:|---:|---:|---:|---:|---:|']
    for kind, n, found, kept, first, off, named in rows(placed):
        lines.append(f'| {kind} | {n} | {found} | {num(kept)} | {num(first, 1)} | '
                     f'{num(off, 2)} | {num(named)} |')
    lines += ['', f'Made up: {len(made_up)} thing{"" if len(made_up) == 1 else "s"} inside '
              f'the area, {MATCH:g} m or more from everything placed, in {FALSE_LEAST} '
              'messages or more' + ('.' if as_kept is None else
                                    f" (on the car's true pose; {as_kept} by map -> odom).")]
    cars = [p for p in placed if p.heading is not None]
    if cars:
        turned = sum(p.turned for p in cars)
        ids = len(set().union(*(p.turned_ids for p in cars)))
        lines.append(f'Turned boxes: {turned} message{"" if turned == 1 else "s"} '
                     f'({ids} thing{"" if ids == 1 else "s"}): a vehicle box across a car.')
    if moving is not None:
        lines.append(f'Moving statics: {len(moving)} thing{"" if len(moving) == 1 else "s"} '
                     f'moving {MOVING:g} m/s or more in {FALSE_LEAST} messages or more.')
    return '\n'.join(lines)


def read_run(folder):
    """Return (messages, truth) from a course run's folder."""
    messages = [json.loads(line) for line in
                (folder / 'things.jsonl').read_text().splitlines() if line.strip()]
    with open(folder / 'truth.csv', newline='') as f:
        truth = sorted(tuple(float(r[k]) for k in ('s', 'x', 'y', 'yaw'))
                       for r in csv.DictReader(f))
    return messages, truth


def score_folder(course, folder):
    """Score one run's folder; write its perception.md; return (placed, made_up, text)."""
    kept, truth = read_run(folder)
    as_kept = len(score(placed_things(course), kept, truth, course.ring()))
    messages = on_truth(kept, truth)
    placed = placed_things(course)
    made_up = score(placed, messages, truth, course.ring())
    moving = oddities(placed, messages)
    framed = any(len(m) > 2 for m in kept)
    text = (table(placed, made_up, moving, as_kept if framed else None) + '\n\n' +
            each(placed))
    (folder / 'perception.md').write_text(
        f'# Perception: {course.name}\n\n{len(messages)} things messages.\n\n{text}\n')
    return placed, made_up, text


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('--course', default='perception', help='the course (perception)')
    parser.add_argument('--runs', type=int, default=1, help='drives (1)')
    parser.add_argument('--score', type=Path, metavar='DIR',
                        help="a course run's folder: score it again, no drive")
    args = parser.parse_args(argv)
    try:
        course = courses.load(args.course)
    except courses.BadCourse as e:
        print(f'perception: {e}', file=sys.stderr)
        return 2
    if args.score:
        print(score_folder(course, args.score)[2])
        return 0

    import course_run
    folder = OUT / time.strftime('%Y-%m-%d-%H%M%S')
    folder.mkdir(parents=True, exist_ok=True)
    report, every, all_made_up = [f'# Perception, {course.name}', ''], [], 0
    for n in range(1, args.runs + 1):
        out = folder / f'run-{n}'
        out.mkdir()
        # Named things: the detector's road users too, not only its stop signs (as
        # sim_check's parked car runs it).
        result, why = course_run.run(course, 'mpc', True, out, launch=NAMED)
        if not (out / 'things.jsonl').exists():
            print(f'perception: run {n}: no run: {why}', file=sys.stderr)
            report += [f'## Run {n}: no run ({why})', '']
            continue
        placed, made_up, text = score_folder(course, out)
        results.keep(results_import.perception_record, out / 'perception.md',
                     passed=None if result is None else bool(result.ok))
        every += placed
        all_made_up += len(made_up)
        drove = 'the course passed' if result is not None and result.ok else \
            f'the course did not pass{": " + why if why else ""}'
        report += [f'## Run {n} ({drove})', '', text, '']
        print(f'run {n} ({drove}):')
        print(text)
    if len(every) > len(placed_things(course)):
        report += ['## All runs', '', table(every, list(range(all_made_up))), '']
    (folder / 'perception.md').write_text('\n'.join(report))
    print(f'perception: {folder / "perception.md"}')
    return 0 if every else 2


if __name__ == '__main__':
    sys.exit(main())
