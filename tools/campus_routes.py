"""
Routes round the campus for the virtual cars, driven round and round (no ROS).

`tools/campus_routes.yaml` holds the routes: each a loop of goals in the map frame.
`virtual_cars.py --loop` gives each car a route and a start (`assign`, round-robin);
`virtual_goal.py --route NAME --start-at K` drives one car round it (`Tour`), says when it
has made no progress (`Progress`), and its log is read back by `summary`.

| Part | What |
|---|---|
| `load` | the routes file: each route's goals and starts, checked |
| `assign` | car n's route and start: the routes in turn, a route's next car at its next start |
| `Tour` | the next goal; a failed goal tried once more, then skipped; the laps |
| `Progress` | a car that moved under 1 m in 60 s while it had a goal: stuck |
| `summary` | one car's laps, goals (reached, failed, skipped), stuck spells and waits |

Tested in `tests/test_campus_routes.py`.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import re

import yaml

ROUTES = Path(__file__).resolve().with_name('campus_routes.yaml')
STUCK_TIME = 60.0     # s with a goal and no progress: stuck
STUCK_MOVE = 1.0      # m: moved less than this is no progress
TRIES = 2             # a goal is sent at most this often in a row: the first, and once more


@dataclass(frozen=True)
class Waypoint:
    """One goal: where (m, map frame), the way the car faces (rad), and its name."""

    x: float
    y: float
    yaw: float
    at: str


@dataclass(frozen=True)
class Route:
    """A loop of goals; `starts`: where the first, second... car on it stands at first."""

    name: str
    about: str
    waypoints: tuple
    starts: tuple


def load(path=ROUTES):
    """Return the routes in the file, by name, in its order; each checked."""
    data = yaml.safe_load(Path(path).read_text())
    routes = {}
    for name, r in (data.get('routes') or {}).items():
        points = tuple(Waypoint(float(w['x']), float(w['y']), math.radians(float(w['deg'])),
                                str(w.get('at', ''))) for w in r['waypoints'])
        if len(points) < 2:
            raise ValueError(f'route {name}: at least two goals, to go round')
        starts = tuple(int(s) for s in r.get('starts', [0]))
        if not starts or any(not 0 <= s < len(points) for s in starts):
            raise ValueError(f'route {name}: each start is a goal, 0 to {len(points) - 1}')
        routes[name] = Route(name, str(r.get('about', '')), points, starts)
    if not routes:
        raise ValueError(f'{path}: no routes')
    return routes


def assign(count, routes, names=None):
    """
    Return (route name, start) for each of `count` cars: the routes in turn.

    `names`: the routes to use, in order (all of them by default). The k-th car on one
    route stands at its k-th start, so two cars on a route start apart.
    """
    names = list(names or routes)
    for name in names:
        if name not in routes:
            raise ValueError(f'route {name}: pick one of {", ".join(routes)}')
    out = []
    for n in range(count):
        route = routes[names[n % len(names)]]
        k = n // len(names)
        out.append((route.name, route.starts[k % len(route.starts)]))
    return out


def start_pose(route, start):
    """Return where a car starting at goal `start` of `route` stands: (x, y, yaw)."""
    w = route.waypoints[start]
    return (w.x, w.y, w.yaw)


class Tour:
    """
    One car round its route: which goal next, a failure tried once more then skipped.

    The car stands at goal `start`; its first goal is the next one. A lap is done each
    time it is back at `start` (reached or skipped there).
    """

    def __init__(self, route, start, now=0.0):
        self.route = route
        self.start = start
        self.index = (start + 1) % len(route.waypoints)
        self.tries = 0
        self.laps = 0
        self.lap_began = now
        self.lap_reached = 0
        self.lap_skipped = 0
        self.reached = 0
        self.failed = 0
        self.skipped = 0
        self.lapped = False     # the last result ended a lap
        self.last_lap = None    # (s, reached, skipped) of the last lap

    @property
    def goal(self):
        """Return the goal to drive to now."""
        return self.route.waypoints[self.index]

    def label(self):
        """'goal 3/9 (Campus Avenue southbound)': the goal's place in the route, its name."""
        return f'goal {self.index + 1}/{len(self.route.waypoints)} ({self.goal.at})'

    def sent(self):
        """Count one sending of the goal to the navigator."""
        self.tries += 1

    def result(self, ok, now):
        """
        Take how the goal ended; return what comes next: 'next', 'again' or 'skip'.

        `next`: reached, on to the next goal; `again`: failed the first time, sent once
        more; `skip`: failed twice, on to the next goal anyway.
        """
        if ok:
            self.reached += 1
            self.lap_reached += 1
            what = 'next'
        else:
            self.failed += 1
            if self.tries < TRIES:
                self.lapped = False
                return 'again'
            self.skipped += 1
            self.lap_skipped += 1
            what = 'skip'
        self._advance(now)
        return what

    def _advance(self, now):
        self.lapped = self.index == self.start
        self.index = (self.index + 1) % len(self.route.waypoints)
        self.tries = 0
        if self.lapped:
            self.laps += 1
            self.last_lap = (now - self.lap_began, self.lap_reached, self.lap_skipped)
            self.lap_began, self.lap_reached, self.lap_skipped = now, 0, 0


class Progress:
    """Stuck: with a goal, moved under `move` m in `time` s; said once a spell."""

    def __init__(self, time=STUCK_TIME, move=STUCK_MOVE):
        self.time = time
        self.move = move
        self.anchor = None      # (t, x, y): where the car was when the window began
        self.stuck_since = None
        self.spells = 0

    def update(self, now, x, y, driving=True):
        """
        Take the car's place at `now`; return 'stuck', 'moving' (again) or None.

        `driving`: a goal is active. Without one the window starts again.
        """
        if not driving or self.anchor is None:
            self.anchor = (now, x, y)
            return None
        t, ax, ay = self.anchor
        if math.hypot(x - ax, y - ay) >= self.move:
            self.anchor = (now, x, y)
            if self.stuck_since is not None:
                self.stuck_since = None
                return 'moving'
            return None
        if self.stuck_since is None and now - t >= self.time:
            self.stuck_since = t
            self.spells += 1
            return 'stuck'
        return None


# What virtual_goal.py's loop says, after its "virtual_goal (domain N): ".
WORDS = {'reached': 'REACHED', 'failed': 'FAIL', 'skipped': 'SKIP', 'laps': 'LAP',
         'stuck': 'STUCK'}
# The behaviour planner holding the car for something moving in its way: another car here.
WAIT = re.compile(r'\]: WAIT: moving\b')


def summary(goal_log, car_log=''):
    """
    Return one car's numbers from its goal sender's log and its launch's log.

    laps, reached, failed, skipped, stuck (spells); waits: times its behaviour planner
    went to WAIT for something moving (`WAIT: moving`), each a new hold.
    """
    out = dict.fromkeys(WORDS, 0)
    for line in goal_log.splitlines():
        said = line.split('): ', 1)[-1]
        for key, word in WORDS.items():
            if re.match(word + r'\b', said):
                out[key] += 1
    out['waits'] = len(WAIT.findall(car_log))
    return out
