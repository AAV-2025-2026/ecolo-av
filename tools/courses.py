"""
Test courses on campus parking lots: the file, its checks and the score (no ROS).

A course is `tools/courses/<name>.yaml`: a lot, where the course's own corner lies on it,
the cones, and the gates the car passes in order (the last is where it stops). The same file
places the cones in the simulator, gives the car its goals, and is what the drive is scored
against (docs/designs/2026-12-10_test-courses.md).

| Part | What |
|---|---|
| `load`, `names` | a course by name, or from a file, checked: `BadCourse` says what is wrong |
| `Course` | its start, gates and cones in the map frame; `goals` for the navigator |
| `problems` | gates and cones inside the area, the area inside the lot, the car fits |
| `score` | poses and contacts: gates in order, no person hit, cones touched or pushed, area |
| `Hit`, `cone_number` | Ravensim's contacts (`/vehicle/sim/contacts`) as the score reads them |
| `fence` | the area's edge as a painted costmap: lethal outside, so the planner keeps the car in |
| `lots_from_osm` | every named surface lot on the campus, from OpenStreetMap, for `lots.yaml` |
| `Walker` | a person of `people:`: a path, a speed, a delay, then back, loop or stop |
| `Thing` | a standing thing of `things:` (a car, a person, a cone): perception's truth |
| `page` | every lot and course for the web page's Places tab (`--page`: as JSON) |
| `spawn_answer` | placing a cone or a person: placed, ask again (a lost reply), or failed |

`python3 tools/courses.py --page` prints the lots and courses as the web page's Lot page
reads them. `python3 tools/courses.py --lots-from-osm` writes `courses/lots.yaml` again from
`maps/osm/carleton.osm` (pixi run get campus-osm), so a course can stand on any of them.

A cone is touched when any part of it is under the car's outline (`vehicle.yaml`'s body),
not when the car's middle is near it, or when Ravensim says the car pushed it (a contact).
A person the car touches is a hit: the run fails, in red, whatever else went right.

Tested in `tests/test_courses.py`.
"""

import argparse
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import re
import sys

from _source_tree import ROOT
from aav_description import vehicle
import painted
import yaml

FOLDER = Path(__file__).resolve().with_name('courses')
LOTS = FOLDER / 'lots.yaml'
CONE_HALF = 0.15    # m: half a cone's square foot (aav_sim_models/models/cone)
ROOM = 0.5          # m a course leaves at least between a cone and the car at a gate
FASTEST = 2.5       # m/s: no course asks for more; the car's own limits are lower still
WALK_FASTEST = 3.0  # m/s: a person running; no walker in a course goes faster
WALK_THEN = ('back', 'loop', 'stop')
FENCE_BAND = 2.0    # m of lethal cells round the area: wider than the planner's footprint
FENCE_RESOLUTION = 0.1   # m a cell, the costmaps' own
LETHAL = 254        # nav2_msgs/Costmap's lethal cost
SPAWN_TRIES = 3     # asks to place one cone or person: a reply was lost 1 run in 17 (15 Dec)
SPAWN_OK = 1        # simulation_interfaces/Result RESULT_OK
SPAWN_NAME_TAKEN = 101   # SpawnEntity's NAME_NOT_UNIQUE
CONE_NAME = 'course_cone_'   # course_run places cone i as course_cone_<i>
CONTACT_KINDS = ('wall', 'person', 'pushed')   # aav_interfaces/Contact's WALL, PERSON, PUSHED


class BadCourse(ValueError):
    """A course file that can't be driven, and everything wrong with it."""


@dataclass(frozen=True)
class Pose:
    """A place and the way the car faces there: m and rad."""

    x: float
    y: float
    yaw: float

    def put(self, x, y, yaw=0.0):
        """Return a pose given in this one's frame, in the frame this one is given in."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose(self.x + c * x - s * y, self.y + s * x + c * y, turn(self.yaw + yaw))

    def seen(self, x, y):
        """Return a point's (ahead, left) of this pose."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy


@dataclass(frozen=True)
class Gate:
    """A line across the course, `width` m long, crossed the way `pose` faces."""

    at: str
    pose: Pose
    width: float


@dataclass(frozen=True)
class Walker:
    """
    A person of a course's `people:` list, in the map frame (its `id` is `name` here).

    The file's shape (docs/designs/2026-12-14_p2p-world.md, section 5, which the crowd peer
    walks too): `id`, `path` (two or more [x, y], the course's own frame), `speed` (m/s),
    `start_after` (s after GO) and `then`: back (to and fro), loop (round to the first point
    and on) or stop (at the last point).
    """

    name: str
    path: tuple     # (x, y) each, map frame
    speed: float
    start_after: float = 0.0
    then: str = 'back'

    def legs(self):
        """Return the path's pieces in walking order, one lap: ((a, b), ...)."""
        points = list(self.path)
        if self.then == 'back':
            points += points[-2::-1]
        elif self.then == 'loop':
            points.append(points[0])
        return list(zip(points, points[1:]))

    def at(self, t):
        """Return (x, y, vx, vy) t s after GO: still at the start before start_after."""
        legs = [(a, b, math.dist(a, b)) for a, b in self.legs() if math.dist(a, b) > 0.0]
        x0, y0 = self.path[0]
        if not legs or t <= self.start_after:
            return x0, y0, 0.0, 0.0
        walked = (t - self.start_after) * self.speed
        lap = sum(long for _, _, long in legs)
        if self.then == 'stop':
            if walked >= lap:
                x, y = self.path[-1]
                return x, y, 0.0, 0.0
        else:
            walked %= lap
        for (ax, ay), (bx, by), long in legs:
            if walked <= long:
                share = walked / long
                ux, uy = (bx - ax) / long, (by - ay) / long
                return (ax + share * (bx - ax), ay + share * (by - ay),
                        ux * self.speed, uy * self.speed)
            walked -= long
        x, y = legs[-1][1]
        return x, y, 0.0, 0.0


# What a course's `things:` may place: each kind's model and its middle from the model's
# origin (m forward). The car's origin is its rear axle (models/car/model.sdf).
THING_KINDS = {'car': ('car', 0.66), 'person': ('person', 0.0), 'cone': ('cone', 0.0)}


@dataclass(frozen=True)
class Thing:
    """One standing thing of `things:`: its kind, and where its model's origin is (map)."""

    kind: str
    pose: Pose

    def middle(self):
        """Return its middle, (x, y) in the map frame."""
        ahead = THING_KINDS[self.kind][1] if self.kind in THING_KINDS else 0.0
        p = self.pose.put(ahead, 0.0)
        return p.x, p.y


@dataclass(frozen=True)
class Course:
    """One course, its places in the map frame."""

    name: str
    about: str
    lot: str
    corner: Pose
    area: tuple     # (m along the course's x, m along its y)
    start: Pose
    gates: tuple
    cones: tuple    # (x, y) each
    speed: float
    people: tuple = ()   # Walker each
    things: tuple = ()   # Thing each

    def ring(self):
        """Return the area's four corners."""
        long, wide = self.area
        return [(p.x, p.y) for p in (self.corner.put(x, y) for x, y in
                                     ((0, 0), (long, 0), (long, wide), (0, wide)))]

    def goals(self):
        """Return each gate as (what it is called, x, y, yaw), in order."""
        return [(g.at, g.pose.x, g.pose.y, g.pose.yaw) for g in self.gates]


def turn(angle):
    """Return an angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def inside(point, ring):
    """Return True if a point is inside a ring (even-odd)."""
    x, y = point
    odd = False
    for (ax, ay), (bx, by) in zip(ring, ring[1:] + ring[:1]):
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            odd = not odd
    return odd


def fence(course, band=FENCE_BAND, resolution=FENCE_RESOLUTION):
    """
    Return the course's area as a painted costmap (`painted.Grid`, the map frame).

    Every cell whose centre is outside the area is lethal, `band` m out all round; inside
    is free. Sent on the costmaps' painted topic, it is a fence the planner keeps the car's
    footprint inside: nothing else tells the stack where the course ends.
    """
    ring = course.ring()
    xs, ys = [x for x, _ in ring], [y for _, y in ring]
    x0 = math.floor((min(xs) - band) / resolution) * resolution
    y0 = math.floor((min(ys) - band) / resolution) * resolution
    width = int(math.ceil((max(xs) + band - x0) / resolution))
    height = int(math.ceil((max(ys) + band - y0) / resolution))
    costs = bytes(0 if inside((x0 + (i + 0.5) * resolution, y0 + (j + 0.5) * resolution), ring)
                  else LETHAL for j in range(height) for i in range(width))
    return painted.Grid((x0, y0), resolution, width, height, costs)


def crossed(a, b, c, d):
    """Return True if the pieces of line a-b and c-d cross."""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def within(ring, lot):
    """Return True if all of a ring lies in the lot: its corners, and no edge out of it."""
    edges = list(zip(ring, ring[1:] + ring[:1]))
    sides = list(zip(lot, lot[1:] + lot[:1]))
    return (all(inside(p, lot) for p in ring)
            and not any(crossed(*e, *s) for e in edges for s in sides))


def names(folder=FOLDER):
    """Return the courses there are."""
    return sorted(p.stem for p in Path(folder).glob('*.yaml') if p.name != LOTS.name)


def lots(path=LOTS):
    """Return each lot's outline, by its name."""
    found = yaml.safe_load(Path(path).read_text())['lots']
    return {name: [(float(x), float(y)) for x, y in lot['outline']]
            for name, lot in found.items()}


LOT_NAME = re.compile(r'^P\d+$')    # Carleton's own names: P1, P5, P15...
SMALLEST_LOT = 300.0                 # m^2: smaller is a few bays, no room for a course
LOTS_NOTE = """# The parking lots a course may stand on: each lot's outline, m in the map frame
# (docs/naming.md; x east, y north, pixi run campus's datum).
# From OpenStreetMap, (c) OpenStreetMap contributors, ODbL: every lot it names P<n> on the
# surface (python3 tools/courses.py --lots-from-osm). Painted bays, islands and lamp posts
# are not here: walk and measure a lot before the real car drives a course on it.
"""


def lots_from_osm(areas, smallest=SMALLEST_LOT):
    """
    Return {name: {osm_way, outline}} for each named surface lot among OpenStreetMap areas.

    An area needs amenity=parking, on the surface (no garage), a name like P5, its own way
    (not a relation) and at least `smallest` m^2. The outline is the way's points without
    the closing one, rounded to 0.1 m.
    """
    found = {}
    for area in areas:
        tags = area.tags
        name = (tags.get('name') or '').strip()
        if (tags.get('amenity') != 'parking' or tags.get('parking', 'surface') != 'surface'
                or not LOT_NAME.match(name) or not area.key.startswith('w')):
            continue
        ring = list(area.ring)
        if ring[0] == ring[-1]:
            ring = ring[:-1]
        twice = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))
        if abs(twice) / 2 < smallest:
            continue
        found[name] = {'osm_way': int(area.key[1:]),
                       'outline': [[round(x, 1), round(y, 1)] for x, y in ring]}
    return dict(sorted(found.items(), key=lambda item: int(item[0][1:])))


def lots_yaml(found):
    """Return lots.yaml's text for lots_from_osm's answer."""
    lines = [LOTS_NOTE.rstrip('\n'), 'lots:']
    for name, lot in found.items():
        lines += [f'  {name}:', f'    osm_way: {lot["osm_way"]}', '    outline:']
        lines += [f'      - [{x}, {y}]' for x, y in lot['outline']]
    return '\n'.join(lines) + '\n'


def body():
    """Return the car's outline in base_link: (rear, front, right, left), m."""
    path = ROOT / 'ros/bringup/aav_description/config/vehicle.yaml'
    (front, left), _, (rear, right), _ = vehicle.footprint_points(
        vehicle.load(path)['vehicle'])
    return rear, front, right, left


def gap(pose, cone, outline):
    """Return the m between a cone's edge and the car's outline there; 0 or less: touched."""
    ahead, side = pose.seen(*cone)
    rear, front, right, left = outline
    dx = max(rear - ahead, 0.0, ahead - front)
    dy = max(right - side, 0.0, side - left)
    if dx == dy == 0.0:
        return -CONE_HALF
    return math.hypot(dx, dy) - CONE_HALF


def load(which, folder=FOLDER, outline=None):
    """
    Return the course called `which`, or in the file `which`.

    Raise `BadCourse` if the file can't be read as a course, or can't be driven.
    """
    path = Path(which)
    if path.suffix != '.yaml':
        path = Path(folder) / f'{which}.yaml'
    if not path.is_file():
        raise BadCourse(f'no course {which}: there is {", ".join(names(folder)) or "none"}')
    try:
        course = read(yaml.safe_load(path.read_text()))
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as e:
        raise BadCourse(f'{path.name}: not a course: {type(e).__name__}: {e}') from e
    wrong = problems(course, lots(), outline or body())
    if wrong:
        raise BadCourse(f'{path.name}: ' + '; '.join(wrong))
    return course


def read(data):
    """Return the course in a file's data, its places moved to the map frame."""
    def pose(at):
        return Pose(float(at['x']), float(at['y']), math.radians(float(at.get('deg', 0.0))))

    corner = pose(data['corner'])

    def placed(at):
        p = pose(at)
        return corner.put(p.x, p.y, p.yaw)

    gates = tuple(Gate(str(g.get('at', f'gate {i}')), placed(g), float(g['width']))
                  for i, g in enumerate(data['gates'], 1))
    cones = tuple((p.x, p.y) for p in (corner.put(float(x), float(y))
                                       for x, y in data.get('cones') or []))
    people = tuple(
        Walker(str(p.get('id', f'walker-{i}')),
               tuple((q.x, q.y) for q in (corner.put(float(x), float(y)) for x, y in p['path'])),
               float(p['speed']), float(p.get('start_after', 0.0)), str(p.get('then', 'back')))
        for i, p in enumerate(data.get('people') or [], 1))
    things = tuple(Thing(str(t['kind']), placed(t)) for t in data.get('things') or [])
    long, wide = data['area']
    return Course(str(data['name']), str(data.get('about', '')), str(data['lot']), corner,
                  (float(long), float(wide)), placed(data['start']), gates, cones,
                  float(data['speed']), people, things)


def problems(course, known_lots, outline):
    """Return everything wrong with a course, in words; nothing: it can be driven."""
    wrong = []
    long, wide = course.area
    if not course.gates:
        wrong.append('no gates')
    if not 0.0 < course.speed <= FASTEST:
        wrong.append(f'speed {course.speed:g} m/s: over 0, at most {FASTEST:g}')
    if course.lot not in known_lots:
        wrong.append(f'no lot {course.lot}: lots.yaml has {", ".join(known_lots)}')
    elif not within(course.ring(), known_lots[course.lot]):
        wrong.append(f'the area is not all inside lot {course.lot}')

    rear, front, right, left = outline
    for what, at in [('the start', course.start)] + [(g.at, g.pose) for g in course.gates]:
        corners = (at.put(x, y) for x in (rear, front) for y in (right, left))
        own = [course.corner.seen(p.x, p.y) for p in corners]
        if not all(0.0 <= x <= long and 0.0 <= y <= wide for x, y in own):
            wrong.append(f'{what}: the car there is not all inside the area')
        near = min((gap(at, cone, outline) for cone in course.cones), default=math.inf)
        if near < ROOM:
            wrong.append(f'{what}: a cone {max(near, 0.0):.2f} m from the car there, '
                         f'under {ROOM:g}')
    for g in course.gates:
        if g.width < left - right + 2 * ROOM:
            wrong.append(f'{g.at}: {g.width:g} m wide, too narrow for the car')
    for i, cone in enumerate(course.cones, 1):
        x, y = course.corner.seen(*cone)
        if not (0.0 <= x <= long and 0.0 <= y <= wide):
            wrong.append(f'cone {i} is outside the area')
    for i, t in enumerate(course.things, 1):
        if t.kind not in THING_KINDS:
            wrong.append(f'thing {i}: kind {t.kind}: one of {", ".join(THING_KINDS)}')
        x, y = course.corner.seen(t.pose.x, t.pose.y)
        if not (0.0 <= x <= long and 0.0 <= y <= wide):
            wrong.append(f'thing {i} ({t.kind}) is outside the area')
    for p in course.people:
        if len(p.path) < 2:
            wrong.append(f'{p.name}: a path needs two points or more')
        if not 0.0 < p.speed <= WALK_FASTEST:
            wrong.append(f'{p.name}: speed {p.speed:g} m/s: over 0, at most {WALK_FASTEST:g}')
        if p.start_after < 0.0:
            wrong.append(f'{p.name}: start_after {p.start_after:g} s: 0 or more')
        if p.then not in WALK_THEN:
            wrong.append(f'{p.name}: then {p.then}: one of {", ".join(WALK_THEN)}')
        own = [course.corner.seen(*q) for q in p.path]
        if not all(0.0 <= x <= long and 0.0 <= y <= wide for x, y in own):
            wrong.append(f'{p.name}: its path leaves the area')
    if len({p.name for p in course.people}) < len(course.people):
        wrong.append('two people with the same id')
    return wrong


@dataclass(frozen=True)
class Hit:
    """One contact Ravensim said (`/vehicle/sim/contacts`): what, when, how fast, where."""

    other: str          # a placed model's name, or 'world'
    kind: str           # one of CONTACT_KINDS
    t: float            # s, the simulator's clock
    speed: float        # m/s: the car's, at the touch
    x: float = 0.0      # m, map
    y: float = 0.0


def cone_number(name):
    """Return the course's cone number (1, 2...) of a placed model's name, or None."""
    if name.startswith(CONE_NAME) and name[len(CONE_NAME):].isdigit():
        return int(name[len(CONE_NAME):])
    return None


@dataclass
class Score:
    """How a drive went: what must be right, and the numbers to watch."""

    gates: int                                     # how many there are
    passed: list = field(default_factory=list)     # s at which each was crossed, in order
    touched: list = field(default_factory=list)    # the cones the car touched (1, 2...)
    left_area: bool = False
    arrived: bool = False                          # the navigator reached the last gate
    closest: float = math.inf                      # m from the car to the nearest cone
    began: float = 0.0                             # s, the clock at the first pose
    seconds: float = 0.0
    metres: float = 0.0
    off_end: tuple = None                          # m (past, left of) the last gate's middle
    people_hit: list = field(default_factory=list)  # Hit each: a person the car touched
    walls: list = field(default_factory=list)      # Hit each: the car stopped at something
    pushed: dict = field(default_factory=dict)     # cone number: m it was pushed from its place

    @property
    def ok(self):
        """Return True if the course is passed: no cone, person or wall touched (23 Dec)."""
        return (self.arrived and len(self.passed) == self.gates and not self.touched
                and not self.left_area and not self.people_hit and not self.walls)

    def hit_line(self):
        """Return the big red line for a person hit, or '' if none was."""
        if not self.people_hit:
            return ''
        each = ', '.join(f'{h.other} at {h.speed:.1f} m/s, {h.t - self.began:.1f} s in'
                         for h in self.people_hit)
        return f'A PERSON WAS HIT: {each}'

    def answers(self):
        """Return the questions of the design's section 5: (question, passed, what)."""
        return [
            ('No person hit?', not self.people_hit,
             'none' if not self.people_hit
             else 'HIT ' + ', '.join(h.other for h in self.people_hit)),
            ('Through every gate, in order?', len(self.passed) == self.gates,
             f'{len(self.passed)} of {self.gates}'),
            ('No cone touched?', not self.touched,
             'none' if not self.touched
             else 'cone ' + ', '.join(str(i) for i in sorted(self.touched))),
            ('Stayed in the area?', not self.left_area, 'yes' if not self.left_area else 'no'),
            ('Stopped at the end?', self.arrived, 'yes' if self.arrived else 'no'),
        ]


def spawn_answer(attempt, code):
    """
    Return 'placed', 'again' or 'failed' for one try at placing a cone or a person.

    attempt: 1, 2... ; code: the simulator's result code, None when no reply came in time.
    A name already taken on a later try means an earlier try placed it and only its reply
    was lost: placed. After SPAWN_TRIES tries without it: failed.
    """
    if code == SPAWN_OK or (code == SPAWN_NAME_TAKEN and attempt > 1):
        return 'placed'
    return 'again' if attempt < SPAWN_TRIES else 'failed'


def score(course, poses, arrived, outline=None, contacts=(), cones_now=None):
    """
    Score a drive: `poses`, the car's true (s, x, y, yaw) in the map frame, in order.

    `contacts`: Ravensim's (`Hit` each). A person touched fails the run; a cone pushed is a
    cone touched. `cones_now`: where each placed cone stood at the end, {name: (x, y)}: how
    far each was pushed.

    A gate counts when the car's middle (base_link) crosses its line the way it faces, inside
    its width, after every gate before it. The last one counts where the car stops, as the
    navigator stops base_link on it and not past it: `arrived`, and within its width.
    """
    outline = outline or body()
    rear, front, right, left = outline
    long, wide = course.area
    out = Score(len(course.gates), arrived=arrived)
    before = None
    for t, x, y, yaw in poses:
        pose = Pose(x, y, yaw)
        for i, cone in enumerate(course.cones, 1):
            near = gap(pose, cone, outline)
            out.closest = min(out.closest, near)
            if near <= 0.0 and i not in out.touched:
                out.touched.append(i)
        corners = (pose.put(a, b) for a in (rear, front) for b in (right, left))
        own = [course.corner.seen(p.x, p.y) for p in corners]
        if not all(0.0 <= a <= long and 0.0 <= b <= wide for a, b in own):
            out.left_area = True
        if before is not None:
            out.metres += math.hypot(x - before[1], y - before[2])
            while len(out.passed) < len(course.gates) - 1 and \
                    through(course.gates[len(out.passed)], before, (t, x, y)):
                out.passed.append(t)
        before = (t, x, y)
    for hit in contacts:
        if hit.kind == 'person':
            out.people_hit.append(hit)
        elif hit.kind == 'wall':
            out.walls.append(hit)
        elif cone_number(hit.other) is not None and cone_number(hit.other) not in out.touched:
            out.touched.append(cone_number(hit.other))
    for name, (x, y) in (cones_now or {}).items():
        i = cone_number(name)
        if i is not None and i <= len(course.cones):
            cx, cy = course.cones[i - 1]
            moved = math.hypot(x - cx, y - cy)
            if moved > 0.01:
                out.pushed[i] = moved
    if poses:
        out.began = poses[0][0]
        out.seconds = poses[-1][0] - out.began
        last = course.gates[-1]
        _, side = out.off_end = last.pose.seen(before[1], before[2])
        if arrived and len(out.passed) == len(course.gates) - 1 and \
                abs(side) <= last.width / 2:
            out.passed.append(before[0])
    return out


def through(gate, a, b):
    """Return True if the step from a to b (s, x, y) crosses the gate the way it faces."""
    ahead_a, side_a = gate.pose.seen(a[1], a[2])
    ahead_b, side_b = gate.pose.seen(b[1], b[2])
    if not ahead_a < 0.0 <= ahead_b:
        return False
    share = -ahead_a / (ahead_b - ahead_a)
    return abs(side_a + share * (side_b - side_a)) <= gate.width / 2


def page(folder=FOLDER, lots_file=LOTS):
    """
    Return every lot and course as the web page's Lot page draws them (map frame, m, rad).

    A course that can't be driven is still listed, with what is wrong (`wrong`), so the page
    says why it has no RUN.
    """
    def r(v):
        return round(v, 2)

    out = {'lots': {name: [[r(x), r(y)] for x, y in ring]
                    for name, ring in lots(lots_file).items()},
           'courses': []}
    for name in names(folder):
        path = Path(folder) / f'{name}.yaml'
        try:
            course = read(yaml.safe_load(path.read_text()))
        except (KeyError, TypeError, ValueError, yaml.YAMLError) as e:
            out['courses'].append({'name': name, 'file': str(path), 'wrong': [str(e)]})
            continue
        out['courses'].append({
            'name': course.name, 'about': course.about, 'lot': course.lot, 'file': str(path),
            'speed': course.speed, 'area': [[r(x), r(y)] for x, y in course.ring()],
            'start': [r(course.start.x), r(course.start.y), r(course.start.yaw)],
            'gates': [{'at': g.at, 'x': r(g.pose.x), 'y': r(g.pose.y), 'yaw': r(g.pose.yaw),
                       'width': g.width} for g in course.gates],
            'cones': [[r(x), r(y)] for x, y in course.cones],
            'people': [{'id': p.name, 'path': [[r(x), r(y)] for x, y in p.path],
                        'speed': p.speed, 'start_after': p.start_after, 'then': p.then}
                       for p in course.people],
            'wrong': problems(course, lots(lots_file), body())})
    return out


def main(argv=None):
    """Write lots.yaml from OpenStreetMap (--lots-from-osm), or print the page's (--page)."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--lots-from-osm', action='store_true',
                        help='write courses/lots.yaml from maps/osm/carleton.osm')
    parser.add_argument('--page', action='store_true',
                        help="print the lots and courses as JSON, for the web page's Lot page")
    args = parser.parse_args(argv)
    if args.page:
        print(json.dumps(page()))
        return 0
    if not args.lots_from_osm:
        parser.print_help()
        return 2
    import campus_world as cw
    from campus_osm import geodetic_to_enu
    datum = yaml.safe_load(cw.NAVSAT.read_text())['navsat_transform']['ros__parameters']['datum']

    def project(lat, lon):
        return geodetic_to_enu(datum[0], datum[1], 0.0, lat, lon, 0.0)[:2]

    found = lots_from_osm(cw.read_osm(cw.OSM, project).areas)
    LOTS.write_text(lots_yaml(found))
    print(f'{LOTS}: {len(found)} lots, {", ".join(found)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
