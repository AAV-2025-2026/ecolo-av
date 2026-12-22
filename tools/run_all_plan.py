"""
RUN ALL's plan: every test laid out inside the place's area before the car moves.

No ROS. `tools/run_all.py` drives it (Places as the home, RUN ALL; Ben, 19 Dec: "The car
may need to turn around and stuff before it does the next step. So I guess we need to know
the size of the parking lot and make that part of the test").

```text
 the area (the place's map: its geofence)            each test's sweep, from its start
 +------------------------------------------+        - the car's outline along its drive
 |  margin                                  |        - and at every step the room to stop
 |   start ●──▶ drive ...  ⟶ stop room      |          from that speed (the stopping law)
 |                                          |        must stay inside, MARGIN from the edge
 +------------------------------------------+
```

| Step | What |
|---|---|
| sweep | each drive from (0, 0, 0): the outline, and the stop room ahead at each speed |
| fit | each heading in turn (every 15°): the sweep's box in the area less the margin |
| shorten | not fitting: its speeds lower, step by step, to the lowest that measures it |
| skip | not even then: skipped, and why |
| place | each start where it fits, LEAD_IN m straight behind it, nearest the last end |

Between runs the car drives itself to the next start (the stack's planner, slowly, inside
the fence) and stands still for SETTLE s.

`Watch` says when RUN ALL must end: the e-stop, a lock, a person driving (the RC or the
joystick), leaving the area.
"""

from dataclasses import dataclass, field
import math

MARGIN = 1.0          # m kept from the area's edge, past the stop room
CUSHION = 1.0         # m more when planning: the car stops near a start (the navigator: 1 m)
# m: each start approached straight over its last metres, so the car arrives facing the
# right way (the navigator stops within 0.75 rad)
LEAD_IN = 6.0
DT = 0.05             # s, the sweep's step
HEADINGS = 24         # headings tried: every 15 degrees
SHORTEN = 0.9         # each shortening keeps this share of the speeds
SETTLE = 3.0          # s standing still between runs, so each starts from rest
REPOSITION_SPEED = 1.0   # m/s: driving to the next start (the follower's top, nav_speed:=)
RUNS = 3              # runs of each test (car-fit's checks want 3)
STILL = 0.05          # m/s: below this the car is standing
# The car is not the sweep's model: ego may turn it less than asked (its lateral limit, a
# slow steering), and it starts a little off the heading it was driven to. Each sweep is the
# union of these, so the room planned covers them (19 Dec: a 21° start and a shallower
# second turn took the springs' drive out of a 60 x 36 m lot).
TURN_SHARES = (0.7, 1.0)        # the curvature the car may really drive, of the asked
YAW_SLACK = math.radians(20.0)  # rad either way from the start's heading
# Standing at a start, the car's heading is measured: the check from there keeps only a
# little slack, for the drift during the run. Checking it with YAW_SLACK again counted the
# start's error twice: on 22 Dec a car 9 degrees off a start placed for 20 "did not fit",
# three tries running, and RUN ALL ended.
HERE_SLACK = math.radians(5.0)  # rad either way from the heading the car stands at

# The steering test (the scripted driver): to the speed, a held curvature, stop; each.
CURVES = (0.15, -0.10, 0.20, -0.20, 0.05)   # 1/m
HOLD = 3.0            # s held at speed
STEER_UP, STEER_DOWN = 0.5, 1.0   # m/s², the goal's acceleration and deceleration

# The springs' drive, every 50 ms: (s from the start, m/s, 1/m), held between. To 2.5 m/s,
# steps in the turn (the roll's push: speed x yaw rate), a hard stop (the pitch's), then
# once more straight from 2 m/s.
SPRINGS_DRIVE = ((0.0, 0.0, 0.0), (2.0, 2.5, 0.0), (6.0, 2.5, 0.25), (8.5, 2.5, -0.2),
                 (10.5, 2.5, 0.0), (12.5, 0.0, 0.0), (17.0, 2.0, 0.0), (21.0, 0.0, 0.0),
                 (26.0, 0.0, 0.0))
SPRINGS_UP, SPRINGS_DOWN = 1.0, 2.0   # m/s²: ego's max_acceleration and max_deceleration


def turn(angle):
    """Return an angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Area:
    """
    The place's area: a rectangle.

    `length` along its x, `width` along its y, its corner (x, y) and heading `yaw` in the
    map frame.
    """

    length: float
    width: float
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    @classmethod
    def parse(cls, text, corner='0,0,0'):
        """Return the area from '60x36' and a corner 'x,y,deg'."""
        length, width = (float(v) for v in text.lower().split('x'))
        cx, cy, deg = (float(v) for v in corner.split(','))
        if length <= 0 or width <= 0:
            raise ValueError(f'an area of {text}?')
        return cls(length, width, cx, cy, math.radians(deg))

    def to_map(self, x, y, yaw=0.0):
        """Return a pose in the area's frame in the map frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y, turn(self.yaw + yaw)

    def to_area(self, x, y, yaw=0.0):
        """Return a pose in the map frame in the area's frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy, turn(yaw - self.yaw)

    def ring(self):
        """Return the four corners, map frame."""
        return [self.to_map(x, y)[:2] for x, y in
                ((0, 0), (self.length, 0), (self.length, self.width), (0, self.width))]

    def holds(self, x, y, margin=0.0):
        """Return whether the map point (x, y) is inside, `margin` from every edge."""
        ax, ay, _ = self.to_area(x, y)
        return margin <= ax <= self.length - margin and margin <= ay <= self.width - margin


@dataclass(frozen=True)
class Car:
    """The car's outline from base_link (m) and its stopping law, S(v) in m."""

    front: float          # base_link to the front bumper
    rear: float           # base_link to the rear bumper
    half_width: float
    stop: object          # S(v): m to stop from v m/s

    @classmethod
    def from_vehicle(cls, cfg, stop):
        """Return the car from vehicle.yaml's dict (`vehicle: body:`) and a stopping law."""
        body = cfg['vehicle']['body']
        rear = float(body['rear_overhang'])
        return cls(float(body['length']) - rear, rear, float(body['width']) / 2.0, stop)


@dataclass(frozen=True)
class Test:
    """One test: what drives it, its top speed and the lowest that still measures it."""

    name: str             # steer, springs
    top: float            # m/s as written
    lowest: float         # m/s: below this it no longer measures what it is for
    why_lowest: str
    up: float             # m/s² the car speeds up at
    down: float           # m/s² it slows at

    def rows(self, scale=1.0):
        """Return its set speeds: (s from the start, m/s, 1/m), held between, speeds x scale."""
        if self.name == 'steer':
            v = self.top * scale
            rows, t = [], 0.0
            for k in CURVES:
                rows.append((t, v, k))
                t += v / self.up + HOLD
                rows.append((t, 0.0, k))
                t += v / self.down + 1.0
            return tuple(rows) + ((t, 0.0, 0.0),)
        return tuple((t, v * scale, k) for t, v, k in SPRINGS_DRIVE)


TESTS = {
    'steer': Test('steer', 1.0, 0.5, 'the steering lag shows at any speed; under 0.5 m/s '
                  'the wheels scrub', STEER_UP, STEER_DOWN),
    'springs': Test('springs', 2.5, 1.5, 'the pitch needs a hard stop from 1.5 m/s at '
                    'least; the roll a push of speed x yaw rate', SPRINGS_UP, SPRINGS_DOWN),
}


def sweep(rows, up, down, dt=DT):
    """
    Return the drive from (0, 0, 0): (x, y, yaw, v) every dt.

    The speed follows the set speeds at `up` and `down` m/s², a bicycle on the held
    curvature. It ends standing still.
    """
    x = y = yaw = v = 0.0
    out = [(x, y, yaw, v)]
    end = rows[-1][0]
    t = 0.0
    while t < end or v > 1e-6:
        target, k = 0.0, 0.0
        for at, vs, ks in rows:
            if at <= t:
                target, k = vs, ks
        if t >= end:
            target = 0.0
        v = min(target, v + up * dt) if target > v else max(target, v - down * dt)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = turn(yaw + v * k * dt)
        out.append((x, y, yaw, v))
        t += dt
        if t > end + 60.0:
            break
    return out


def needs(path, car, every=4):
    """
    Return the points (test frame) that must be inside.

    The outline's corners along the drive, and at every step the outline's front where a
    stop from that speed would end.
    """
    pts = []
    for x, y, yaw, v in path[::every] + path[-1:]:
        c, s = math.cos(yaw), math.sin(yaw)
        for ahead in (car.front, -car.rear, car.front + car.stop(v)):
            for side in (car.half_width, -car.half_width):
                pts.append((x + c * ahead - s * side, y + s * ahead + c * side))
    return pts


def envelope(test, scale, car, approach=False, slack=YAW_SLACK):
    """
    Return the points a run must keep inside, every way the car may drive it.

    The sweep at each of TURN_SHARES of its curvature, each turned `slack` either way:
    one set of points (test frame), and the run's end as planned. `approach`: also the
    straight LEAD_IN m behind the start the car arrives along (for planning a start).
    """
    pts = []
    end = None
    for share in TURN_SHARES:
        rows = tuple((t, v, k * share) for t, v, k in test.rows(scale))
        path = sweep(rows, test.up, test.down)
        if share == 1.0:
            end = path[-1][:3]
        base = needs(path, car)
        for turned in (-slack, 0.0, slack):
            c, s = math.cos(turned), math.sin(turned)
            pts += [(c * x - s * y, s * x + c * y) for x, y in base]
    if approach:
        back = -LEAD_IN - car.rear
        pts += [(back, car.half_width), (back, -car.half_width)]
    return pts, end


def fits_at(points, area, pose, margin=MARGIN):
    """Return whether the run, started at `pose` (x, y, yaw, area frame), stays inside."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return all(margin <= x + c * px - s * py <= area.length - margin
               and margin <= y + s * px + c * py <= area.width - margin for px, py in points)


def box(points, yaw):
    """Return the points turned by yaw: (min x, max x, min y, max y)."""
    c, s = math.cos(yaw), math.sin(yaw)
    xs = [c * x - s * y for x, y in points]
    ys = [s * x + c * y for x, y in points]
    return min(xs), max(xs), min(ys), max(ys)


def starts(points, area, yaw, margin=MARGIN):
    """Return the (x, y) ranges where a start facing `yaw` keeps every point inside, or None."""
    x0, x1, y0, y1 = box(points, yaw)
    lo_x, hi_x = margin - x0, area.length - margin - x1
    lo_y, hi_y = margin - y0, area.width - margin - y1
    if lo_x > hi_x or lo_y > hi_y:
        return None
    return (lo_x, hi_x), (lo_y, hi_y)


def fits(points, area, margin=MARGIN):
    """Return whether the sweep fits anywhere, at any heading."""
    return any(starts(points, area, 2 * math.pi * h / HEADINGS, margin)
               for h in range(HEADINGS))


@dataclass
class Planned:
    """One run of one test, placed or skipped."""

    test: str
    run: int
    status: str           # fits, shortened, skipped
    speed: float          # m/s its top
    why: str = ''
    start: tuple = ()     # (x, y, yaw) area frame
    end: tuple = ()       # (x, y, yaw) area frame, where it stops
    size: tuple = ()      # (m, m): the sweep's box at its heading


@dataclass
class Plan:
    """Every run in order, and the area."""

    area: Area
    runs: list = field(default_factory=list)

    def placed(self):
        return [r for r in self.runs if r.status != 'skipped']

    def lines(self):
        """Return the plan in words, a line a test, for the report and the page."""
        out = [f'the area {self.area.length:g} x {self.area.width:g} m, '
               f'{MARGIN:g} m kept from its edge ({MARGIN + CUSHION:g} m when planning)']
        seen = set()
        for r in self.runs:
            if r.test in seen:
                continue
            seen.add(r.test)
            t = TESTS[r.test]
            if r.status == 'skipped':
                out.append(f'{r.test}: SKIPPED: {r.why}')
            elif r.status == 'shortened':
                out.append(f'{r.test}: SHORTENED to {r.speed:.2f} m/s (from {t.top:g}): '
                           f'{r.why}')
            else:
                out.append(f'{r.test}: fits at {r.speed:.2f} m/s ({r.size[0]:.1f} x '
                           f'{r.size[1]:.1f} m with its stop room)')
        for r in self.placed():
            out.append(f'  {r.test} run {r.run}: start ({r.start[0]:.1f}, {r.start[1]:.1f}) '
                       f'facing {math.degrees(r.start[2]):.0f} deg, stops at '
                       f'({r.end[0]:.1f}, {r.end[1]:.1f})')
        return out

    def as_dict(self):
        """Return the plan for plan.yaml."""
        return {'area': {'length': self.area.length, 'width': self.area.width,
                         'corner': [self.area.x, self.area.y, math.degrees(self.area.yaw)],
                         'margin': MARGIN, 'cushion': CUSHION},
                'runs': [{'test': r.test, 'run': r.run, 'status': r.status,
                          'speed': round(r.speed, 3), 'why': r.why,
                          'start': [round(v, 3) for v in r.start],
                          'end': [round(v, 3) for v in r.end]} for r in self.runs]}


def scale_for(test, car, area, margin=MARGIN + CUSHION):
    """Return the largest speed share (1, 0.9, 0.81...) that fits, or None below its lowest."""
    scale = 1.0
    while test.top * scale >= test.lowest - 1e-9:
        pts, _ = envelope(test, scale, car, approach=True)
        if fits(pts, area, margin):
            return scale
        scale *= SHORTEN
    return None


def place(points, path_end, area, here, turning_radius, margin=MARGIN + CUSHION):
    """
    Return the start for a sweep nearest `here` (x, y, yaw, area frame), and its end.

    Each heading's box, the start clamped into its range; the cost the distance plus the
    turning (radius x angle). (start, end) in the area's frame, or None.
    """
    best = None
    for h in range(HEADINGS):
        yaw = 2 * math.pi * h / HEADINGS
        ranges = starts(points, area, yaw, margin)
        if ranges is None:
            continue
        (lo_x, hi_x), (lo_y, hi_y) = ranges
        x = min(max(here[0], lo_x), hi_x)
        y = min(max(here[1], lo_y), hi_y)
        cost = math.hypot(x - here[0], y - here[1]) + turning_radius * abs(turn(yaw - here[2]))
        if best is None or cost < best[0]:
            c, s = math.cos(yaw), math.sin(yaw)
            ex, ey, eyaw = path_end
            end = (x + c * ex - s * ey, y + s * ex + c * ey, turn(yaw + eyaw))
            best = (cost, (x, y, turn(yaw)), end)
    return None if best is None else best[1:]


def plan(tests, car, area, here, turning_radius=3.0, runs=RUNS, margin=MARGIN + CUSHION):
    """
    Return every run of `tests` (names, in order) laid out in `area`.

    From the car `here` (x, y, yaw in the area's frame): each test at the largest speed that
    fits (all its runs alike, so they agree), each run started nearest the last one's end.
    """
    out = Plan(area)
    for name in tests:
        test = TESTS[name]
        scale = scale_for(test, car, area, margin)
        if scale is None:
            pts, _ = envelope(test, test.lowest / test.top, car, approach=True)
            x0, x1, y0, y1 = min((box(pts, 2 * math.pi * h / HEADINGS)
                                  for h in range(HEADINGS)),
                                 key=lambda b: max((b[1] - b[0]) - area.length,
                                                   (b[3] - b[2]) - area.width))
            why = (f'needs {x1 - x0:.0f} x {y1 - y0:.0f} m at its lowest '
                   f'{test.lowest:g} m/s ({test.why_lowest}); the area gives '
                   f'{area.length - 2 * margin:.0f} x {area.width - 2 * margin:.0f}')
            out.runs += [Planned(name, k, 'skipped', 0.0, why) for k in range(1, runs + 1)]
            continue
        pts, end = envelope(test, scale, car, approach=True)
        status = 'fits' if scale == 1.0 else 'shortened'
        why = '' if scale == 1.0 else (f'its top speed {test.top:g} m/s does not fit with '
                                       f'its stop room; {test.top * scale:.2f} m/s still '
                                       f'measures it ({test.why_lowest})')
        for k in range(1, runs + 1):
            start, stop = place(pts, end, area, here, turning_radius, margin)
            x0, x1, y0, y1 = box(pts, start[2])
            out.runs.append(Planned(name, k, status, test.top * scale, why, start, stop,
                                    (x1 - x0, y1 - y0)))
            here = stop
    return out


@dataclass
class Watch:
    """What ends RUN ALL: each kept as the topics say, `event()` the first reason."""

    area: Area
    estop: bool = False
    locks: dict = field(default_factory=dict)    # name: True while locked
    person: str = ''      # who drove: the RC, the joystick
    pose: tuple = ()      # (x, y) map frame, base_link

    def event(self):
        """Return why RUN ALL must end now, or ''."""
        if self.estop:
            return 'the E-STOP'
        if self.person:
            return f'a person drove ({self.person})'
        locked = sorted(n for n, on in self.locks.items() if on)
        if locked:
            return 'a lock: ' + ', '.join(locked)
        if self.pose and not self.area.holds(*self.pose):
            return (f'the car left the area at ({self.pose[0]:.1f}, {self.pose[1]:.1f})')
        return ''
