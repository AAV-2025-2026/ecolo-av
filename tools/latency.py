"""
The latency chain's numbers (0.7, P2; tools/latency_chain.py), with no ROS.

A post appears in front of the moving car at t0 (sim time). Each stage of the stack
first shows it at some time after; the gaps between them say where the delay builds up:

    t0 ─▶ lidar ─▶ cubes ─▶ costmap ─▶ plan ─▶ steering ─▶ the car turns

Each test here takes plain numbers: points as (x, y[, z]) rows in the post's own frame
already, a path as (x, y) rows, a grid as rows of cell values.
"""

from dataclasses import dataclass, field
import math

STAGES = (
    ('lidar', 'a lidar cloud has points on it (/sensors/lidar/points)'),
    ('cubes', "the voxel map's cubes have it (/perception/voxel_map/cubes)"),
    ('costmap', 'the local costmap marks it lethal (/drivers/nav/costmap/local)'),
    ('plan', 'a plan goes round it (/plan)'),
    ('steering', "ego's steering turns (/ego/actuator_cmd)"),
    ('car', 'the car has turned 3 degrees from its heading (/vehicle/sim/truth)'),
)

NEAR = 0.6          # m: a point this close to the post's centre (flat) is on it
ABOVE = 0.3         # m: above the road (the cubes' z is a height above it)
POINTS = 5          # points on it before it counts as seen
LETHAL = 99         # an OccupancyGrid cell at least this is lethal (100)
ROUND = 0.8         # m: a plan that keeps its centre this far off goes round it
STEER = 0.08        # rad: the least steering that counts as turning
TURNED = math.radians(3.0)   # rad from its heading at t0: the car has turned


def to_frame(x, y, pose):
    """Return the map point (x, y) in the frame at `pose` (x, y, yaw in map)."""
    dx, dy = x - pose[0], y - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def turned(yaw, heading, least=TURNED):
    """Return True when `yaw` is at least `least` from `heading` (rad), either way."""
    return abs(math.remainder(yaw - heading, math.tau)) >= least


def on_post(points, post, near=NEAR, above=ABOVE, least=POINTS):
    """Return True when at least `least` of `points` (x, y, z rows) lie on the post at (x, y)."""
    count = 0
    for p in points:
        if math.hypot(p[0] - post[0], p[1] - post[1]) <= near and p[2] >= above:
            count += 1
            if count >= least:
                return True
    return False


def grid_marks(cells, width, resolution, origin, post, near=NEAR, lethal=LETHAL):
    """
    Return True when a lethal cell lies within `near` of `post`.

    `cells` is the grid's data, row by row (`width` a row), `origin` its corner (x, y) in
    the same frame as `post`, unrotated.
    """
    reach = int(math.ceil(near / resolution))
    col = int((post[0] - origin[0]) / resolution)
    row = int((post[1] - origin[1]) / resolution)
    height = len(cells) // width if width else 0
    for r in range(max(0, row - reach), min(height, row + reach + 1)):
        for c in range(max(0, col - reach), min(width, col + reach + 1)):
            cx = origin[0] + (c + 0.5) * resolution
            cy = origin[1] + (r + 0.5) * resolution
            if math.hypot(cx - post[0], cy - post[1]) <= near and cells[r * width + c] >= lethal:
                return True
    return False


def along(path, start, ahead):
    """
    Return (x, y, yaw) `ahead` m along `path` ((x, y) rows) from its point nearest `start`.

    None when the path is shorter than that from there.
    """
    if len(path) < 2:
        return None
    first = min(range(len(path)),
                key=lambda i: math.hypot(path[i][0] - start[0], path[i][1] - start[1]))
    left = ahead
    for (ax, ay), (bx, by) in zip(path[first:], path[first + 1:]):
        step = math.hypot(bx - ax, by - ay)
        if step >= left and step > 0.0:
            f = left / step
            return ax + f * (bx - ax), ay + f * (by - ay), math.atan2(by - ay, bx - ax)
        left -= step
    return None


def goes_round(path, post, clearance=ROUND):
    """Return True when a path keeps at least `clearance` from the post all along (empty: no)."""
    return bool(path) and all(math.hypot(x - post[0], y - post[1]) >= clearance
                              for x, y in path)


@dataclass
class Chain:
    """When each stage first showed the post, s of sim time after t0."""

    t0: float
    first: dict = field(default_factory=dict)

    def saw(self, stage, now):
        """Note `stage` saw it at `now`, the first time only; True if this was the first."""
        if stage in self.first or now < self.t0:
            return False
        self.first[stage] = now - self.t0
        return True

    def done(self):
        return all(name in self.first for name, _ in STAGES)

    def rows(self):
        """Return [(stage, what, s after t0 or None, s after the stage before or None)]."""
        out, before = [], 0.0
        for name, what in STAGES:
            at = self.first.get(name)
            step = None if at is None or before is None else at - before
            out.append((name, what, at, step))
            before = at if at is not None else before
        return out


def table(chain):
    """Return the chain as a Markdown table."""
    lines = ['| Stage | When it shows the post | s after t0 | s after the one before |',
             '|---|---|---:|---:|']
    for name, what, at, step in chain.rows():
        lines.append(f'| {name} | {what} | {"never" if at is None else f"{at:.2f}"} | '
                     f'{"" if step is None else f"{step:.2f}"} |')
    return '\n'.join(lines)
