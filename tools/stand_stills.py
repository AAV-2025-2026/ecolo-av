"""
The stand-stills in a drive, and which of them a stop line asked for (sim_check.py).

`sim_check.py --plan-around` (and `--low-box`) wants the car round the box without
stopping. Its goal lies past the road world's stop line (25 m, `road.lanes.yaml`, since
26 Nov), where the behaviour planner must stop the car for 2 s (`dwell`) before it goes:
those 2 s are the law, not a hesitation for the box. So each stand-still is found with
where the car stood, and one with the front bumper at a stop line of its own way counts
only for what it lasted past the line's dwell. No ROS: tested in
tools/tests/test_stand_stills.py.

```text
  speed ▲ ──╮     ╭──────────╮      ╭───
        │   ╰─────╯          ╰──────╯        a stand-still: under `still` m/s, once the
        └─────────────────────────────▶ t    car has moved (over `moving` m/s)
              at the box ?    at the line │  (front bumper within `near` m of it: less `dwell`)
```
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, List, Sequence, Tuple

STILL = 0.02        # m/s: slower than this is standing still
MOVING = 0.5        # m/s: the drive has started once the car is faster than this
# The behaviour planner's StopLineSettings (behaviour-core stop_lines.rs): standing within
# `near` m of a line serves it; a line counts only where the car runs within `max_turn` of
# its way, and within `off_path` m of it sideways.
NEAR = 1.5          # m
DWELL = 2.0         # s: the full stop the line asks for
MAX_TURN = math.pi / 4.0
OFF_PATH = 3.0      # m


@dataclass(frozen=True)
class StandStill:
    """One spell standing still: from t (s), for `seconds`, with base_link at x, y, yaw."""

    t: float
    seconds: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class StopLine:
    """A map's stop line: its middle (m) and the way its traffic drives (rad)."""

    x: float
    y: float
    heading: float


def stand_stills(track: Iterable[Sequence[float]], still: float = STILL,
                 moving: float = MOVING) -> List[StandStill]:
    """
    Return every stand-still in a track of (t, x, y, yaw, v), once the car has moved.

    A spell's length runs from its first still sample to its last, as sim_check.py always
    measured it; a spell still going at the track's end counts too.
    """
    out: List[StandStill] = []
    first = None
    last_t = None
    started = False
    for t, x, y, yaw, v in track:
        started = started or v > moving
        if started and abs(v) < still:
            if first is None:
                first = (t, x, y, yaw)
            last_t = t
        elif first is not None:
            out.append(StandStill(first[0], last_t - first[0], *first[1:]))
            first = None
    if first is not None:
        out.append(StandStill(first[0], last_t - first[0], *first[1:]))
    return out


def angle_diff(a: float, b: float) -> float:
    """Return a - b wrapped into [-pi, pi)."""
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def at_stop_line(stand: StandStill, lines: Iterable[StopLine], front: float,
                 near: float = NEAR, max_turn: float = MAX_TURN,
                 off_path: float = OFF_PATH) -> bool:
    """
    Return True if the car stood with its front bumper at a stop line of its own way.

    front: m from base_link to the front bumper. At: within `near` m of the line along
    its way (short of it or over it), within `off_path` m of its middle sideways, and the
    car facing within `max_turn` of the line's way, as the behaviour planner judges.
    """
    fx = stand.x + front * math.cos(stand.yaw)
    fy = stand.y + front * math.sin(stand.yaw)
    for line in lines:
        if abs(angle_diff(stand.yaw, line.heading)) > max_turn:
            continue
        c, s = math.cos(line.heading), math.sin(line.heading)
        dx, dy = line.x - fx, line.y - fy
        if abs(dx * c + dy * s) <= near and abs(-dx * s + dy * c) <= off_path:
            return True
    return False


def longest(track: Iterable[Sequence[float]], lines: Iterable[StopLine] = (),
            front: float = 0.0, dwell: float = DWELL) -> Tuple[float, float]:
    """
    Return the longest hesitation (s), and the longest stand-still at a stop line (s).

    A hesitation is a stand-still anywhere, but one at a stop line counts only for what it
    lasted past the `dwell` the line asks for (the behaviour planner's full stop): a car
    held at the line longer is still caught. 0.0 for none.
    """
    lines = list(lines)
    hesitation, at_line = 0.0, 0.0
    for stand in stand_stills(track):
        if at_stop_line(stand, lines, front):
            at_line = max(at_line, stand.seconds)
            hesitation = max(hesitation, stand.seconds - dwell)
        else:
            hesitation = max(hesitation, stand.seconds)
    return hesitation, at_line


def stop_lines(lanes: dict) -> List[StopLine]:
    """Return a lanes.yaml's `stops` (aav_description lane_map.py's format) as StopLines."""
    return [StopLine(float(s['x']), float(s['y']), float(s.get('heading', 0.0)))
            for s in (lanes or {}).get('stops', []) or []]
