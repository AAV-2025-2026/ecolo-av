"""
No Rust node drops an rclrs handle it still needs: a new one can't be added.

docs/rclrs-upstream.md, issue 720.

In rclrs 0.8 a subscription, service, client, timer or parameter lives only as long as
the handle its `create_*` or `declare_parameter` call returns. Drop the handle and the
entity is gone, with nothing in the log:

- `node.create_subscription(...)?;` subscribes, then unsubscribes at once;
- `node.declare_parameter(name).default(d).read_only()?.get()` reads the value, then
  undeclares the parameter: the node runs with the right value, but `ros2 param get`
  and `ros2 param list` no longer see it.

The first is in none of our nodes. The second is, in the files in `KNOWN` below (each
with its count): until they keep their handles, these checks only stop it spreading.
When you fix a file, lower its count or remove it.
"""

from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]

# A parameter read and dropped in the same expression: `...read_only()?.get()`.
CHAINED = re.compile(
    r'declare_parameter\b[^;{}]*?\.(?:read_only|mandatory|optional)\(\)\s*\?\s*\.get\(\)',
    re.S)
# Or kept in a name only to be read on the next line: `let p = ...; Ok(p.get())`.
READ_ONCE = re.compile(
    r'let\s+(\w+)\s*=\s*[^;]*?declare_parameter\b[^;]*;\s*Ok\(\s*\1\.get\(\)', re.S)
# An entity made as a statement of its own, its handle never bound.
DROPPED = re.compile(
    r'(?:^|;)\s*(?:let\s+_\s*=\s*)?[\w.]+\s*\.\s*create_(?:subscription|service|client|'
    r'timer_repeating|timer_oneshot|timer_inert|action_server|action_client|'
    r'dynamic_subscription)\b[^;{]*\)\s*\?\s*;', re.M)

# The parameters each file reads and drops today (21 Dec).
KNOWN = {
    'ros/bringup/aav_parts/crates/parts-node/src/bin/car_announcer.rs': 2,
    'ros/bringup/aav_parts/crates/parts-node/src/bin/parts_keeper.rs': 2,
    'ros/bringup/aav_run_info/crates/run-info-node/src/main.rs': 3,
    'ros/plan/aav_costmap/crates/costmap-node/src/map_server.rs': 1,
    'ros/pose/aav_pose_check/crates/pose-check-node/src/main.rs': 2,
    'ros/safety/aav_stop_zone/crates/stop-zone-node/src/main.rs': 1,
    'ros/sim/aav_peer/crates/peer-node/src/bin/crowd.rs': 3,
    'ros/sim/aav_peer/crates/peer-node/src/bin/virtual_things.rs': 2,
    'ros/sim/aav_spine_sim/crates/spine-sim/src/main.rs': 4,
    'ros/sim/aav_spine_sim/crates/spine-sim/src/rc_pad.rs': 1,
    'ros/sim/aav_spine_sim/crates/spine-sim/src/virtual_esp32.rs': 4,
}


def sources():
    """Return each Rust source under ros/ with its text (build output left out)."""
    return [(path.relative_to(ROOT).as_posix(), path.read_text(errors='replace'))
            for path in sorted((ROOT / 'ros').rglob('*.rs'))
            if 'target' not in path.parts]


def test_no_entity_is_made_and_dropped():
    # A statement that goes on into `.collect()` keeps what it made (detector-node).
    found = [f'{name}:{text[:m.start()].count(chr(10)) + 1}'
             for name, text in sources() for m in DROPPED.finditer(text)
             if '.collect' not in m.group(0)]
    assert not found, f'keep the handle while the node spins: {found}'


def test_no_new_parameter_is_read_and_dropped():
    counts = {}
    for name, text in sources():
        n = len(CHAINED.findall(text)) + len(READ_ONCE.findall(text))
        if n:
            counts[name] = n
    more = {name: n for name, n in counts.items() if n > KNOWN.get(name, 0)}
    assert not more, (
        f'parameters dropped right after reading, so `ros2 param` no longer sees them: '
        f'{more}. Keep each handle while the node spins (see this test\'s docstring)')
    fewer = {name: counts.get(name, 0) for name, n in KNOWN.items()
             if counts.get(name, 0) < n}
    assert not fewer, f'fixed, well done: lower these in KNOWN: {fewer}'
