"""
Watching ROS itself: one switch for a whole run (docs/designs/2026-12-21_watching-ros.md).

| Launch argument | Default | Means |
|---|---|---|
| `watch` | true (23 Dec) | every watched Rust node publishes /system/<node>/health, 1 Hz |
| `trace` | false | also writes each one's trace file (~/aav-tests/trace) |

sim.launch.py, car.launch.py and navigation.launch.py turn a switch that is on into
launch_ros's SetParameter, which sets that node parameter on every node they start, the
included files' too. A node started another way (the detector and the camera streams, as
processes; the parts keeper's parts, as their own launches) is given it by hand.

Nodes that don't know the parameter ignore it: the safety locks are not wired (the
design's W10), so they run as before. Off, nothing is set, so the run is the run it was.

`watch` is on by default since 23 Dec (the design's step 5): measured on the s-course,
3 runs each way, it costs about 2 % of one core for the whole stack (130.0 % against
132.3 %), and 65 ns a callback against a budget of 2 us. `trace` stays off.

No ROS here: the launch files build the actions.
"""

from typing import Callable, List, Mapping

# Each switch, its launch argument's description.
SWITCHES = {
    'watch': 'true: every watched Rust node (aav_watch) publishes /system/<node>/health '
             'once a second: its topics, callbacks and process. false: as before',
    'trace': "true: also writes each watched node's trace file (~/aav-tests/trace; "
             'watch-trace merge joins them for Perfetto). Turns watch on',
}
# Each switch's default: watch on since step 5's numbers (23 Dec), trace off.
DEFAULTS = {'watch': 'true', 'trace': 'false'}


def check(name: str, text: str) -> bool:
    """Return `name`:='s value, true or false; anything else is a ValueError."""
    value = str(text).strip().lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name}:={text}: true or false')
    return value == 'true'


def switches_on(get: Callable[[str], str]) -> List[str]:
    """
    Return the switches that are on, in order (watch, trace).

    get: a switch's text by name (the launch configuration; its DEFAULTS when not given).
    """
    return [name for name in SWITCHES if check(name, get(name))]


def from_configurations(configurations: Mapping[str, str]) -> List[str]:
    """Return the switches on in a launch context's launch_configurations."""
    return switches_on(lambda name: configurations.get(name, DEFAULTS[name]))


def node_parameters(on: List[str]) -> dict:
    """Return the node parameters for a node started outside SetParameter's reach."""
    return dict.fromkeys(on, True)


def ros_args(on: List[str]) -> List[str]:
    """Return `-p <switch>:=true` for each switch on, for a process's --ros-args."""
    return [arg for name in on for arg in ('-p', f'{name}:=true')]


def keeper_entries(slots: List[str], on: List[str]) -> List[str]:
    """
    Return the parts keeper's extra entries: each held slot's launch, every switch's value.

    Every switch, off ones too: a part's own launch reads DEFAULTS when not told, and
    `watch` is on by default, so `watch:=false` must reach it in words.
    """
    return [f'{slot} {name}:={"true" if name in on else "false"}'
            for slot in slots for name in SWITCHES]
