"""
The car file: a car's name, colour, kind, and its slots, each with the part in it.

No ROS (only config_path() asks ament_index where the installed files are). The design:
docs/designs/2026-12-03_digital-twin.md, section 4 and step 2.

    config/cars/virtual.yaml ──▶ load ──▶ arguments() ──▶ {'tracker': 'mppi_lag',
                                                            'gps_part': 'real', ...}
                                                              │
    typed by hand ───────────────────────────────────────────┤ which wins, highest first:
    setup:= (setups.py) ─────────────────────────────────────┤ typed > car file > setup
    stack:= (stacks.py) ─────────────────────────────────────┘ > stack

A slot is one job with one part at a time (follower, gps, localization...). Each slot
names the launch switch it sets (`switch:`), the part in it (`part:`), the parts it may
take (`allowed:`), and, where a part's switch value is not its own name, the value
(`values:`, such as localization's gps_ekf: ndt_ekf:=false). `launch:` is the part's own
launch file (`<package>/<file>.launch.py`), which today's launches include, so the
parts keeper (step 3) can start a slot alone. `stands: true` marks a slot that may carry
STANDS data (step 6), on a real car only.

A car file may only set a switch the launch declares empty ("not given"), so one typed by
hand is never mistaken for one not given: sim.launch.py's stack and set-up switches and
its gps_part; car.launch.py's CAR_FALLBACK. The defaults stay in those launches and in
stacks.yaml: the default car files only name them (test_car_file.py checks they agree).

A slot may never be a safety lock (the sensor mux, the output mux, the watchdog, the
e-stop, the spine), nor set a lock's switch: such a file is refused.
"""

from __future__ import annotations

import os
import re
from typing import Dict, List, Mapping, Optional

from aav_description import cars
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE_DIR = os.path.join(HERE, '..', 'config', 'cars')
CHOSEN = ''        # a switch's declared default: "not given by hand"
# The default car file of each kind: the car files that give exactly today's defaults.
DEFAULT_FILES = {cars.REAL: 'real.yaml', cars.VIRTUAL: 'virtual.yaml'}
# The safety locks (the design's Glossary): never a slot.
LOCKS = ('sensor_mux', 'output_mux', 'watchdog', 'estop', 'spine_bridge')
# The switches that turn a lock off or change it: never a slot's switch.
LOCK_SWITCHES = LOCKS + ('geofence', 'stands', 'sensor_lock', 'geofence_lock', 'watch_hud',
                         'io_mux_impl', 'watchdog_impl', 'geofence_impl')
SLOT_KEYS = ('part', 'allowed', 'switch', 'values', 'launch', 'topics', 'ready_topic',
             'stands')
LAUNCH = re.compile(r'[a-z][a-z0-9_]*/[a-z][a-z0-9_]*\.launch\.py')


def config_path(name: str) -> str:
    """Return where config/cars/<name> is: installed (ament_index), else the source tree's."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('aav_description'), 'config',
                            'cars', name)
    except (ImportError, LookupError):
        return os.path.normpath(os.path.join(SOURCE_DIR, name))


def default_path(kind: str) -> str:
    """Return the default car file of `kind` (real or virtual)."""
    return config_path(DEFAULT_FILES[kind])


def _text_list(value, what: str) -> List[str]:
    if not isinstance(value, list) or not value or not all(
            isinstance(v, str) and v.strip() for v in value):
        raise ValueError(f"{what}: a list of names (quote 'on', 'off', 'true', 'false')")
    return [v.strip() for v in value]


def check_slot(name: str, spec, kind: str, where: str = 'the car file') -> Dict:
    """Return the slot `name` checked and filled in; ValueError says what is wrong."""
    what = f'{where}: slot {name}'
    if name in LOCKS:
        raise ValueError(f'{what}: {name} is a safety lock, never a slot')
    if not isinstance(spec, dict):
        raise ValueError(f'{what}: not a map (part, allowed, switch, topics...)')
    unknown = sorted(set(spec) - set(SLOT_KEYS))
    if unknown:
        raise ValueError(f'{what}: unknown {", ".join(unknown)} (use {", ".join(SLOT_KEYS)})')
    switch = spec.get('switch')
    if not isinstance(switch, str) or not switch.strip():
        raise ValueError(f'{what}: no switch (the launch switch it sets)')
    switch = switch.strip()
    if switch in LOCK_SWITCHES:
        raise ValueError(f'{what}: switch {switch} belongs to a safety lock, never a slot')
    allowed = _text_list(spec.get('allowed'), f'{what}: allowed')
    part = spec.get('part')
    if not isinstance(part, str) or part.strip() not in allowed:
        raise ValueError(f"{what}: part '{part}' is not one of {', '.join(allowed)}")
    values = spec.get('values') or {}
    if not isinstance(values, dict) or any(str(p) not in allowed for p in values):
        raise ValueError(f'{what}: values maps only allowed parts to their switch value')
    launch = spec.get('launch')
    if launch is not None and not (isinstance(launch, str) and LAUNCH.fullmatch(launch)):
        raise ValueError(f"{what}: launch '{launch}' is not <package>/<file>.launch.py")
    if launch is None and kind == cars.VIRTUAL:
        raise ValueError(f'{what}: a virtual car names its part launch file (launch:)')
    topics = _text_list(spec.get('topics'), f'{what}: topics')
    if not all(t.startswith('/') for t in topics):
        raise ValueError(f'{what}: topics are full names (/sensors/gps/fix)')
    ready = spec.get('ready_topic')
    if ready is not None and ready not in topics:
        raise ValueError(f'{what}: ready_topic {ready} is not one of its topics')
    stands = spec.get('stands', False)
    if not isinstance(stands, bool):
        raise ValueError(f'{what}: stands is true or false')
    if stands and kind != cars.REAL:
        raise ValueError(f'{what}: stands: true only on a real car')
    return {'part': part.strip(), 'allowed': allowed, 'switch': switch,
            'values': {str(p): str(v) for p, v in values.items()},
            'launch': launch or '', 'topics': topics, 'ready_topic': ready or '',
            'stands': stands}


def parse(text: str, where: str = 'the car file') -> Dict:
    """
    Return the car file: who the car is (cars.parse) and its checked slots.

    A file with no slots (step 1's) is a car with none: it sets no switch.
    """
    car = dict(cars.parse(text, where))
    data = yaml.safe_load(text) or {}
    slots = data.get('slots') or {}
    if not isinstance(slots, dict):
        raise ValueError(f'{where}: slots is a map of slot names')
    car['slots'] = {str(name): check_slot(str(name), spec, car['kind'], where)
                    for name, spec in slots.items()}
    owners: Dict[str, str] = {}
    for name, slot in car['slots'].items():
        if slot['switch'] in owners:
            raise ValueError(f"{where}: slots {owners[slot['switch']]} and {name} both set "
                             f"{slot['switch']}:=")
        owners[slot['switch']] = name
    return car


def load(path: str) -> Dict:
    """Return the car file at `path` (parse())."""
    with open(path) as f:
        return parse(f.read(), path)


def value(slot: Mapping, part: Optional[str] = None) -> str:
    """Return the switch's value for `part` (the slot's own part when not given)."""
    part = slot['part'] if part is None else part
    if part not in slot['allowed']:
        raise ValueError(f"part '{part}' is not one of {', '.join(slot['allowed'])}")
    return slot['values'].get(part, part)


def arguments(car: Mapping) -> Dict[str, str]:
    """Return the launch switches the car file's slots set: {switch: value}."""
    return {slot['switch']: value(slot) for slot in car['slots'].values()}


def stands_topics(car: Mapping) -> List[str]:
    """Return the topics of the slots marked stands: true (the output mux's, step 6)."""
    return [t for slot in car['slots'].values() if slot['stands'] for t in slot['topics']]


def check_switches(args: Mapping[str, str], settable, launch_file: str) -> None:
    """Raise ValueError if a car file sets a switch `launch_file` doesn't leave to it."""
    stray = sorted(set(args) - set(settable))
    if stray:
        raise ValueError(f'the car file sets {", ".join(s + ":=" for s in stray)}, which '
                         f'{launch_file} does not take from a car file (it takes '
                         f'{", ".join(sorted(settable))})')


def layered(name: str, *layers: Mapping[str, str], fallback: str = CHOSEN) -> str:
    """
    Return `name`'s value from the first layer that gives one, else `fallback`.

    Each layer maps a switch to its value; an empty one (CHOSEN) or a missing one is
    "not given". Highest first: typed, car file, set-up, stack.
    """
    for layer in layers:
        given = str(layer.get(name, CHOSEN)).strip()
        if given != CHOSEN:
            return given
    return fallback


def resolve(typed: Mapping[str, str], car: Mapping[str, str],
            fallback: Mapping[str, str]) -> Dict[str, str]:
    """Return each of `fallback`'s switches: typed, else the car file's, else its fallback."""
    return {name: layered(name, typed, car, fallback=str(default))
            for name, default in fallback.items()}


def describe(car: Mapping) -> str:
    """Return one line for the log: "car 'mppi-1': follower mppi_lag, gps real..."."""
    slots = ', '.join(f"{name} {slot['part']}" for name, slot in car['slots'].items())
    return f"car '{car['name']}' ({car['kind']}): {slots or 'no slots'}"


# The parts keeper (step 3, sim.launch.py keeper:=true). The launches that include a part's
# launch file take keeper_slots:=<slot>,<slot>: a slot named there is left out, and its
# arguments are kept for the keeper, which starts the part itself (its own process group,
# so it can swap it). The slots a virtual car's keeper may hold: those whose part launch
# reads the switch as the car file gives it. Localization is not one: sim.launch.py
# resolves its auto against the world's map, and NDT runs beside it.
KEEPER_SLOTS = ('gps', 'follower')
KEEPER_SWITCH = 'keeper_slots'


def keeper_slots(text: str) -> List[str]:
    """Return keeper_slots:='s slot names (comma separated)."""
    return [s.strip() for s in str(text).split(',') if s.strip()]


def left_to_keeper(slot: str, text: str) -> bool:
    """Return whether keeper_slots:= (`text`) leaves `slot` to the parts keeper."""
    return slot in keeper_slots(text)


def keeper_key(slot: str) -> str:
    """Return the launch configuration that carries `slot`'s arguments to the keeper."""
    return f'keeper_part_{slot}'


def keeper_text(arguments: Mapping[str, str]) -> str:
    """Return a part launch's arguments as one text: name:=value, one a line."""
    for name, value in arguments.items():
        if '\n' in str(value):
            raise ValueError(f'{name}:= has a line break, which the keeper cannot pass on')
    return '\n'.join(f'{name}:={value}' for name, value in arguments.items())


def keeper_entries(slot: str, text: str) -> List[str]:
    """Return the keeper's `arguments` entries for `slot`: "<slot> <name>:=<value>"."""
    return [f'{slot} {line}' for line in str(text).splitlines() if line.strip()]
