"""
Who's who: which ROS domain each kind of car may use, and what a car file says it is.

No ROS. docs/designs/2026-12-03_digital-twin.md, sections 2 and 3: every car (the real
car, or a virtual car on a laptop) is one stack in its own ROS domain.

| Domain | Who | Why |
|---|---|---|
| 42 | the real car | the runbooks, doctor and car-screens use it |
| 61-80 | virtual cars | inside "0-101 is safe on Linux", away from 42 |
| 150-230 | tests | free_domain (aav_io_mux domains.py); Fast DDS breaks above 232 |

car.launch.py and sim.launch.py, given car_file:=, check the domain with check_domain()
before anything starts, then ask the domain who is there (domains.car_on) and refuse
with taken() when another car already is.

Step 1 reads only who the car is (name, colour, kind); the slots and parts come in
step 2 (car_file.py).
"""

from __future__ import annotations

import re
from typing import Dict

import yaml

REAL = 'real'
VIRTUAL = 'virtual'
# The domains each kind may use: everything else is refused.
DOMAINS = {REAL: range(42, 43), VIRTUAL: range(61, 81)}
# Tests pick from here (domains.free_domain): never a car's.
TEST_DOMAINS = range(150, 231)
COLOUR = re.compile(r'#[0-9a-fA-F]{6}')
# CarInfo.msg's kind, by name.
KIND_CODES = {REAL: 0, VIRTUAL: 1}


def describe(kind: str) -> str:
    """Return the domains `kind` may use, in words: '42' or '61-80'."""
    allowed = DOMAINS[kind]
    first, last = allowed[0], allowed[-1]
    return str(first) if first == last else f'{first}-{last}'


def check_domain(kind: str, domain: int, name: str = '') -> int:
    """Return `domain` if a car of `kind` may use it; else raise ValueError, saying why."""
    if kind not in DOMAINS:
        raise ValueError(f"car kind '{kind}': pick {REAL} or {VIRTUAL}")
    if domain not in DOMAINS[kind]:
        who = f"car '{name}'" if name else 'this car'
        raise ValueError(f'{who} is {kind}: a {kind} car runs only on ROS domain '
                         f'{describe(kind)}, not {domain} (export ROS_DOMAIN_ID='
                         f'{DOMAINS[kind][0]})')
    return domain


def taken(domain: int, other: str) -> str:
    """Return the refusal when another car already runs on `domain`."""
    return f"domain {domain} already has car '{other}'"


def domain_from_env(environ) -> int:
    """Return ROS_DOMAIN_ID from `environ` (ROS's default, 0, when unset or empty)."""
    text = environ.get('ROS_DOMAIN_ID', '').strip()
    if not text:
        return 0
    try:
        return int(text)
    except ValueError:
        raise ValueError(f'ROS_DOMAIN_ID={text}: not a number') from None


def parse(text: str, where: str = 'the car file') -> Dict[str, str]:
    """
    Return who a car file says the car is: its name, colour and kind.

    Raise ValueError, naming `where`, when one is missing or wrong.
    """
    data = yaml.safe_load(text) or {}
    if not isinstance(data, dict):
        raise ValueError(f'{where}: not a car file (a YAML map with name, colour and kind)')
    car = {}
    for key in ('name', 'colour', 'kind'):
        value = data.get(key)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{where}: no {key}')
        car[key] = value.strip()
    if not COLOUR.fullmatch(car['colour']):
        raise ValueError(f"{where}: colour '{car['colour']}' is not #rrggbb")
    if car['kind'] not in DOMAINS:
        raise ValueError(f"{where}: kind '{car['kind']}': pick {REAL} or {VIRTUAL}")
    return car


def load(path: str) -> Dict[str, str]:
    """Return who the car file at `path` says the car is (parse())."""
    with open(path) as f:
        return parse(f.read(), path)


def check_start(path: str, kind: str, domain: int, holder=None) -> Dict[str, str]:
    """
    Return who the car file at `path` says the car is, if it may start here; else raise.

    `kind` is what the launch starts (car.launch.py: real; sim.launch.py: virtual). The
    car file must say the same, and `domain` must be one that kind may use. `holder`,
    given, is asked who already holds the domain (aav_io_mux domains.car_on: a name, or
    None when nobody is there); anyone there and the start is refused.
    """
    car = load(path)
    if car['kind'] != kind:
        raise ValueError(f"{path}: car '{car['name']}' is {car['kind']}, but this launch "
                         f'starts a {kind} car')
    check_domain(kind, domain, car['name'])
    if holder is not None:
        other = holder(domain)
        if other is not None:
            raise ValueError(taken(domain, other))
    return car
