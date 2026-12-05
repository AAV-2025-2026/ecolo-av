#!/usr/bin/env python3
"""
Start virtual cars side by side: one whole car per follower (the digital twin, step 5).

Each car runs in its own ROS domain on this computer, all on one campus.

    pixi run virtualcars mppi_lag mpc_lag_rs              # two cars, the campus
    pixi run virtualcars mppi_lag mpc_lag_rs --no-cameras # no cameras: lighter
    pixi run virtualcars mppi_lag mpc_lag_rs spot:=p4     # name:=value goes to every car
    pixi run virtualcars mppi_lag mpc_lag_rs --goal 87.7,-72.6,-1.18  # a spot each, once

Each car is `sim.launch.py setup:=car` with:

| | car 1 | car 2 | car n |
|---|---|---|---|
| ROS domain | the first free of 61-80 (`free_domain`) | the next free | ... |
| car file | `<follower>-1`, its own colour, its follower | `<follower>-2` | ... |
| web page | 127.0.0.1:8781 | 8782 | 8780 + n |
| ESP32 stand-in's page | 8767 | 8768 | 8766 + n |
| start | the world's start | `--gap` m (5) to the left of it | n - 1 gaps |
| goal (`--goal`) | the goal | 10 m on along its heading | n - 1 spots on |

Every car runs at real time with camera lockstep off (`real_time_factor:=1.0`,
`camera_lockstep:=false`: docs/designs/2026-12-03_digital-twin.md, section 2) and a 200 Hz
clock (`clock_hz:=200`; the single car keeps 1000), through
`tools/ros.sh --local`, so it never reaches a real car. Watch them with `pixi run world`:
it puts each car's body into the others' Ravensim. Ctrl-C stops every car (by its own
process group). Each car's log is in the folder it prints.

`--goal X,Y[,YAW]` (map frame) gives every car its own spot there once: the first the goal,
each next one 10 m on along YAW (one goal can't hold two cars), each when it is ready
(`tools/virtual_goal.py`: its frames, the sensor watchdog, the navigator, and the other cars'
bodies placed by `pixi run world`, for 5 s); each car's answer is printed and kept in
`<car>-goal.log`. Start the world sim once the cars print "started": a node on a car's
domain before its launch's check makes it refuse the domain.

Measured on an M4 Max (one car, standing): 6.3 cores with cameras and 3.8-4.0 without
on the 1 kHz clock (3 Dec); 2.8 cores and 3.5 GB with cameras, 1.5 cores and 2.3 GB with
--no-cameras on the 200 Hz one (4 Dec). Two cars with cameras and the world sim fit.
"""

import argparse
from dataclasses import dataclass
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
CAR_FILE = ROOT / 'ros/bringup/aav_description/config/cars/virtual.yaml'
FIRST, LAST = 61, 80          # the virtual cars' domains (design section 2)
WEB_PORT = 8780               # the single virtual car's page; car n gets 8780 + n
ESP32_PORT = 8766             # the ESP32 stand-in's page; car n gets 8766 + n
# /clock a second: every node on sim time wakes for each one, so 1000 (the single car's)
# cost a virtual car most of its CPU; 200 steps its timers (100 Hz at most) in 5 ms.
CLOCK_HZ = 200
MOST = 4                      # the design's limit: the laptop's CPU (Risks)
# Distinct colours (Sasha Trubetskoy's list), one per car, in order.
COLOURS = ['#3cb44b', '#e6194b', '#4363d8', '#f58231', '#911eb4', '#42d4f4', '#f032e6',
           '#bfef45', '#469990', '#9a6324']


@dataclass(frozen=True)
class Car:
    """One virtual car to start."""

    number: int
    follower: str
    domain: int
    name: str
    colour: str
    web_port: int
    esp32_port: int
    start: tuple    # (x, y, yaw) or None: the world's own start


def pick_domains(count, free, taken=()):
    """Return `count` domains from 61-80, lowest first, each one `free(domain)` says is."""
    domains = []
    for domain in range(FIRST, LAST + 1):
        if len(domains) == count:
            break
        if domain not in taken and free(domain):
            domains.append(domain)
    if len(domains) < count:
        raise RuntimeError(f'only {len(domains)} free domains in {FIRST}-{LAST}, '
                           f'{count} cars asked for')
    return domains


GAP = 5.0    # m between the cars' starts, side by side
SPOT = 10.0  # m between the cars' goals, one behind the other along the goal's heading


def start_of(base, number, gap):
    """Return car `number`'s start: `base` for the first, then `gap` m to its left each."""
    if number == 1 or base is None:
        return None
    x, y, yaw = base
    side = gap * (number - 1)
    return (x - side * math.sin(yaw), y + side * math.cos(yaw), yaw)


def plan(followers, domains, allowed, base=None, gap=GAP):
    """Return the cars: one per follower, each refused unless the car file allows it."""
    if not followers:
        raise ValueError('give at least one follower, such as mppi_lag mpc_lag_rs')
    if len(followers) > MOST:
        raise ValueError(f"at most {MOST} virtual cars on one laptop (the design's limit)")
    for follower in followers:
        if follower not in allowed:
            raise ValueError(f'{follower}: the car file allows {", ".join(allowed)}')
    cars = []
    for number, (follower, domain) in enumerate(zip(followers, domains, strict=True), 1):
        if not FIRST <= domain <= LAST:
            raise ValueError(f'domain {domain}: a virtual car only uses {FIRST}-{LAST}')
        cars.append(Car(number=number, follower=follower, domain=domain,
                        name=f'{follower}-{number}', colour=COLOURS[number - 1],
                        web_port=WEB_PORT + number, esp32_port=ESP32_PORT + number,
                        start=start_of(base, number, gap)))
    return cars


def car_file_text(template, car):
    """Return the car's own car file: the virtual one with its name, colour and follower."""
    data = yaml.safe_load(template)
    data['name'] = car.name
    data['colour'] = car.colour
    data['slots']['follower']['part'] = car.follower
    head = (f'# {car.name}: made by tools/virtual_cars.py from {CAR_FILE.name} '
            f'(domain {car.domain}).\n')
    return head + yaml.safe_dump(data, sort_keys=False)


def command(car, car_file, world, cameras, extra):
    """Return the command that starts one car, through tools/ros.sh --local."""
    cmd = ['tools/ros.sh', '--local', 'ros2', 'launch', 'aav_bringup', 'sim.launch.py',
           'setup:=car', f'car_file:={car_file}', f'world:={world}',
           f'web_port:={car.web_port}', f'esp32_status_port:={car.esp32_port}',
           'camera_lockstep:=false', 'real_time_factor:=1.0', f'clock_hz:={CLOCK_HZ}']
    if not cameras:
        cmd += ['cameras:=false', 'perception:=false']
    if car.start is not None:
        x, y, yaw = car.start
        cmd += [f'start_x:={x:.3f}', f'start_y:={y:.3f}', f'start_yaw:={yaw:.4f}']
    return cmd + list(extra)


def parse_goal(text):
    """Return the goal (x, y, yaw) from 'X,Y' or 'X,Y,YAW' (m, m, rad; map frame)."""
    parts = [float(p) for p in text.split(',')]
    if len(parts) not in (2, 3):
        raise ValueError(f'--goal {text}: give X,Y or X,Y,YAW')
    return (parts[0], parts[1], parts[2] if len(parts) == 3 else 0.0)


def goal_of(goal, number, spot=SPOT):
    """
    Return car `number`'s own goal: `goal` for the first, then `spot` m on along its heading.

    One goal for every car can't be reached by all: the first parks on it, and the next
    planned to it until it gave up (4 Dec: MPPI, "no path (207)" for a minute). So each
    car gets its own spot, one behind the other on the same road.
    """
    x, y, yaw = goal
    on = spot * (number - 1)
    return (x + on * math.cos(yaw), y + on * math.sin(yaw), yaw)


def goal_command(goal, others=0):
    """
    Return the command that gives one car (its domain in the environment) the goal once.

    `others`: the other cars' bodies it waits to see placed (the world sim's) first.
    """
    x, y, yaw = goal
    return [sys.executable, str(ROOT / 'tools/virtual_goal.py'), f'{x}', f'{y}', f'{yaw}',
            '--others', str(others)]


def launched(log_text):
    """
    Return True once a car's launch has passed its domain check and started its nodes.

    The check (car_on) refuses a domain where any other node runs: a goal sender started
    beside the launch made both cars refuse their domains (4 Dec). So is the world sim.
    """
    return 'process started with pid' in log_text


def start_sender(car, goal, folder, others):
    """Start the car's goal sender (virtual_goal.py) on its domain; return the process."""
    out = (folder / f'{car.name}-goal.log').open('w')
    env = dict(os.environ, ROS_DOMAIN_ID=str(car.domain))
    print(f'virtualcars: {car.name} started; it gets the goal {goal[:2]} once it is ready '
          f'({out.name})')
    return subprocess.Popen(goal_command(goal, others), cwd=ROOT, env=env, start_new_session=True,
                            stdout=out, stderr=subprocess.STDOUT)


def world_start(world, extra):
    """Return the world's own start (x, y, yaw), as sim.launch.py picks it; None if unknown."""
    sys.path.insert(0, str(ROOT / 'ros/sim/aav_sim_models'))
    from aav_sim_models import worlds
    given = dict(a.split(':=', 1) for a in extra)
    if 'start_x' in given or 'start_y' in given:
        return (float(given.get('start_x', 0.0)), float(given.get('start_y', 0.0)),
                float(given.get('start_yaw', 0.0)))
    if world != worlds.CAMPUS:
        return (0.0, 0.0, 0.0)
    place = ROOT / worlds.CAMPUS_PLACE
    if not place.exists():
        return None
    # The car's set-up's spot (setups.py), unless one is given.
    spot = given.get('spot', 'edc')
    return worlds.campus_spot(spot, place.read_text())


def stop(processes):
    """
    Stop every car by its own process group: SIGINT, then SIGTERM, then SIGKILL.

    A second Ctrl-C or a SIGTERM while it stops is ignored: each car is in its own session,
    so this program dying first would leave the cars running.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    for sig, wait in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        alive = [p for p in processes if group_alive(p)]
        if not alive:
            return
        for p in alive:
            try:
                os.killpg(p.pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        end = time.monotonic() + wait
        while time.monotonic() < end and any(group_alive(p) for p in alive):
            time.sleep(0.2)


def group_alive(process):
    """
    Whether anything in the process's group still runs: the launch, or a node it started.

    A launch can end before its nodes do; a node left behind holds the car's domain.
    """
    process.poll()  # reap the leader, so a finished launch doesn't count
    try:
        os.killpg(process.pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def main(argv=None):
    # A line at a time, also into a pipe or a file: its progress is read as it runs.
    sys.stdout.reconfigure(line_buffering=True)
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('followers', nargs='+',
                        help='one per car: a follower the car file allows (mppi_lag, mpc_lag_rs)'
                             '; name:=value goes to every car')
    parser.add_argument('--world', default='campus', help='the world (campus)')
    parser.add_argument('--no-cameras', action='store_true',
                        help='no cameras (and no detector): about a third less CPU')
    parser.add_argument('--gap', type=float, default=GAP,
                        help="m between the cars' starts, to the left (5)")
    parser.add_argument('--goal', type=parse_goal, metavar='X,Y[,YAW]',
                        help='the goal (map frame): the first car to it, each next 10 m on '
                             'along YAW; each once, when it is ready')
    # Followers, options and name:=value in any order.
    args = parser.parse_intermixed_args(argv)

    def interrupted(signum, frame):
        raise KeyboardInterrupt

    # A SIGTERM (a terminal closing, a test's runner) stops the cars as Ctrl-C does.
    signal.signal(signal.SIGTERM, interrupted)
    extra = [f for f in args.followers if ':=' in f]
    followers = [f for f in args.followers if ':=' not in f]
    template = CAR_FILE.read_text()
    allowed = yaml.safe_load(template)['slots']['follower']['allowed']

    try:
        # Refused before any domain is looked at.
        plan(followers, list(range(FIRST, FIRST + len(followers))), allowed)
    except ValueError as e:
        sys.exit(f'virtualcars: {e}')
    from aav_io_mux.domains import free_domain

    def free(domain):
        try:
            free_domain(domain, domain)
            return True
        except RuntimeError:
            return False

    try:
        print(f'virtualcars: looking for {len(followers)} free domains in {FIRST}-{LAST}...')
        domains = pick_domains(len(followers), free)
        cars = plan(followers, domains, allowed, world_start(args.world, extra), args.gap)
    except (ValueError, RuntimeError) as e:
        sys.exit(f'virtualcars: {e}')

    folder = Path(tempfile.mkdtemp(prefix='aav-virtualcars-'))
    processes, senders = [], {}
    try:
        for car in cars:
            car_file = folder / f'{car.name}.yaml'
            car_file.write_text(car_file_text(template, car))
            log = folder / f'{car.name}.log'
            env = dict(os.environ, ROS_DOMAIN_ID=str(car.domain))
            cmd = command(car, car_file, args.world, not args.no_cameras, extra)
            processes.append(subprocess.Popen(cmd, cwd=ROOT, env=env, start_new_session=True,
                                              stdout=log.open('w'), stderr=subprocess.STDOUT))
            where = 'the start' if car.start is None else \
                f'x {car.start[0]:.1f} y {car.start[1]:.1f}'
            print(f'virtualcars: {car.name} on domain {car.domain}, {car.colour}, '
                  f'http://127.0.0.1:{car.web_port}, at {where}; log {log}')
        print('virtualcars: watch them with pixi run world once each has started; '
              'Ctrl-C stops them all')
        senders, told = {}, set()
        while all(p.poll() is None for p in processes):
            time.sleep(1.0)
            for car in cars if args.goal else ():
                log = (folder / f'{car.name}.log')
                if car.name not in senders and launched(log.read_text(errors='replace')):
                    senders[car.name] = start_sender(car, goal_of(args.goal, car.number),
                                                     folder, len(cars) - 1)
                sender = senders.get(car.name)
                if sender is not None and sender.poll() is not None and car.name not in told:
                    told.add(car.name)
                    last = (folder / f'{car.name}-goal.log').read_text().strip().splitlines()
                    print(f'virtualcars: {car.name}: {last[-1] if last else "no answer"}')
        gone = [c.name for c, p in zip(cars, processes) if p.poll() is not None]
        print(f'virtualcars: {", ".join(gone)} stopped: stopping the rest (logs in {folder})')
    except KeyboardInterrupt:
        print('virtualcars: Ctrl-C: stopping every car')
    finally:
        stop(list(senders.values()) + processes)
    return 0


if __name__ == '__main__':
    sys.exit(main())
