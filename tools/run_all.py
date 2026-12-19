#!/usr/bin/env python3
"""
RUN ALL on a virtual car whose numbers are hidden (Places as the home, step 5b).

Ravensim plays "the real car" with its own actuator numbers (sim.launch.py actuators:=), the
scripted driver runs the place's tests three times, each run recorded, and car-fit's
checks must find the hidden numbers from the bags alone.

    pixi run run-all                                   steering: lag 0.30 s, dead time 0.06 s
    pixi run run-all --hidden steer_lag=0.2,steer_dead_time=0.1 --keep

It starts its own Ravensim on a free ROS domain, this computer only (tools/ros.sh --local),
and stops it by its process group. car-fit's --take writes into a COPY of vehicle.yaml
(in the run's folder), never the repository's: that is the real car's, through its own RUN
ALL. Prints the checks and how close the fit came.
"""

import argparse
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent.parent
VEHICLE = ROOT / 'ros/bringup/aav_description/config/vehicle.yaml'
CAR_FIT = ROOT / 'ros/bringup/aav_description/car-fit/Cargo.toml'
# The hall's steering test: speed 1 m/s, then held curvatures (1/m), each this long.
CURVES = [0.15, -0.10, 0.20, -0.20, 0.05]
HOLD = 3.0


def say(text):
    print(f'run_all ({time.strftime("%H:%M:%S")}): {text}', flush=True)


def group(cmd, log, env):
    """Start cmd in its own process group, its output into log."""
    return subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)


def stop(p, sig=signal.SIGINT, wait=20):
    """Signal p's process group; wait for it, then kill it."""
    if p.poll() is not None:
        return
    try:
        os.killpg(p.pid, sig)
        p.wait(wait)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def ros(args, env, timeout=60):
    """One ros2 command, this computer only; its output."""
    out = subprocess.run(['tools/ros.sh', '--local', 'ros2', *args], cwd=ROOT, env=env,
                         capture_output=True, text=True, timeout=timeout)
    return out.stdout + out.stderr


def goal(curvature):
    return ('{target_speed: 1.0, acceleration: 0.5, deceleration: 1.0, '
            f'hold_time: {HOLD}, curvature: {curvature}}}')


def one_run(k, out, env):
    """One run of the steering test, recorded: its bag folder."""
    name = f'run-all-steer-{k}'
    with (out / f'record-{k}.log').open('w') as log:
        rec = group(['tools/record.sh', name], log, env)
    time.sleep(4.0)
    for c in CURVES:
        text = ros(['action', 'send_goal', '/scripted_drive',
                    'aav_interfaces/action/ScriptedDrive', goal(c)], env, timeout=90)
        last = text.strip().splitlines()[-1][:80] if text.strip() else '?'
        say(f'run {k}, curvature {c}: ' + ('done' if 'SUCCEEDED' in text else 'ended: ' + last))
    time.sleep(1.0)
    stop(rec)
    bags = sorted(ROOT.glob(f'bags/*_{name}'))
    if not bags:
        sys.exit(f'run {k}: no bag')
    return bags[-1]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--hidden', default='steer_lag=0.3,steer_dead_time=0.06',
                        help="the virtual car's own numbers (sim.launch.py actuators:=)")
    parser.add_argument('--domain', type=int, default=171, help='its ROS domain (<= 232)')
    parser.add_argument('--keep', action='store_true', help='keep the bags')
    args = parser.parse_args(argv)
    hidden = {k: float(v) for k, v in (p.split('=') for p in args.hidden.split(','))}
    out = ROOT / 'bags' / f'{time.strftime("%Y-%m-%d_%H%M%S")}_run-all'
    out.mkdir(parents=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    say(f'Ravensim on domain {args.domain}, the hidden car: {args.hidden}; the run in {out}')
    with (out / 'sim.log').open('w') as log:
        sim = group(['tools/ros.sh', '--local', 'ros2', 'launch', 'aav_bringup', 'sim.launch.py',
                     'world:=empty', 'nav:=false', 'cameras:=false', 'web:=false',
                     f'actuators:={args.hidden}'], log, env)
    bags = []
    try:
        end = time.monotonic() + 180
        while '/scripted_drive' not in ros(['action', 'list'], env):
            if sim.poll() is not None or time.monotonic() > end:
                sys.exit(f'the simulator did not start: {out / "sim.log"}')
            time.sleep(3)
        time.sleep(5)
        for k in (1, 2, 3):
            bags.append(one_run(k, out, env))
    finally:
        stop(sim)
    copy = out / 'vehicle.yaml'
    shutil.copy(VEHICLE, copy)
    cmd = ['cargo', 'run', '--release', '-q', '--manifest-path', str(CAR_FIT), '--', 'check',
           *map(str, bags), '--what', 'steer', '--vehicle', str(copy),
           '--take', time.strftime('%Y-%m-%d')]
    found = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    print(found.stdout + found.stderr)
    (out / 'checks.txt').write_text(found.stdout + found.stderr)
    got = {k: float(v) for k, v in re.findall(r'^(steer_\w+): ([\d.]+)$', found.stdout, re.M)}
    for key, truth in hidden.items():
        if key in got:
            say(f'{key}: hidden {truth:.3f}, found {got[key]:.3f} '
                f'({got[key] - truth:+.3f}, {100 * (got[key] - truth) / truth:+.0f} %)')
        else:
            say(f'{key}: hidden {truth:.3f}, not taken')
    if not args.keep:
        for b in bags:
            shutil.move(str(b), out / b.name)
    return 0 if found.returncode == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
