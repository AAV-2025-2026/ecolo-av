#!/usr/bin/env python3
"""
RUN ALL on a virtual car whose numbers are hidden (Places as the home, step 5b).

Ravensim plays "the real car" with its own numbers: its actuators (sim.launch.py
actuators:=) and its body's springs (body_springs:= a copy of vehicle.yaml with other
springs), while every driver still reads vehicle.yaml. The place's tests run three times
each, each run recorded, and car-fit's checks must find the hidden numbers from the bags
alone:

| Test | Drives | car-fit check finds |
|---|---|---|
| steer | the scripted driver: 1 m/s, held curvatures | steer lag, dead time |
| springs | /drivers/tests/cmd_vel: 2.5 m/s, turns, stops | pitch, roll; brake lag, dead time |

    pixi run run-all                     every test, the default hidden car
    pixi run run-all --tests springs --hidden brake_lag=0.4 --springs pitch.frequency=1.2

It starts its own Ravensim on a free ROS domain, this computer only (tools/ros.sh --local),
and stops it by its process group. car-fit's --take writes into a COPY of vehicle.yaml
(in the run's folder), never the repository's: that is the real car's, through its own RUN
ALL. Prints the checks and, for each hidden number, what was found (a body's delay as
the IMU saw it: what car-fit writes plus vehicle.yaml's imu_lag, which Ravensim's IMU
doesn't have).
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

import yaml

ROOT = Path(__file__).resolve().parent.parent
VEHICLE = ROOT / 'ros/bringup/aav_description/config/vehicle.yaml'
CAR_FIT = ROOT / 'ros/bringup/aav_description/car-fit/Cargo.toml'
# The hall's steering test: speed 1 m/s, then held curvatures (1/m), each this long.
CURVES = [0.15, -0.10, 0.20, -0.20, 0.05]
HOLD = 3.0
# The hidden car's own numbers, unless --hidden and --springs say others. vehicle.yaml
# holds steer 0.1 s and 0; brake 0.2 s and 0; pitch 1.8 Hz, 0.4, 0.6 m, 0.05 s; roll
# 2.2 Hz, 0.3, 0.4 m, 0.05 s. A brake slower than assumed: the stop check takes it.
HIDDEN = 'steer_lag=0.3,steer_dead_time=0.06,brake_lag=0.35,brake_dead_time=0.05'
SPRINGS = ('pitch.frequency=1.4,pitch.damping=0.5,pitch.gyration=0.7,pitch.delay=0.08,'
           'roll.frequency=2.6,roll.damping=0.25,roll.gyration=0.45,roll.delay=0.03')
TESTS = ('steer', 'springs')
# The springs' drive, every 50 ms: (s from the start, m/s, 1/m), held between. To 2.5 m/s,
# steps in the turn (the roll's push: speed x yaw rate), a hard stop (the pitch's), then
# once more straight from 2 m/s. The turns leave the car about 1 rad round, not far off.
SPRINGS_DRIVE = [(0.0, 0.0, 0.0), (2.0, 2.5, 0.0), (6.0, 2.5, 0.25), (8.5, 2.5, -0.2),
                 (10.5, 2.5, 0.0), (12.5, 0.0, 0.0), (17.0, 2.0, 0.0), (21.0, 0.0, 0.0),
                 (26.0, 0.0, 0.0)]


def numbers(text):
    """'a=1,b.c=2' as {'a': 1.0, 'b.c': 2.0}."""
    return {k.strip(): float(v) for k, v in (p.split('=') for p in text.split(',') if p)}


def hidden_vehicle(source, springs, out):
    """Write a copy of vehicle.yaml with these springs ('pitch.frequency': 1.4...)."""
    data = yaml.safe_load(Path(source).read_text())
    for key, value in springs.items():
        axis, name = key.split('.')
        data['body_springs'][axis][name] = value
    Path(out).write_text(yaml.safe_dump(data, sort_keys=False))
    return out


def twist_at(drive, t):
    """Return the drive's (m/s, 1/m) at t s: the row it is in, held."""
    speed, curve = 0.0, 0.0
    for at, v, k in drive:
        if at <= t:
            speed, curve = v, k
    return speed, curve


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


def springs_run(k, out, env, node, publisher):
    """One run of the springs' drive, recorded: its bag folder."""
    from geometry_msgs.msg import TwistStamped
    import rclpy
    name = f'run-all-springs-{k}'
    with (out / f'record-springs-{k}.log').open('w') as log:
        rec = group(['tools/record.sh', name], log, env)
    time.sleep(4.0)
    start = time.monotonic()
    end = SPRINGS_DRIVE[-1][0]
    while (t := time.monotonic() - start) < end:
        speed, curve = twist_at(SPRINGS_DRIVE, t)
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = speed
        msg.twist.angular.z = speed * curve
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.05)
    say(f'run {k}, the drive for the springs: done')
    time.sleep(1.0)
    stop(rec)
    bags = sorted(ROOT.glob(f'bags/*_{name}'))
    if not bags:
        sys.exit(f'springs run {k}: no bag')
    return bags[-1]


def check(bags, what, copy, out):
    """car-fit's checks on the bags; taken into the copy. Its numbers, and its words."""
    cmd = ['cargo', 'run', '--release', '-q', '--manifest-path', str(CAR_FIT), '--', 'check',
           *map(str, bags), '--what', what, '--vehicle', str(copy),
           '--take', time.strftime('%Y-%m-%d')]
    found = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    text = found.stdout + found.stderr
    print(text)
    (out / f'checks-{what}.txt').write_text(text)
    return {k: float(v) for k, v in re.findall(r'^(\w+): ([\d.]+)$', found.stdout, re.M)}, \
        found.returncode == 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--hidden', default=HIDDEN,
                        help="the virtual car's own actuator numbers (sim.launch.py actuators:=)")
    parser.add_argument('--springs', default=SPRINGS,
                        help='its own springs (axis.key=value), in a copy of vehicle.yaml')
    parser.add_argument('--tests', default=','.join(TESTS), help='which tests: steer,springs')
    parser.add_argument('--domain', type=int, default=171, help='its ROS domain (<= 232)')
    parser.add_argument('--keep', action='store_true', help='keep the bags in bags/')
    args = parser.parse_args(argv)
    hidden = numbers(args.hidden)
    springs = numbers(args.springs)
    tests = [t for t in args.tests.split(',') if t]
    if not set(tests) <= set(TESTS):
        sys.exit(f'--tests: {TESTS}')
    out = ROOT / 'bags' / f'{time.strftime("%Y-%m-%d_%H%M%S")}_run-all'
    out.mkdir(parents=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    body = hidden_vehicle(VEHICLE, springs, out / 'hidden-vehicle.yaml')
    say(f'Ravensim on domain {args.domain}, the hidden car: {args.hidden}; {args.springs}; '
        f'the run in {out}')
    with (out / 'sim.log').open('w') as log:
        sim = group(['tools/ros.sh', '--local', 'ros2', 'launch', 'aav_bringup', 'sim.launch.py',
                     'world:=empty', 'nav:=false', 'cameras:=false', 'web:=false',
                     'sim_speed:=3.0', f'actuators:={args.hidden}', f'body_springs:={body}',
                     # The IMU as the car's measured one (200 Hz, its own noise): plain's
                     # 0.02 rad/s a reading is 20 times the real module's, and hid the body.
                     'sensor_noise:=measured',
                     # The wheels exact: the measured guess (8 spokes counted over 0.5 s)
                     # reads the speed 0.25 s late in 0.36 m/s steps, too coarse for the
                     # pitch's push (a finding for the wheel node's window, 19 Dec).
                     'wheels_part:=ideal'],
                    log, env)
    runs = {t: [] for t in tests}
    try:
        end = time.monotonic() + 180
        while '/scripted_drive' not in ros(['action', 'list'], env):
            if sim.poll() is not None or time.monotonic() > end:
                sys.exit(f'the simulator did not start: {out / "sim.log"}')
            time.sleep(3)
        time.sleep(5)
        if 'steer' in tests:
            for k in (1, 2, 3):
                runs['steer'].append(one_run(k, out, env))
        if 'springs' in tests:
            import rclpy
            from geometry_msgs.msg import TwistStamped
            from rclpy.parameter import Parameter
            rclpy.init()
            # Stamped on the simulator's clock, as ego expects (it drops a stamp 0.5 s off).
            node = rclpy.create_node('run_all', parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, True)])
            publisher = node.create_publisher(TwistStamped, '/drivers/tests/cmd_vel', 10)
            try:
                for k in (1, 2, 3):
                    runs['springs'].append(springs_run(k, out, env, node, publisher))
            finally:
                node.destroy_node()
                rclpy.shutdown()
    finally:
        stop(sim)
    copy = out / 'vehicle.yaml'
    shutil.copy(VEHICLE, copy)
    whats = {'steer': ['steer'], 'springs': ['brake', 'pitch', 'roll']}
    got, passed = {}, True
    for test in tests:
        for what in whats[test]:
            found, ok = check(runs[test], what, copy, out)
            got.update(found)
            passed = passed and ok
    truth = {**hidden, **{k.replace('.', '_'): v for k, v in springs.items()}}
    # car-fit writes a body's delay as the delay the IMU saw less vehicle.yaml's imu_lag;
    # Ravensim's IMU has no lag of its own, so the IMU saw the hidden delay itself.
    imu_lag = yaml.safe_load(VEHICLE.read_text())['body_springs'].get('imu_lag', 0.0)
    for key in ('pitch_delay', 'roll_delay'):
        if key in got:
            got[key] += imu_lag
    lines = []
    for key, value in truth.items():
        if not any(key.startswith(w) for t in tests for w in whats[t]):
            continue
        if key in got:
            lines.append(f'{key}: hidden {value:.3f}, found {got[key]:.3f} '
                         f'({got[key] - value:+.3f}, {100 * (got[key] - value) / value:+.0f} %)')
        else:
            lines.append(f'{key}: hidden {value:.3f}, not taken')
    for line in lines:
        say(line)
    (out / 'hidden-vs-found.txt').write_text('\n'.join(lines) + '\n')
    if not args.keep:
        for b in (b for bags in runs.values() for b in bags):
            shutil.move(str(b), out / b.name)
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
