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

It runs as on the real car (Ben, 19 Dec): straight through, inside the place's area.

| Step | What |
|---|---|
| plan | before the car moves: `run_all_plan.py`, `plan.yaml` (below) |
| fence | the area painted into both costmaps (`courses.fence`) |
| between runs | the car drives to the next start (navigation, `nav_speed:=1`), stands 3 s |
| ends | the E-STOP, a lock, a person driving, leaving the area: nothing taken |

The plan lays every run out in the area: its start, its drive and the room to stop from each
speed (the stopping law) with a margin. A test that does not fit is shortened (a lower top
speed) while that still measures it, else skipped; the report says which and why. The locks
that end it: the geofence, the sensor watchdog, the stop hold (an obstacle); a person: the
RC or the joystick.

    pixi run run-all                     every test, the default hidden car, a 60 x 36 m lot
    pixi run run-all --area 20x12        a small lot: tests shortened or skipped
    pixi run run-all --plan-only --area 30x20     the plan alone, no simulator
    pixi run run-all --tests springs --hidden brake_lag=0.4 --springs pitch.frequency=1.2

It starts its own Ravensim on a free ROS domain, this computer only (tools/ros.sh --local),
and stops it by its process group. car-fit's --take writes into a COPY of vehicle.yaml
(in the run's folder), never the repository's: that is the real car's, through its own RUN
ALL. Prints the checks and, for each hidden number, what was found (a body's delay as
the IMU saw it: what car-fit writes plus vehicle.yaml's imu_lag, which Ravensim's IMU
doesn't have). A brake quicker than the stopping law assumes is taken at the law's numbers
(the cap); the measured ones are printed beside them.

Subscribes  /localization/odom/global (nav_msgs/Odometry), /safety/estop,
            /safety/geofence/lock, /safety/sensor_watchdog/lock, /safety/stop_hold/lock
            (std_msgs/Bool), /drivers/rc/cmd_vel, /drivers/joy/cmd_vel
            (geometry_msgs/TwistStamped), and what `virtual_goal.GoalSender` does
Publishes   /drivers/tests/cmd_vel (geometry_msgs/TwistStamped), /drivers/nav/costmap/painted
            (nav2_msgs/Costmap, latched: the fence)
Calls       /navigate_to_pose (nav2_msgs/NavigateToPose), /scripted_drive
            (aav_interfaces/ScriptedDrive)
"""

import argparse
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

from _source_tree import ROOT
from aav_description import car_model, stop_law, vehicle
import results
import results_import
import run_all_plan as plan_maths
import yaml

VEHICLE = ROOT / 'ros/bringup/aav_description/config/vehicle.yaml'
EGO = ROOT / 'ros/control/aav_ego/config/ego.yaml'
CAR_FIT = ROOT / 'ros/bringup/aav_description/car-fit/Cargo.toml'
# The hidden car's own numbers, unless --hidden and --springs say others. vehicle.yaml
# holds steer 0.1 s and 0; brake 0.2 s and 0; pitch 1.8 Hz, 0.4, 0.6 m, 0.05 s; roll
# 2.2 Hz, 0.3, 0.4 m, 0.05 s. The brake quicker than assumed: taken at the stopping law's
# 0.2 s (the cap), the measured printed beside it; a slower one (brake_lag=0.35) is taken.
# A steering lag of 0.3 s trips the sensor watchdog's STUCK on the planner's full-lock
# turns between tests (0.15 rad off for 1 s; 19 Dec), so RUN ALL ends there: as it must.
HIDDEN = 'steer_lag=0.12,steer_dead_time=0.02,brake_lag=0.12,brake_dead_time=0.0'
SPRINGS = ('pitch.frequency=1.4,pitch.damping=0.5,pitch.gyration=0.7,pitch.delay=0.08,'
           'roll.frequency=2.6,roll.damping=0.25,roll.gyration=0.45,roll.delay=0.03')
TESTS = tuple(plan_maths.TESTS)
# A parking lot of a realistic size: the s-course's area on lot P5 (tools/courses).
AREA = '60x36'
RECORD_LEAD = 4.0     # s the recorder runs before a test drives
REPOSITION_TIME = 240.0   # s of wall time to reach a start
START_TRIES = 3       # drives to a start before RUN ALL gives up on it


class Ended(Exception):
    """RUN ALL ends: a safety event, or a start it could not reach."""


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


def the_car():
    """Return our car's outline, turning radius and stopping law, for the plan."""
    cfg = vehicle.load(str(VEHICLE))
    ego = yaml.safe_load(EGO.read_text())['ego']['ros__parameters']
    law = stop_law.from_car_model(car_model.ActuatorConfig.from_vehicle(cfg),
                                  ego['max_deceleration'], ego['max_jerk'])
    return (plan_maths.Car.from_vehicle(cfg, law.distance),
            vehicle.min_turning_radius(cfg['vehicle']), law)


def the_area(args):
    """Return the place's area: --course's, else --area at --corner."""
    if args.course:
        import courses
        c = courses.load(args.course)
        return plan_maths.Area(c.area[0], c.area[1], c.corner.x, c.corner.y, c.corner.yaw)
    return plan_maths.Area.parse(args.area, args.corner)


def the_start(args, area):
    """Return where the car stands first (area frame): --start, else 5 m in, midway."""
    if args.start:
        x, y, deg = (float(v) for v in args.start.split(','))
        return x, y, math.radians(deg)
    return 5.0, area.width / 2.0, 0.0


class Driver:
    """One node: the safety watch, the fence, the navigator, the drivers' goals."""

    def __init__(self, area):
        import rclpy
        from aav_interfaces.action import ScriptedDrive
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from rclpy.action import ActionClient
        from std_msgs.msg import Bool
        import virtual_goal
        self.rclpy = rclpy
        self.node = virtual_goal.GoalSender(0)
        self.watch = plan_maths.Watch(area)
        self.area = area
        self.speed = 0.0
        self.Twist = TwistStamped
        self.Scripted = ScriptedDrive
        self.twist = self.node.create_publisher(TwistStamped, '/drivers/tests/cmd_vel', 10)
        self.scripted = ActionClient(self.node, ScriptedDrive, '/scripted_drive')
        n = self.node
        n.create_subscription(Odometry, '/localization/odom/global', self.on_pose, 20)
        n.create_subscription(Bool, '/safety/estop', self.on_estop, 10)
        for name, topic in (('geofence', '/safety/geofence/lock'),
                            ('sensor watchdog', '/safety/sensor_watchdog/lock'),
                            ('stop hold: an obstacle', '/safety/stop_hold/lock')):
            n.create_subscription(Bool, topic, self.lock(name), 10)
        for who, topic in (('the RC', '/drivers/rc/cmd_vel'),
                           ('the joystick', '/drivers/joy/cmd_vel')):
            n.create_subscription(TwistStamped, topic, self.person(who), 10)
        self.armed = False   # the area's edge counts once the car is in it and RUN ALL runs

    def on_pose(self, msg):
        p, t = msg.pose.pose.position, msg.twist.twist.linear
        if self.armed:
            self.watch.pose = (p.x, p.y)
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, 2.0 * math.atan2(q.z, q.w))
        self.speed = math.hypot(t.x, t.y)

    def on_estop(self, msg):
        self.watch.estop = self.watch.estop or msg.data

    def lock(self, name):
        def heard(msg):
            if self.armed:
                self.watch.locks[name] = self.watch.locks.get(name, False) or msg.data
        return heard

    def person(self, who):
        def heard(msg):
            if abs(msg.twist.linear.x) > 0.01 or abs(msg.twist.angular.z) > 0.01:
                self.watch.person = self.watch.person or who
        return heard

    def spin(self, seconds=0.05):
        """Spin a while; raise Ended on a safety event."""
        end = time.monotonic() + seconds
        while True:
            left = max(0.0, end - time.monotonic())
            self.rclpy.spin_once(self.node, timeout_sec=min(0.05, left))
            why = self.watch.event()
            if why:
                raise Ended(why)
            if time.monotonic() >= end:
                return

    def wait_for(self, future, wall):
        end = time.monotonic() + wall
        while not future.done():
            if time.monotonic() > end:
                return False
            self.spin()
        return True

    def fence(self):
        """Paint the area into both costmaps, latched: the planner keeps the car inside."""
        import courses
        from nav2_msgs.msg import Costmap
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rung_painted import costmap_msg, TOPIC
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.fence_pub = self.node.create_publisher(Costmap, TOPIC, latched)
        self.fence_pub.publish(costmap_msg(courses.fence(self.area)))

    def go_to(self, x, y, yaw):
        """Navigate to (x, y, yaw), map frame; raise Ended when it can't."""
        import virtual_goal
        sent = self.node.nav.send_goal_async(virtual_goal.goal_of(x, y, yaw))
        if not self.wait_for(sent, 30.0) or not sent.result().accepted:
            raise Ended('the navigator refused the start')
        handle = sent.result()
        result = handle.get_result_async()
        try:
            if not self.wait_for(result, REPOSITION_TIME):
                raise Ended(f'the start not reached in {REPOSITION_TIME:.0f} s')
        except Ended:
            self.wait_for(handle.cancel_goal_async(), 5.0)
            raise
        ok, why = virtual_goal.ending(result.result())
        if not ok:
            raise Ended(f'the start not reached: {why}')

    def settle(self):
        """Stand still SETTLE s, so the test starts from rest."""
        still_since = None
        end = time.monotonic() + 60.0
        while time.monotonic() < end:
            self.spin(0.1)
            if self.speed < plan_maths.STILL:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= plan_maths.SETTLE:
                    return
            else:
                still_since = None
        raise Ended('the car never stood still')

    def scripted_goal(self, speed, curvature):
        """One goal of the steering test; raise Ended on an event (the goal cancelled)."""
        goal = self.Scripted.Goal(target_speed=speed, acceleration=plan_maths.STEER_UP,
                                  deceleration=plan_maths.STEER_DOWN,
                                  hold_time=plan_maths.HOLD, curvature=curvature)
        sent = self.scripted.send_goal_async(goal)
        if not self.wait_for(sent, 30.0) or not sent.result().accepted:
            raise Ended('the scripted driver refused a goal')
        handle = sent.result()
        result = handle.get_result_async()
        try:
            if not self.wait_for(result, 90.0):
                raise Ended('a scripted goal never ended')
        except Ended:
            self.wait_for(handle.cancel_goal_async(), 5.0)
            raise
        return result.result().result.success

    def publish(self, speed, curve):
        msg = self.Twist()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = speed
        msg.twist.angular.z = speed * curve
        self.twist.publish(msg)

    def drive_rows(self, rows):
        """Drive the springs' rows: each row's twist every 50 ms, held, on sim time."""
        start = time.monotonic()
        end = rows[-1][0]
        try:
            while (t := time.monotonic() - start) < end:
                self.publish(*twist_at(rows, t))
                self.spin(0.05)
        except Ended:
            self.halt()
            raise

    def halt(self):
        """Zeros on the tests' topic a moment: the car stops (the locks do the rest)."""
        for _ in range(10):
            self.publish(0.0, 0.0)
            self.rclpy.spin_once(self.node, timeout_sec=0.05)


def recorded(name, out, env, drive):
    """Record `drive()`'s run as bags/*_<name>: its bag folder."""
    with (out / f'record-{name}.log').open('w') as log:
        rec = group(['tools/record.sh', name], log, env)
    try:
        time.sleep(RECORD_LEAD)
        drive()
        time.sleep(1.0)
    finally:
        stop(rec)
    bags = sorted(ROOT.glob(f'bags/*_{name}'))
    if not bags:
        raise Ended(f'{name}: no bag')
    return bags[-1]


def run_one(driver, run, out, env):
    """One planned run, recorded: its bag folder."""
    test = plan_maths.TESTS[run.test]
    scale = run.speed / test.top
    name = f'run-all-{run.test}-{run.run}'
    if run.test == 'steer':
        def drive():
            for k in plan_maths.CURVES:
                done = driver.scripted_goal(run.speed, k)
                say(f'{run.test} run {run.run}, curvature {k}: '
                    + ('done' if done else 'ended early'))
    else:
        def drive():
            driver.drive_rows(test.rows(scale))
            say(f'{run.test} run {run.run}, the drive for the springs: done')
    return recorded(name, out, env, drive)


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


def brake_line(got, old):
    """Return the brake taken against what it did, in words (the cap shown), or None."""
    if 'brake_lag_measured' not in got:
        return None
    m = (got['brake_lag_measured'], got.get('brake_dead_time_measured', 0.0))
    taken = (got.get('brake_lag'), got.get('brake_dead_time'))
    if taken[0] is not None and (taken[0] > m[0] + 1e-9 or (taken[1] or 0.0) > m[1] + 1e-9):
        return (f"brake: CAPPED at the stopping law's lag {taken[0]:.3f} s, dead time "
                f'{taken[1]:.3f} s (what the locks plan around); the brakes did lag '
                f"{m[0]:.3f} s, dead time {m[1]:.3f} s (kept in the copy's versions/)")
    return (f'brake: measured lag {m[0]:.3f} s, dead time {m[1]:.3f} s; the stopping law '
            f'assumed {old[0]:.3f}, {old[1]:.3f}')


def lead_in(start):
    """Return the point LEAD_IN m behind a start (area frame): the plan keeps it inside."""
    x, y, yaw = start
    d = plan_maths.LEAD_IN
    return x - d * math.cos(yaw), y - d * math.sin(yaw), yaw


def to_start(driver, run, area, car, radius):
    """
    Bring the car to a start its run fits from; return that start (area frame).

    The run is checked from where the car really is. Not fitting, the car drives to the
    start through a point LEAD_IN m behind it (the last metres straight, so it arrives
    facing the right way: the navigator stops within 1 m and 0.75 rad), stands, and is
    checked again; still not fitting, the start is placed again from there, at most
    START_TRIES times. Raise Ended when none fits.
    """
    test = plan_maths.TESTS[run.test]
    pts, _ = plan_maths.envelope(test, run.speed / test.top, car, slack=plan_maths.HERE_SLACK)
    placing, end = plan_maths.envelope(test, run.speed / test.top, car, approach=True)
    target = run.start
    for attempt in range(START_TRIES + 1):
        driver.settle()
        here = area.to_area(*driver.pose)
        where = f'({here[0]:.1f}, {here[1]:.1f}, {math.degrees(here[2]):.0f} deg, area frame)'
        if plan_maths.fits_at(pts, area, here):
            say(f'{run.test} run {run.run}: fits from where the car stands {where}')
            return here
        if attempt:
            say(f'{run.test} run {run.run}: the car stands at {where}: the run does not fit')
        if attempt == START_TRIES:
            break
        if attempt:
            placed = plan_maths.place(placing, end, area, here, radius)
            if placed is None:
                break
            target = placed[0]
        for leg in (lead_in(target), target):
            driver.go_to(*area.to_map(*leg))
        x, y, _ = target
        say(f'{run.test} run {run.run}: driven to its start ({x:.1f}, {y:.1f}, '
            f'{math.degrees(target[2]):.0f} deg, area frame), try {attempt + 1}')
    raise Ended(f'{run.test} run {run.run}: no start reached where it fits')


def drive_all(driver, the_plan, out, env, car, radius):
    """Every placed run: drive to its start, settle, run it, recorded. Their bags, by test."""
    runs = {}
    driver.armed = True
    for run in the_plan.placed():
        to_start(driver, run, the_plan.area, car, radius)
        runs.setdefault(run.test, []).append(run_one(driver, run, out, env))
    return runs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--hidden', default=HIDDEN,
                        help="the virtual car's own actuator numbers (sim.launch.py actuators:=)")
    parser.add_argument('--springs', default=SPRINGS,
                        help='its own springs (axis.key=value), in a copy of vehicle.yaml')
    parser.add_argument('--tests', default=','.join(TESTS), help='which tests: steer,springs')
    parser.add_argument('--area', default=AREA,
                        help="the place's area, LENGTHxWIDTH m (its map; the geofence)")
    parser.add_argument('--corner', default='0,0,0',
                        help="the area's corner and heading in the map frame: x,y,deg")
    parser.add_argument('--course', help="a course's area and corner (tools/courses) instead")
    parser.add_argument('--start', help="where the car stands, in the area's frame: x,y,deg "
                        '(default 5 m in, midway, along it)')
    parser.add_argument('--plan-only', action='store_true',
                        help='print the plan and stop: no simulator')
    parser.add_argument('--domain', type=int, default=171, help='its ROS domain (<= 232)')
    parser.add_argument('--keep', action='store_true', help='keep the bags in bags/')
    parser.add_argument('--world', default='empty',
                        help='the world: empty (the default), or lot (tools/lot_world.py: an '
                        "open lot round the default area, with a picture's worth to see)")
    parser.add_argument('--launch', nargs='*', default=[], metavar='NAME:=VALUE',
                        help='more sim.launch.py switches (the showcase: cameras:=chase)')
    args = parser.parse_args(argv)
    hidden = numbers(args.hidden)
    springs = numbers(args.springs)
    tests = [t for t in args.tests.split(',') if t]
    if not set(tests) <= set(TESTS):
        sys.exit(f'--tests: {TESTS}')
    if not 0 < args.domain <= 232 or args.domain == 42:
        sys.exit("--domain: 1 to 232, never the car's 42")
    area = the_area(args)
    here = the_start(args, area)
    car, radius, _ = the_car()
    the_plan = plan_maths.plan(tests, car, area, here, radius)
    for line in the_plan.lines():
        say(line)
    if args.plan_only:
        return 0
    out = ROOT / 'bags' / f'{time.strftime("%Y-%m-%d_%H%M%S")}_run-all'
    out.mkdir(parents=True)
    (out / 'plan.yaml').write_text(yaml.safe_dump(the_plan.as_dict(), sort_keys=False))
    if not the_plan.placed():
        say('nothing fits in this area: RUN ALL does not start')
        return 1
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    body = hidden_vehicle(VEHICLE, springs, out / 'hidden-vehicle.yaml')
    # The car put at the first run's start, as a person puts the real one.
    sx, sy, syaw = area.to_map(*the_plan.placed()[0].start)
    say(f'Ravensim on domain {args.domain}, the hidden car: {args.hidden}; {args.springs}; '
        f'the run in {out}')
    with (out / 'sim.log').open('w') as log:
        sim = group(['tools/ros.sh', '--local', 'ros2', 'launch', 'aav_bringup', 'sim.launch.py',
                     f'world:={args.world}', 'cameras:=false', 'web:=false',
                     'sim_speed:=3.0', f'actuators:={args.hidden}', f'body_springs:={body}',
                     f'start_x:={sx:.3f}', f'start_y:={sy:.3f}', f'start_yaw:={syaw:.4f}',
                     # Navigation drives the car to each start, slowly; the tests' own
                     # drivers keep sim_speed's 3 m/s.
                     f'nav_speed:={plan_maths.REPOSITION_SPEED}',
                     # The IMU as the car's measured one (200 Hz, its own noise): plain's
                     # 0.02 rad/s a reading is 20 times the real module's, and hid the body.
                     'sensor_noise:=measured',
                     # The wheels exact: the measured guess (8 spokes counted over 0.5 s)
                     # reads the speed 0.25 s late in 0.36 m/s steps, too coarse for the
                     # pitch's push (a finding for the wheel node's window, 19 Dec).
                     'wheels_part:=ideal', *args.launch],
                    log, env)
    runs, ended = {}, ''
    try:
        import rclpy
        import virtual_goal
        rclpy.init()
        driver = Driver(area)
        try:
            if virtual_goal.wait_ready(driver.node) is not True:
                sys.exit(f'the car never got ready: {out / "sim.log"}')
            if not driver.scripted.wait_for_server(timeout_sec=60.0):
                sys.exit(f'no scripted driver: {out / "sim.log"}')
            driver.fence()
            driver.spin(3.0)
            runs = drive_all(driver, the_plan, out, env, car, radius)
        except Ended as e:
            ended = str(e)
            driver.halt()
        finally:
            driver.node.destroy_node()
            rclpy.shutdown()
    finally:
        stop(sim)
    if ended:
        say(f'RUN ALL ENDED: {ended}. Nothing taken; the bags so far in {out}')
        (out / 'ended.txt').write_text(ended + '\n')
        # Every run's bag so far, the one cut short too: named after the run's folder.
        stamp = out.name.split('_run-all')[0]
        for b in sorted(ROOT.glob('bags/*_run-all-*')):
            if b.name.split('_run-all-')[0] >= stamp:
                shutil.move(str(b), out / b.name)
        return 1
    copy = out / 'vehicle.yaml'
    shutil.copy(VEHICLE, copy)
    old_brake = car_model.ActuatorConfig.from_vehicle(vehicle.load(str(VEHICLE)))
    whats = {'steer': ['steer'], 'springs': ['brake', 'pitch', 'roll']}
    got, passed = {}, True
    for test in runs:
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
        if not any(key.startswith(w) for t in runs for w in whats[t]):
            continue
        measured = got.get(f'{key}_measured')
        also = '' if measured is None or abs(measured - got.get(key, measured)) < 1e-9 \
            else f'; measured {measured:.3f}'
        if key in got:
            share = f', {100 * (got[key] - value) / value:+.0f} %' if value else ''
            lines.append(f'{key}: hidden {value:.3f}, found {got[key]:.3f} '
                         f'({got[key] - value:+.3f}{share})' + also)
        else:
            lines.append(f'{key}: hidden {value:.3f}, not taken')
    skipped = [t for t in tests if t not in runs]
    if skipped:
        lines.append('skipped (no room in the area): ' + ', '.join(skipped))
    line = brake_line(got, (old_brake.brake_lag, old_brake.brake_dead_time))
    if line:
        lines.append(line)
    for line in lines:
        say(line)
    (out / 'hidden-vs-found.txt').write_text('\n'.join(the_plan.lines() + lines) + '\n')
    results.keep(results_import.run_all_record, out, passed=passed)
    if not args.keep:
        for b in (b for bags in runs.values() for b in bags):
            shutil.move(str(b), out / b.name)
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
