#!/usr/bin/env python3
"""
Run a virtual vehicle that is not our car, from its vehicle file (RavenBody).

    pixi run robot                  # the sample rover on the road world: a square, PASS or FAIL
    pixi run drone                  # the sample quad: takes off to 3 m, holds, flies 15 m,
                                    #   lands; PASS or FAIL; its body on the world domain
    pixi run drone --watch          # ... with the world sim open (pixi run world): see it fly
    pixi run robot --hold           # either, then keep it running: drive or fly it yourself
                                    #   on /control/sim/cmd_vel (TwistStamped); Ctrl-C ends it
    pixi run robot --car-file F     # another vehicle file (physics: diff_drive or drone)

It starts `aav_sim_models` `vehicle.launch.py` in its own process group, on a free ROS
domain of 150-230 (this computer only: `tools/ros.sh --local`). The robot gets the plan
below on `/control/sim/cmd_vel` at 20 Hz: ahead, a quarter turn on the spot, ahead again,
stop. The drone flies its own mission (`mission:=`, Ravensim's autopilot) and shares its
body on the world domain 101, this computer only (`world_peer:=true`), where the world sim
draws it at its height. Ravensim's truth says where the body went. Ends 0: passed, 1: not,
2: can't run.

Subscribes  /vehicle/sim/truth (nav_msgs/Odometry)
Publishes   /control/sim/cmd_vel (geometry_msgs/TwistStamped, 20 Hz; the robot only)
"""

import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from _source_tree import ROOT

ROBOTS = ROOT / 'ros/sim/aav_sim_models/robots'
ROVER = ROBOTS / 'rover/rover.yaml'
QUAD = ROBOTS / 'quad/quad.yaml'
START_TIME = 60.0   # s for the simulator to send its first truth
RATE = 20.0         # Hz: the twists
FLIGHT_TIME = 60.0  # s: the most a drone's mission may take

# The robot's plan: (seconds, forward m/s, turn rad/s), one after another.
ROBOT_PLAN = ((4.0, 0.8, 0.0), (math.pi / 2 / 0.8 + 0.4, 0.0, 0.8), (3.0, 0.8, 0.0),
              (2.0, 0.0, 0.0))
# The drone's mission: up to 3 m, hold, 15 m ahead (the road world's x), hold, down.
HEIGHT = 3.0
GOAL = (15.0, 0.0)
MISSION = f'takeoff {HEIGHT:g}; hold 3; goto {GOAL[0]:g} {GOAL[1]:g}; hold 2; land'


def plan_at(plan, t):
    """Return (forward, turn) the plan asks for t s after it starts; None once it's done."""
    for length, forward, turn in plan:
        if t < length:
            return forward, turn
        t -= length
    return None


def judge_robot(poses):
    """
    Return (passed, why) for a robot's drive: [(t, x, y, z, yaw)] from the truth.

    It must have gone at least 3 m from where it started, turned at least 60 degrees, and
    stood still (under 5 cm) in its last second.
    """
    if len(poses) < 2:
        return False, 'no truth heard'
    _, x0, y0, _, yaw0 = poses[0]
    t_end, x1, y1, _, yaw1 = poses[-1]
    far = max(math.hypot(x - x0, y - y0) for _, x, y, _, _ in poses)
    turned = abs(math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0)))
    last = [(x, y) for t, x, y, _, _ in poses if t >= t_end - 1.0]
    still = max(math.hypot(x - x1, y - y1) for x, y in last)
    why = f'went {far:.1f} m, turned {math.degrees(turned):.0f} deg, last second {still:.3f} m'
    return far >= 3.0 and turned >= math.radians(60) and still < 0.05, why


def judge_drone(poses, height=HEIGHT, goal=GOAL):
    """
    Return (passed, why) for a drone's mission: [(t, x, y, z, yaw)] from the truth.

    Its highest within 10 % of the height asked, and it ends on the ground (under 5 cm)
    within 0.5 m of the goal.
    """
    if len(poses) < 2:
        return False, 'no truth heard'
    top = max(z for _, _, _, z, _ in poses)
    _, x, y, z, _ = poses[-1]
    off = math.hypot(x - goal[0], y - goal[1])
    why = f'rose to {top:.2f} m, ended {off:.2f} m from ({goal[0]:g}, {goal[1]:g}) at {z:.2f} m'
    return abs(top - height) <= 0.1 * height and off <= 0.5 and z < 0.05, why


def landed_at_goal(poses, goal=GOAL):
    """Return whether the drone has come down near the goal (its mission done)."""
    if not poses:
        return False
    _, x, y, z, _ = poses[-1]
    return z < 0.02 and math.hypot(x - goal[0], y - goal[1]) < 0.5


def run(drone, hold):
    """Fly the drone's mission or drive the robot's plan; return [(t, x, y, z, yaw)]."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = rclpy.create_node('body_run')
    poses = []

    def heard(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        poses.append((time.monotonic(), p.x, p.y, p.z, yaw))

    node.create_subscription(Odometry, '/vehicle/sim/truth', heard, 10)
    twist = node.create_publisher(TwistStamped, '/control/sim/cmd_vel', 1)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    end = time.monotonic() + START_TIME
    while not poses and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if poses and drone:
        end = time.monotonic() + FLIGHT_TIME
        while time.monotonic() < end:
            spin_for(0.5)
            if max(z for _, _, _, z, _ in poses) > 1.0 and landed_at_goal(poses):
                spin_for(1.0)
                break
    elif poses:
        poses.clear()
        start = time.monotonic()
        while (asked := plan_at(ROBOT_PLAN, time.monotonic() - start)) is not None:
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.angular.z = asked
            twist.publish(msg)
            spin_for(1.0 / RATE)
    if poses and hold:
        print('holding: drive it on /control/sim/cmd_vel (TwistStamped; a drone: linear.z '
              'up); Ctrl-C ends it')
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.5)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    node.destroy_node()
    rclpy.try_shutdown()
    return [(t - poses[0][0], x, y, z, yaw) for t, x, y, z, yaw in poses] if poses else []


def stop(launch):
    """
    Stop a launch by its own process group: SIGINT, then SIGTERM, then SIGKILL.

    A second Ctrl-C while it stops is ignored (pixi passes one on too): the launch is in its
    own session, so this program dying first would leave it running.
    """
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
        if launch.poll() is not None:
            return
        try:
            os.killpg(launch.pid, sig)
        except ProcessLookupError:
            return
        try:
            launch.wait(wait)
        except subprocess.TimeoutExpired:
            pass


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('kind', choices=('robot', 'drone'))
    parser.add_argument('--car-file', help='a vehicle file (default: the sample rover or quad)')
    parser.add_argument('--world', default='road')
    parser.add_argument('--mission', default=MISSION, help="a drone's mission")
    parser.add_argument('--hold', action='store_true', help='keep it running afterwards')
    parser.add_argument('--watch', action='store_true',
                        help='open the world sim first (pixi run world), to see it')
    parser.add_argument('--log', default='/tmp/aav-body-run.log')
    args = parser.parse_args(argv)
    drone = args.kind == 'drone'
    car_file = args.car_file or str(QUAD if drone else ROVER)
    from aav_io_mux.domains import free_domain
    try:
        os.environ['ROS_DOMAIN_ID'] = str(free_domain(150, 230))
    except RuntimeError as e:
        print(f"can't run: {e}")
        return 2
    print(f'{Path(car_file).name} on the {args.world} world, domain '
          f"{os.environ['ROS_DOMAIN_ID']}; the simulator's log in {args.log}")
    command = ['ros2', 'launch', 'aav_sim_models', 'vehicle.launch.py',
               f'car_file:={car_file}', f'world:={args.world}']
    if drone:
        command += [f'mission:={args.mission}', 'world_peer:=true']
        print(f'mission: {args.mission}')
    started = []
    try:
        if args.watch:
            # The world sim: joins the world domain on this computer and draws every body.
            started.append(subprocess.Popen([str(ROOT / 'tools/world.sh')], cwd=ROOT,
                                            start_new_session=True))
        with open(args.log, 'w') as f:
            started.append(subprocess.Popen(command, start_new_session=True, stdout=f,
                                            stderr=subprocess.STDOUT))
        poses = run(drone, args.hold)
    finally:
        for process in reversed(started):
            stop(process)
    if not poses:
        print(f"can't run: the simulator sent no truth in {START_TIME:.0f} s (its log: "
              f'{args.log})')
        return 2
    passed, why = (judge_drone if drone else judge_robot)(poses)
    print(f"{'PASS' if passed else 'FAIL'}: {why}")
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
