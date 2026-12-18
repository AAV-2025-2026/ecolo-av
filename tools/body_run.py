#!/usr/bin/env python3
"""
Drive a virtual vehicle that is not our car, from its vehicle file (RavenBody).

    pixi run robot                  # the sample rover on the road world: a square, PASS or FAIL
    pixi run robot --hold           # ... then keep it running: drive it yourself on
                                    #   /control/sim/cmd_vel (TwistStamped), Ctrl-C ends it
    pixi run robot --car-file F     # another vehicle file (physics: diff_drive)

It starts `aav_sim_models` `vehicle.launch.py` in its own process group, on a free ROS
domain of 150-230 (this computer only: `tools/ros.sh --local`), and sends the plan below
on `/control/sim/cmd_vel` at 20 Hz: ahead, a quarter turn on the spot, ahead again, stop.
Ravensim's truth says where the body went. PASS: it went far enough, turned, and stopped.
Ends 0: passed, 1: not, 2: can't run.

Subscribes  /vehicle/sim/truth (nav_msgs/Odometry)
Publishes   /control/sim/cmd_vel (geometry_msgs/TwistStamped, 20 Hz)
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

ROVER = ROOT / 'ros/sim/aav_sim_models/robots/rover/rover.yaml'
START_TIME = 60.0   # s for the simulator to send its first truth
RATE = 20.0         # Hz: the twists

# The robot's plan: (seconds, forward m/s, turn rad/s), one after another.
ROBOT_PLAN = ((4.0, 0.8, 0.0), (math.pi / 2 / 0.8 + 0.4, 0.0, 0.8), (3.0, 0.8, 0.0),
              (2.0, 0.0, 0.0))


def plan_at(plan, t):
    """Return (forward, turn) the plan asks for t s after it starts; None once it's done."""
    for length, forward, turn in plan:
        if t < length:
            return forward, turn
        t -= length
    return None


def judge_robot(poses):
    """
    Return (passed, why) for a robot's drive: [(t, x, y, yaw)] from the truth.

    It must have gone at least 3 m from where it started, turned at least 60 degrees, and
    stood still (under 5 cm) in its last second.
    """
    if len(poses) < 2:
        return False, 'no truth heard'
    _, x0, y0, yaw0 = poses[0]
    t_end, x1, y1, yaw1 = poses[-1]
    far = max(math.hypot(x - x0, y - y0) for _, x, y, _ in poses)
    turned = abs(math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0)))
    last = [(x, y) for t, x, y, _ in poses if t >= t_end - 1.0]
    still = max(math.hypot(x - x1, y - y1) for x, y in last)
    why = f'went {far:.1f} m, turned {math.degrees(turned):.0f} deg, last second {still:.3f} m'
    return far >= 3.0 and turned >= math.radians(60) and still < 0.05, why


def drive(plan, hold):
    """Send the plan, gather the truth; return [(t, x, y, yaw)]."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = rclpy.create_node('body_run')
    poses = []

    def heard(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        poses.append((time.monotonic(), p.x, p.y, yaw))

    node.create_subscription(Odometry, '/vehicle/sim/truth', heard, 10)
    twist = node.create_publisher(TwistStamped, '/control/sim/cmd_vel', 1)
    end = time.monotonic() + START_TIME
    while not poses and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not poses:
        node.destroy_node()
        rclpy.shutdown()
        return []
    poses.clear()
    start = time.monotonic()
    while True:
        asked = plan_at(plan, time.monotonic() - start)
        if asked is None:
            break
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = asked
        twist.publish(msg)
        end = time.monotonic() + 1.0 / RATE
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
    if hold:
        print('holding: drive it on /control/sim/cmd_vel (TwistStamped); Ctrl-C ends it')
        try:
            while True:
                rclpy.spin_once(node, timeout_sec=0.5)
        except KeyboardInterrupt:
            pass
    node.destroy_node()
    rclpy.shutdown()
    return [(t - poses[0][0], x, y, yaw) for t, x, y, yaw in poses] if poses else []


def stop(launch):
    """Stop the launch by its own process group: SIGINT, then SIGTERM, then SIGKILL."""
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
    parser.add_argument('--car-file', default=str(ROVER), help='a vehicle file')
    parser.add_argument('--world', default='road')
    parser.add_argument('--hold', action='store_true', help='keep it running after the plan')
    parser.add_argument('--log', default='/tmp/aav-body-run.log')
    args = parser.parse_args(argv)
    from aav_io_mux.domains import free_domain
    try:
        os.environ['ROS_DOMAIN_ID'] = str(free_domain(150, 230))
    except RuntimeError as e:
        print(f"can't run: {e}")
        return 2
    print(f'{Path(args.car_file).name} on the {args.world} world, domain '
          f"{os.environ['ROS_DOMAIN_ID']}; the simulator's log in {args.log}")
    with open(args.log, 'w') as f:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'aav_sim_models', 'vehicle.launch.py',
             f'car_file:={args.car_file}', f'world:={args.world}'],
            start_new_session=True, stdout=f, stderr=subprocess.STDOUT)
    try:
        poses = drive(ROBOT_PLAN, args.hold)
    finally:
        stop(launch)
    if not poses:
        print(f"can't run: the simulator sent no truth in {START_TIME:.0f} s (its log: "
              f'{args.log})')
        return 2
    passed, why = judge_robot(poses)
    print(f"{'PASS' if passed else 'FAIL'}: {why}")
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
