#!/usr/bin/env python3
"""
Send one virtual car one goal, once, when the car is ready (the digital twin, CUJ 2).

    ROS_DOMAIN_ID=61 tools/ros.sh --local python3 tools/virtual_goal.py 87.7 -72.6 [yaw] \
        [--others N]

`pixi run virtualcars ... --goal X,Y[,YAW]` runs one per car, on its domain. It waits until
the car is ready (`frames_ready.CarReady`: map -> odom -> base_link and the local odometry
fresh, the sensor watchdog's lock off, the navigator's action server up, and with
`--others N` the N other cars' bodies placed in its Ravensim by the world sim, all for 5 s
on the car's clock), sends the goal once and prints how it ended. It never sends it again:
a goal the navigator aborts is the run's own result (3 Dec: MPPI's first goal, sent by
hand before the car was ready, had to be sent twice).

Subscribes  /tf (tf2_msgs/TFMessage), /localization/odom/local (nav_msgs/Odometry),
            /safety/sensor_watchdog/lock (std_msgs/Bool), /vehicle/sim/entity_poses
            (geometry_msgs/PoseArray, latched: the models placed in its Ravensim)
Calls       /navigate_to_pose (nav2_msgs/NavigateToPose, our navigator)
"""

import argparse
import math
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from aav_description import vehicle  # noqa: E402
from action_msgs.msg import GoalStatus  # noqa: E402
import frames_ready  # noqa: E402
from geometry_msgs.msg import PoseArray  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

READY_TIME = 300.0   # s of wall time to wait for the car
DRIVE_TIME = 900.0   # s of wall time to wait for the goal's end


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class GoalSender(Node):
    """Hears whether the car is ready; holds the navigator's action client."""

    def __init__(self, others):
        super().__init__('virtual_goal', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.car = frames_ready.CarReady(others=others)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseArray, '/vehicle/sim/entity_poses', self.on_placed,
                                 latched)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_subscription(Odometry, frames_ready.ODOMETRY,
                                 lambda m: self.car.frames.odom(seconds(m.header.stamp)), 10)
        self.create_subscription(Bool, '/safety/sensor_watchdog/lock', self.on_lock, 10)
        self.nav = ActionClient(self, NavigateToPose,
                                vehicle.navigator_action('navigate_to_pose'))

    def on_tf(self, msg):
        for t in msg.transforms:
            self.car.frames.transform(t.header.frame_id, t.child_frame_id,
                                      seconds(t.header.stamp))

    def on_placed(self, msg):
        self.car.placed = len(msg.poses)

    def on_lock(self, msg):
        self.car.lock = msg.data

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, done, wall):
        end = time.monotonic() + wall
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if done():
                return True
        return False


def say(what):
    print(f'virtual_goal (domain {os.environ.get("ROS_DOMAIN_ID", "?")}): {what}', flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw', type=float, nargs='?', default=0.0)
    parser.add_argument('--others', type=int, default=0,
                        help="other cars' bodies to wait for in this car's Ravensim (0)")
    args = parser.parse_args(argv)
    rclpy.init()
    node = GoalSender(args.others)
    try:
        last = [None, 0.0]

        def ready():
            node.car.navigator = node.nav.server_is_ready()
            missing = node.car.missing(node.now())
            # What is missing, not how old: a line when that changes, or every 15 s.
            kinds = [re.sub(r'[\d.]+ s', 'N s', m) for m in missing]
            if missing and (kinds != last[0] or time.monotonic() - last[1] > 15.0):
                say('waiting: ' + '; '.join(missing))
                last[:] = [kinds, time.monotonic()]
            return not missing

        if not node.spin_until(ready, READY_TIME):
            say(f'FAIL: not ready in {READY_TIME:.0f} s')
            return 1
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = args.x, args.y
        goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
        sent = node.nav.send_goal_async(goal)
        start = time.monotonic()
        say(f'ready: goal ({args.x:.1f}, {args.y:.1f}) sent, once')
        if not node.spin_until(sent.done, 30.0) or not sent.result().accepted:
            say('FAIL: the navigator refused the goal')
            return 1
        result = sent.result().get_result_async()
        if not node.spin_until(result.done, DRIVE_TIME):
            say(f'FAIL: no end in {DRIVE_TIME:.0f} s')
            return 1
        took = time.monotonic() - start
        answer = result.result()
        if answer.status == GoalStatus.STATUS_SUCCEEDED:
            say(f'REACHED the goal in {took:.0f} s')
            return 0
        why = getattr(answer.result, 'error_msg', '') or f'error {answer.result.error_code}'
        say(f'FAIL: status {answer.status} after {took:.0f} s: {why}')
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
