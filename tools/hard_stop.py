"""
A hard stop in Ravensim, scored.

Does the level body follow the body's real sway, and does the voxel map put cubes on the
empty road ahead while the car pitches (the false ground ring)?

    pixi run hard-stop [--out DIR] [--speed 3] [--domain 176] [name:=value ...]

Ravensim's road world, headless, with the body on springs and the level body on
(`body_springs:=true level_body:=true`; `name:=value` adds or overrides a launch argument):
the car is driven up to the speed on the keyboard's slot, held 4 s, then stopped hard by
the e-stop. Recorded: the body's true sway (`/vehicle/sim/sprung` against
`/vehicle/sim/truth`), the level body's pitch (`base_link -> body` on `/tf`, paired by
stamp), the voxel map's cubes ahead. Scored by `hard_stop_score.py`; `hard_stop.json` and
one line of verdict into `--out` (`~/aav-tests/hard-stop/<time>/`). Its own process group
and ROS domain; this computer only.

Kept from the level body's checks of 18 Dec, which found the false ground ring gone in
Ravensim and the level body reading 45 % high (the odometry's acceleration 0.17 s late).

Subscribes: /vehicle/sim/truth, /vehicle/sim/sprung (Odometry), /perception/voxel_map/cubes
(PointCloud2), /tf (TFMessage: base_link -> body, the level body's). Publishes:
/drivers/keyboard/cmd_vel (TwistStamped), /safety/estop (Bool, true only).
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import TwistStamped
from hard_stop_score import ahead, ring_scores, sway_scores, verdict
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCH = ['world:=road', 'cameras:=false', 'hud:=false', 'body_springs:=true',
          'level_body:=true']


def stamp(header):
    """Return a header's stamp, s."""
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def paired(sway, level):
    """
    Pair each true sway with the level body's pitch at the same stamp (interpolated).

    By stamp, not by arrival: the level body stamps its frame with the IMU's time, less
    its lag. A sway outside the level body's stamps gets nan (left out by the score).
    """
    if not level:
        return [(t, s, float('nan')) for t, s in sway]
    level = sorted(level)
    stamps = [t for t, _ in level]
    pitches = [p for _, p in level]
    return [(t, s, float(np.interp(t, stamps, pitches)) if stamps[0] <= t <= stamps[-1]
             else float('nan')) for t, s in sway]


def pitch_of(q):
    """Return a quaternion's pitch, radians."""
    return math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))


class Watch:
    """Keep what the stop needs, as it comes."""

    def __init__(self, node):
        self.node = node
        self.phase = 'wait'
        self.speed = 0.0
        self.truth_pitch = 0.0
        self.now = 0.0            # the newest truth's stamp, s
        self.sway = []            # (stamp, true sway)
        self.level = []           # (stamp, the level body's pitch)
        self.clouds = []          # {'t', 'phase', 'ahead'}
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Odometry, '/vehicle/sim/truth', self.on_truth, 10)
        node.create_subscription(Odometry, '/vehicle/sim/sprung', self.on_sprung, 10)
        node.create_subscription(PointCloud2, '/perception/voxel_map/cubes', self.on_cubes,
                                 newest)
        # The level body's own frame, at the IMU's rate: its 5 Hz status samples the
        # swing's peak too coarsely (19 Dec: +14 % from the status, -5 % from /tf).
        node.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.drive_pub = node.create_publisher(TwistStamped, '/drivers/keyboard/cmd_vel', 10)
        self.estop = node.create_publisher(Bool, '/safety/estop', QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE))

    def on_truth(self, m):
        self.now = stamp(m.header)
        self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        self.truth_pitch = pitch_of(m.pose.pose.orientation)

    def on_sprung(self, m):
        sway = pitch_of(m.pose.pose.orientation) - self.truth_pitch
        self.sway.append((stamp(m.header), sway))

    def on_tf(self, m):
        for tf in m.transforms:
            if tf.header.frame_id == 'base_link' and tf.child_frame_id == 'body':
                self.level.append((stamp(tf.header), pitch_of(tf.transform.rotation)))

    def on_cubes(self, m):
        xyz = np.asarray(point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z')))
        self.clouds.append({'t': time.monotonic(), 'phase': self.phase,
                            'ahead': ahead(xyz.reshape(-1, 3).tolist())})

    def drive(self, speed, seconds, until=None):
        """Ask for `speed` for `seconds`, or until `until()`; True if it came."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x = speed
            self.drive_pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if until and until():
                return True
        return False


def run(args):
    """Start the world, do the stop, score it."""
    out = args.out or os.path.expanduser(
        f"~/aav-tests/hard-stop/{time.strftime('%Y-%m-%d-%H%M%S')}")
    os.makedirs(out, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    launch_args = LAUNCH + [f'sim_speed:={args.speed}'] + args.launch
    with open(os.path.join(out, 'launch.log'), 'w') as log:
        launch = subprocess.Popen(['ros2', 'launch', 'aav_bringup', 'sim.launch.py',
                                   *launch_args], cwd=ROOT, start_new_session=True,
                                  stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        node = rclpy.create_node('hard_stop')
        watch = Watch(node)
        result = {'launch': launch_args}
        try:
            end = time.monotonic() + 180
            while not watch.clouds and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
            if not watch.clouds:
                raise SystemExit(f'no cubes in 180 s: see {out}/launch.log')
            watch.drive(0.0, 20.0)                   # the stack settled
            watch.phase = 'speed-up'
            result['reached'] = watch.drive(args.speed, 90.0,
                                            lambda: watch.speed > 0.95 * args.speed)
            watch.phase = 'steady'
            watch.drive(args.speed, 4.0)
            watch.phase = 'stop'
            t0 = watch.now
            for _ in range(5):
                watch.estop.publish(Bool(data=True))
            watch.drive(0.0, 3.0)
            watch.phase = 'after'
            watch.drive(0.0, 2.0)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            try:
                os.killpg(launch.pid, signal.SIGINT)
                launch.wait(30)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                os.killpg(launch.pid, signal.SIGKILL)
    sway = sway_scores([(t - t0, true, level) for t, true, level
                        in paired(watch.sway, watch.level)])
    ring = ring_scores(watch.clouds)
    result.update({'sway': sway, 'ring': ring, 'verdict': verdict(sway, ring) or 'good'})
    with open(os.path.join(out, 'hard_stop.json'), 'w') as f:
        json.dump(result, f, indent=1)
    print(json.dumps(result, indent=1))
    print(f"hard stop: {result['verdict']} ({out})")
    return 0 if result['verdict'] == 'good' else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    parser.add_argument('--out', help='folder (default ~/aav-tests/hard-stop/<time>)')
    parser.add_argument('--speed', type=float, default=3.0, help='m/s before the stop')
    parser.add_argument('--domain', type=int, default=176, help='ROS domain (at most 232)')
    parser.add_argument('launch', nargs='*', help='more launch arguments, name:=value')
    args = parser.parse_args(argv)
    if not 0 < args.domain <= 232:
        parser.error('--domain: 1 to 232')
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
