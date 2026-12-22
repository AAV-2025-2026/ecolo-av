"""
A hard stop in Ravensim, scored.

Does the level body follow the body's real sway, and does the voxel map put cubes on the
empty road ahead while the car pitches (the false ground ring)?

    pixi run hard-stop [--out DIR] [--speed 3] [--domain 176] [--seed N] [--runs 3]
                       [--replays 64] [name:=value ...]

Ravensim's road world, headless, with the body on springs and the level body on
(`body_springs:=true level_body:=true`; `name:=value` adds or overrides a launch argument):
the car is driven up to the speed on the keyboard's slot, held 4 s, then stopped hard by
the e-stop. Each run draws its own sensor noise (`noise_seed:=`, `--seed` to repeat one):
with one seed every run stops on the same stretch of the gyro's noise (19 Dec: four runs,
one draw). Recorded: the body's true sway (`/vehicle/sim/sprung` against
`/vehicle/sim/truth`), the level body's pitch (`base_link -> body` on `/tf`, paired by
stamp), the voxel map's cubes ahead. Scored by `hard_stop_score.py`; `hard_stop.json` and
one line of verdict into `--out` (`~/aav-tests/hard-stop/<time>/`). Its own process group
and ROS domain; this computer only.

Kept from the level body's checks of 18 Dec, which found the false ground ring gone in
Ravensim and the level body reading 45 % high (the odometry's acceleration 0.17 s late).

Its inputs and the truth as they came go into `raw.json` beside it, for a replay without
ROS (level-core's `replay` example). The verdict on the level body is the replays' (20 Dec):
one run's peak is mostly the gyro's noise (±20 %), so each run is replayed `--replays`
times, each with a fresh draw of the gyro's pitch-axis noise, and judged on the mean over
every run (within 10 %); once more with no gyro noise, the model's own error
(`hard_stop_score.py`). `--runs N` does N live stops (the rest of the noise: the
accelerometer's, the stop's timing; each run's mean ±4 %, 22 Dec): the verdict is the mean
of the runs' means, known to their spread / sqrt(runs) (`hard_stop_score.runs_bias`). The
false ground ring is judged on each live run. With more than one run, each has its own
folder `run-<n>`; `summary.json`.

Subscribes: /vehicle/sim/truth, /vehicle/sim/sprung, /localization/odom/local,
/vehicle/odom, /vehicle/sim/odom (Odometry),
/sensors/imu/data, /vehicle/sim/imu (Imu), /localization/level_body/status (DiagnosticStatus),
/perception/voxel_map/cubes (PointCloud2), /tf (TFMessage: base_link -> body, the level
body's). Publishes:
/drivers/keyboard/cmd_vel (TwistStamped), /safety/estop (Bool, true only).
"""

import argparse
import json
import math
import os
import random
import signal
import subprocess
import sys
import time

from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from hard_stop_score import ahead, over_seeds, pool, ring_scores, stutter, sway_scores, verdict
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
import results
import results_import
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# 6 m back from the road world's start: the stop ends on even tarmac, 4 m short of the
# stop line (x 24.55 to 25), whose paint stands 6 mm proud. From the start (22 Dec) the
# front wheels rode up and off it mid-stop and the rear ones up as the car stood: the
# ground pitched 0.22° under the body, which the level body can't tell from sway (the
# slope is learnt only while steady), and the peak read +12 % high on average.
LAUNCH = ['world:=road', 'cameras:=false', 'hud:=false', 'body_springs:=true',
          'level_body:=true', 'start_x:=-6.0']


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
        # The level body's inputs and the truth, as they came, for a replay without ROS
        # (`raw.json`; level-core's `replay` example).
        self.raw = {'imu': [], 'odom': [], 'truth': [], 'sprung': [], 'status': [],
                    'imu_true': [], 'wheels': [], 'sim_odom': []}
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Odometry, '/vehicle/sim/truth', self.on_truth, 10)
        node.create_subscription(Odometry, '/vehicle/sim/sprung', self.on_sprung, 10)
        node.create_subscription(PointCloud2, '/perception/voxel_map/cubes', self.on_cubes,
                                 newest)
        # The level body's own frame, at the IMU's rate: its 5 Hz status samples the
        # swing's peak too coarsely (19 Dec: +14 % from the status, -5 % from /tf).
        node.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        node.create_subscription(Imu, '/sensors/imu/data', self.on_imu, QoSProfile(
            depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(Imu, '/vehicle/sim/imu', self.on_sim_imu, QoSProfile(
            depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(Odometry, '/localization/odom/local', self.on_odom, 100)
        # The odometry's own inputs: the wheels as the car reads them, and Ravensim's.
        node.create_subscription(Odometry, '/vehicle/odom', lambda m: self.raw['wheels'].append(
            (stamp(m.header), m.twist.twist.linear.x)), 100)
        node.create_subscription(Odometry, '/vehicle/sim/odom',
                                 lambda m: self.raw['sim_odom'].append(
                                     (stamp(m.header), m.twist.twist.linear.x)), 100)
        node.create_subscription(DiagnosticStatus, '/localization/level_body/status',
                                 self.on_status, 10)
        self.drive_pub = node.create_publisher(TwistStamped, '/drivers/keyboard/cmd_vel', 10)
        self.estop = node.create_publisher(Bool, '/safety/estop', QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE))

    def on_truth(self, m):
        self.now = stamp(m.header)
        self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        self.truth_pitch = pitch_of(m.pose.pose.orientation)
        self.raw['truth'].append((self.now, self.speed, self.truth_pitch))

    def on_sprung(self, m):
        sway = pitch_of(m.pose.pose.orientation) - self.truth_pitch
        self.sway.append((stamp(m.header), sway))
        self.raw['sprung'].append((stamp(m.header), pitch_of(m.pose.pose.orientation)))

    def on_imu(self, m):
        w, a = m.angular_velocity, m.linear_acceleration
        self.raw['imu'].append((stamp(m.header), w.x, w.y, w.z, a.x, a.y, a.z))

    def on_sim_imu(self, m):
        # Ravensim's own reading carries the IMU's true orientation: body and mast.
        self.raw['imu_true'].append((stamp(m.header), pitch_of(m.orientation)))

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.raw['odom'].append((stamp(m.header), m.twist.twist.linear.x,
                                 m.twist.twist.angular.z, yaw))

    def on_status(self, m):
        values = {kv.key: kv.value for kv in m.values}
        self.raw['status'].append((self.now, *(float(values.get(k, 'nan')) for k in (
            'pitch', 'tilt_pitch', 'pred_pitch', 'slope_pitch'))))

    def on_tf(self, m):
        for tf in m.transforms:
            if tf.header.frame_id == 'base_link' and tf.child_frame_id == 'body':
                self.level.append((stamp(tf.header), pitch_of(tf.transform.rotation)))

    def on_cubes(self, m):
        xyz = np.asarray(point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z')))
        self.clouds.append({'t': time.monotonic(), 'phase': self.phase,
                            'ahead': ahead(xyz.reshape(-1, 3).tolist())})

    def drive(self, speed, seconds, until=None):
        """
        Ask for `speed` for `seconds` of the simulator's time, or until `until()`.

        True if it came. Timed on the simulator's clock, not the wall's: on a busy computer
        Ravensim runs slower than real time, and a hold timed on the wall left the car
        still speeding up when stopped (22 Dec: Ravensim at half speed, the level body
        1.1° off before the stop, 0.77° RMS against 0.2° settled). A wall limit too, ten
        times as long, in case the clock stops.
        """
        start = self.now
        wall_end = time.monotonic() + 10.0 * seconds + 10.0
        while self.now < start + seconds and time.monotonic() < wall_end:
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x = speed
            self.drive_pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if until and until():
                return True
        return False


def run(args, out, seed):
    """Start the world, do one stop, score it; its result."""
    os.makedirs(out, exist_ok=True)
    launch_args = LAUNCH + [f'sim_speed:={args.speed}', f'noise_seed:={seed}'] + args.launch
    with open(os.path.join(out, 'launch.log'), 'w') as log:
        launch = subprocess.Popen(['ros2', 'launch', 'aav_bringup', 'sim.launch.py',
                                   *launch_args], cwd=ROOT, start_new_session=True,
                                  stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        # Sim time: its keyboard commands carry the simulator's stamps (wall time read as
        # a clock fault: ego's "check chrony", 20 Dec).
        node = rclpy.create_node('hard_stop', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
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
    raw = dict(watch.raw, t0=t0, sway=watch.sway, level=watch.level)
    with open(os.path.join(out, 'raw.json'), 'w') as f:
        json.dump(raw, f)
    result.update({'seed': seed, 'sway': sway, 'ring': ring,
                   # The stop as asked, or in fits (a busy computer): pool() leaves it out.
                   'stutter_mps2': stutter(watch.raw['truth'], t0),
                   # Each run its own gyro draws (until 22 Dec every run drew seeds 1-64).
                   'replays': over_seeds(raw, args.replays, first_seed=seed * 10000)
                   if sway else {},
                   # The peak is judged on the replays' mean, over every run (pooled).
                   'ring_verdict': verdict(sway, ring, peak_limit_pct=math.inf)})
    with open(os.path.join(out, 'hard_stop.json'), 'w') as f:
        json.dump(result, f, indent=1)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    parser.add_argument('--out', help='folder (default ~/aav-tests/hard-stop/<time>)')
    parser.add_argument('--speed', type=float, default=3.0, help='m/s before the stop')
    parser.add_argument('--domain', type=int, default=176, help='ROS domain (at most 232)')
    parser.add_argument('--seed', type=int,
                        help="the sensors' noise seed (default: a new one each run)")
    parser.add_argument('--replays', type=int, default=64,
                        help="fresh gyro noise draws a run, replayed (the verdict's mean)")
    parser.add_argument('--runs', type=int, default=3,
                        help='live stops, each on its own seed (the next run: seed + 1); '
                             "the verdict's mean is known to about ±4 %% / sqrt(runs)")
    parser.add_argument('launch', nargs='*', help='more launch arguments, name:=value')
    args = parser.parse_args(argv)
    if not 0 < args.domain <= 232:
        parser.error('--domain: 1 to 232')
    if args.runs < 1 or args.replays < 1:
        parser.error('--runs and --replays: 1 or more')
    out = args.out or os.path.expanduser(
        f"~/aav-tests/hard-stop/{time.strftime('%Y-%m-%d-%H%M%S')}")
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    first = args.seed if args.seed is not None else random.randint(1, 100000)
    runs = [run(args, out if args.runs == 1 else os.path.join(out, f'run-{i + 1}'), first + i)
            for i in range(args.runs)]
    summary = pool(runs)
    with open(os.path.join(out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    results.keep(results_import.hard_stop_record, summary, out)
    print(json.dumps(summary, indent=1))
    bias = summary.get('bias_pct') or {}
    if bias:
        print(f"hard stop: the level body's peak {bias['mean_pct']:+.1f} % "
              f"(±{bias['uncertainty_pct']:.1f}) off the true sway, mean of {bias['runs']} "
              f"live run{'' if bias['runs'] == 1 else 's'}"
              f"{'' if bias['sure'] else ' (within 2 σ of the limit: more --runs)'}")
    print(f"hard stop: {summary['verdict']} ({out})")
    return 0 if summary['verdict'] == 'good' else 1


if __name__ == '__main__':
    sys.exit(main())
