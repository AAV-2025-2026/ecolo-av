"""
The same answers: the lidar group against the four programs it replaces, to the bit.

Step 2 of docs/designs/2026-12-13_lidar-merge.md. The same recorded clouds and radar
points go through, first, the four programs (aav_lidar's lidar_scan, aav_voxels' voxels
with the kerbs on, aav_things' things with the radar on, aav_radar_clusters'
radar_clusters), then the group (aav_lidar_group's lidar_group, all four nodes), on this
test's own ROS domain, this computer only, the same parameter file for both. Every
message they publish is kept, by topic and stamp, and the two runs must match byte for
byte: the scan, the cubes, the road, the kerbs (none in these clouds), the voxels' status (but its wall-clock
`ms`), the radar's clusters and boxes, and the things listed after each scene.

The clouds: aav_voxels' recorded ones (`python_vectors.txt`, the parity test's: a post, a
wall, parked cars, a ramp...), each played four times, 0.1 s apart, so things confirms
what it sees. The radar: aav_radar_clusters' (`cpp_vectors.txt`), one beside each cloud.
The car stands still at x = 2 m in odom; the clock is the test's (use_sim_time), moved
only after each scene, so the things' timer lists them at the same times in both runs.
Each step waits for the last one's outputs, so the order is the same in both.

Needs the workspace built and sourced: `colcon test` runs it.
"""

import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import pytest
import yaml

try:
    from aav_interfaces.msg import Things
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from builtin_interfaces.msg import Time
    from diagnostic_msgs.msg import DiagnosticStatus
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from rclpy.serialization import deserialize_message, serialize_message
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan, PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_msgs.msg import TFMessage
    from visualization_msgs.msg import MarkerArray
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

PERCEPTION = Path(__file__).resolve().parents[2]
CLOUDS = PERCEPTION / 'aav_voxels/crates/voxels/tests/python_vectors.txt'
RADAR = PERCEPTION / 'aav_radar_clusters/crates/radar-clustering/tests/cpp_vectors.txt'
# s: the first cloud's stamp; the same in both runs.
T0 = 1000.0
REPEATS = 4
NODES = ('lidar_scan', 'voxels', 'things', 'radar_clusters')


def read_clouds():
    """Return the recorded clouds' shape line and each cloud's points (lidar frame)."""
    lines = [line for line in CLOUDS.read_text().splitlines() if not line.startswith('#')]
    shape, mount, clouds, k = None, None, [], 0
    while k < len(lines):
        word, _, rest = lines[k].partition(' ')
        k += 1
        if word == 'shape':
            shape = [float(v) for v in rest.split()]
        elif word == 'mount' and mount is None:
            mount = [float(v) for v in rest.split()]
        elif word == 'points':
            n = int(rest)
            bits = np.array([[int(h, 16) for h in lines[k + i].split()] for i in range(n)],
                            dtype=np.uint32).reshape(-1, 3)
            clouds.append(bits.view(np.float32))
            k += n
    return shape, mount, clouds


def read_radar(count):
    """Return the first `count` recorded radar clouds: x, y, z, intensity, velocity."""
    clouds = []
    for line in RADAR.read_text().splitlines():
        if line.startswith('cloud '):
            if len(clouds) == count:
                break
            clouds.append([])
        elif line.startswith('point ') and clouds:
            clouds[-1].append([float(v) for v in line.split()[1:]])
    return [np.array(c, dtype=np.float32).reshape(-1, 5) for c in clouds]


def parameters(shape, mount):
    """Write the one parameter file, a block per node, as navigation.launch.py does."""
    nav2 = os.path.join(get_package_share_directory('aav_navigation'), 'config', 'nav2.yaml')
    with open(nav2) as f:
        blocks = yaml.safe_load(f)
    things_yaml = os.path.join(get_package_share_directory('aav_things'), 'config',
                               'things.yaml')
    with open(things_yaml) as f:
        things = yaml.safe_load(f)['things']['ros__parameters']
    car = {'lidar_xyz': mount[:3], 'lidar_rpy': mount[3:], 'body': shape[4:7],
           'use_sim_time': True}
    out = {
        '/lidar_scan': {'ros__parameters': {**blocks['lidar_scan']['ros__parameters'],
                                            **car}},
        '/voxels': {'ros__parameters': {**blocks['voxels']['ros__parameters'], **car,
                                        'steps': True}},
        '/things': {'ros__parameters': {**things, 'radar': True, 'use_sim_time': True}},
        '/radar_clusters': {'ros__parameters': {'eps': 0.8, 'minimum_points': 15,
                                                'use_sim_time': True}},
    }
    f = tempfile.NamedTemporaryFile('w', prefix='lidar_group_test_', suffix='.yaml',
                                    delete=False)
    with f:
        # Through JSON: no shared lists, so no YAML aliases (rcl's parser refuses them).
        yaml.safe_dump(json.loads(json.dumps(out)), f)
    return f.name


def stamp_of(t):
    """Return a time in s as a stamp."""
    sec = int(t)
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)))


def seconds(stamp):
    """Return a stamp in s, to the nanosecond."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Rig:
    """The test's node: what it plays in, and everything it hears, by topic and stamp."""

    OUTPUTS = [
        ('/sensors/lidar/scan', LaserScan if rclpy else None, 'best_effort'),
        ('/perception/voxels/cubes', PointCloud2 if rclpy else None, 'reliable'),
        ('/perception/voxels/ground', PointCloud2 if rclpy else None, 'reliable'),
        ('/perception/voxels/steps', PointCloud2 if rclpy else None, 'reliable'),
        ('/perception/voxels/status', DiagnosticStatus if rclpy else None, 'reliable'),
        ('/perception/radar/clusters', PointCloud2 if rclpy else None, 'reliable'),
        ('/perception/radar/cluster_boxes', MarkerArray if rclpy else None, 'reliable'),
        ('/world/things', Things if rclpy else None, 'reliable'),
    ]

    def __init__(self):
        self.node = rclpy.create_node('lidar_group_same_answers')
        self.heard = {}
        self.status_stamp = None
        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.subs = []
        for topic, kind, how in self.OUTPUTS:
            qos = qos_profile_sensor_data if how == 'best_effort' else reliable
            self.subs.append(self.node.create_subscription(
                kind, topic, lambda msg, topic=topic: self.hear(topic, msg), qos))
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.cloud = self.node.create_publisher(PointCloud2, '/sensors/lidar/points', newest)
        self.radar = self.node.create_publisher(PointCloud2, '/sensors/radar/points',
                                                qos_profile_sensor_data)
        self.tf = self.node.create_publisher(TFMessage, '/tf', 100)
        latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_static = self.node.create_publisher(TFMessage, '/tf_static', latched)
        self.odom = self.node.create_publisher(Odometry, '/localization/odom/local', 10)
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', 'radar_link'
        mount.transform.translation.x = 3.5
        mount.transform.translation.z = 0.5
        mount.transform.rotation.w = 1.0
        self.tf_static.publish(TFMessage(transforms=[mount]))

    def hear(self, topic, msg):
        """Keep a message by its topic and stamp (the voxels' status: the last cloud's)."""
        if topic == '/perception/voxels/status':
            # Its only wall-clock number; the rest must match.
            for kv in msg.values:
                if kv.key == 'ms':
                    kv.value = ''
            stamp = self.status_stamp
        elif topic == '/perception/radar/cluster_boxes':
            stamp = seconds(msg.markers[0].header.stamp)
        else:
            stamp = seconds(msg.header.stamp)
        self.heard.setdefault((topic, stamp), []).append(bytes(serialize_message(msg)))

    def spin(self, seconds_, until=None):
        """Spin for up to `seconds_`, or until `until()` is true."""
        end = time.monotonic() + seconds_
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if until is not None and until():
                return True
        return until is None

    def ready(self, cloud_readers):
        """Whether everything is matched: the nodes' inputs and outputs, and the clocks."""
        return (self.cloud.get_subscription_count() >= cloud_readers
                and self.radar.get_subscription_count() >= 1
                and self.tf.get_subscription_count() >= 1
                and self.odom.get_subscription_count() >= 2
                and self.clock.get_subscription_count() >= len(NODES)
                and all(s.get_publisher_count() >= 1 for s in self.subs))

    def has(self, topics, stamp):
        """Whether every topic was heard at this stamp."""
        return all((t, stamp) in self.heard for t in topics)


def play(rig, command, cloud_readers, clouds, radar):
    """Run one program (or four), play the clouds through it, return what it published."""
    rig.heard = {}
    procs = [subprocess.Popen(c, start_new_session=True, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT) for c in command]
    try:
        start = stamp_of(T0 - 1.0)
        ok = rig.spin(60.0, lambda: rig.ready(cloud_readers)
                      or any(p.poll() is not None for p in procs))
        assert ok and all(p.poll() is None for p in procs), 'not ready: ' + ' | '.join(
            p.stdout.read().decode() if p.poll() is not None else 'running' for p in procs)
        rig.clock.publish(Clock(clock=start))
        rig.spin(0.5)
        lidar_topics = ['/sensors/lidar/scan', '/perception/voxels/cubes',
                        '/perception/voxels/ground', '/perception/voxels/steps']
        radar_topics = ['/perception/radar/clusters', '/perception/radar/cluster_boxes']
        ticks = []
        i = 0
        for scene, points in enumerate(clouds):
            for _ in range(REPEATS):
                t = T0 + 0.1 * i
                stamp = stamp_of(t)
                pose = TransformStamped()
                pose.header.stamp, pose.header.frame_id = stamp, 'odom'
                pose.child_frame_id = 'base_link'
                pose.transform.translation.x = 2.0
                pose.transform.rotation.w = 1.0
                rig.tf.publish(TFMessage(transforms=[pose]))
                odom = Odometry()
                odom.header.stamp, odom.header.frame_id = stamp, 'odom'
                odom.child_frame_id = 'base_link'
                odom.pose.pose.position.x = 2.0
                odom.pose.pose.orientation.w = 1.0
                rig.odom.publish(odom)
                rig.spin(0.05)
                # The cloud, then (once its outputs are out and things has had them) the
                # radar: the same order in both runs.
                rig.status_stamp = seconds(stamp)
                rig.cloud.publish(point_cloud2.create_cloud_xyz32(
                    Header(stamp=stamp, frame_id='lidar_link'), points))
                assert rig.spin(10.0, lambda: rig.has(lidar_topics, seconds(stamp))
                                and ('/perception/voxels/status', seconds(stamp))
                                in rig.heard), f'cloud {i}: no answer'
                rig.spin(0.05)
                rig.radar.publish(point_cloud2.create_cloud(
                    Header(stamp=stamp, frame_id='radar_link'),
                    [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                     for k, n in enumerate(('x', 'y', 'z', 'intensity', 'velocity'))],
                    radar[scene % len(radar)]))
                assert rig.spin(10.0, lambda: rig.has(radar_topics, seconds(stamp))), \
                    f'radar {i}: no answer'
                rig.spin(0.05)
                i += 1
            # The scene's end: things has had every cloud; move the clock so it lists them.
            rig.spin(0.3)
            tick = stamp_of(T0 + 0.1 * (i - 1) + 0.05)
            rig.clock.publish(Clock(clock=tick))
            assert rig.spin(10.0, lambda: ('/world/things', seconds(tick)) in rig.heard), \
                f'scene {scene}: no things listed'
            ticks.append(seconds(tick))
        rig.spin(0.3)
    finally:
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in procs:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
    assert all(p.returncode == 0 for p in procs), 'a program did not stop cleanly on Ctrl-C'
    # The things listed at each tick (its timer may list more than once at a tick).
    return {key: v for key, v in rig.heard.items()
            if key[0] != '/world/things' or key[1] in ticks}


def program(package, executable):
    """Return an installed program's path."""
    return os.path.join(get_package_prefix(package), 'lib', package, executable)


def test_the_group_answers_as_the_four_programs():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(160 + os.getpid() % 40)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    shape, mount, clouds = read_clouds()
    radar = read_radar(len(clouds))
    params = parameters(shape, mount)
    args = ['--ros-args', '--params-file', params]
    four = [[program('aav_lidar', 'lidar_scan')] + args,
            [program('aav_voxels', 'voxels')] + args,
            [program('aav_things', 'things')] + args,
            [program('aav_radar_clusters', 'radar_clusters')] + args]
    group = [[program('aav_lidar_group', 'lidar_group'),
              '--nodes', ','.join(NODES)] + args]
    rclpy.init()
    try:
        rig = Rig()
        separate = play(rig, four, 2, clouds, radar)
        together = play(rig, group, 1, clouds, radar)
        rig.node.destroy_node()
    finally:
        rclpy.try_shutdown()
        os.remove(params)

    # Something to compare: things were listed, the radar clustered. (No kerbs: these
    # clouds' steps are feet of posts and walls, which the kerbs leave out.)
    def read(topic, kind):
        return [deserialize_message(v[-1], kind) for k, v in sorted(separate.items())
                if k[0] == topic]

    listed = read('/world/things', Things)
    assert len(listed) == len(clouds)
    assert sum(len(m.things) for m in listed) >= len(clouds), 'few things listed'
    assert any(m.width for m in read('/perception/radar/clusters', PointCloud2))
    print(f'{len(separate)} messages; things listed after each scene: '
          f'{[len(m.things) for m in listed]}; with a radar speed: '
          f'{sum(t.radar for m in listed for t in m.things)}')
    assert sorted(separate) == sorted(together), (
        'different messages: only the four: '
        f'{sorted(set(separate) - set(together))[:5]}, only the group: '
        f'{sorted(set(together) - set(separate))[:5]}')
    differ = [k for k in separate if separate[k][-1] != together[k][-1]]
    assert not differ, f'{len(differ)} of {len(separate)} messages differ: {differ[:5]}'
