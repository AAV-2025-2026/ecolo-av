"""
The stands model's processes: stands.launch.py on the test lot, on its own ROS domain.

The wheels say 1 m/s and the twin moves on; the IMU and GPS stand-ins speak; a pretend
real scan with a point 2 m away and one 10 m away comes back with the near one kept, the
far one replaced by the lot's own walls; /system/lidar_merge says so. And everything
announced on /system/source is STANDS: never REAL, never SIM. Needs the workspace built
and sourced: `colcon test` runs it.
"""

import os
import signal
import struct
import subprocess
import time

import pytest

try:
    from aav_interfaces.msg import DataSource, SensorSource
    from ackermann_msgs.msg import AckermannDriveStamped
    from ament_index_python.packages import get_package_share_directory
    from diagnostic_msgs.msg import DiagnosticStatus
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, NavSatFix, PointCloud2, PointField
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

STANDS_NODES = {'stands_twin', 'lidar_merge', 'sim_gps'}


def env():
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(150 + os.getpid() % 30)
    e = dict(os.environ, ROS_DOMAIN_ID=ros_domain,
             ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: e[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    return e


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def scan(stamp, points):
    """A real lidar's cloud in lidar_link: x, y, z, intensity (float32), ring (uint16)."""
    fields = [PointField(name=n, offset=o, datatype=t, count=1)
              for n, o, t in (('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7),
                              ('ring', 16, 4))]
    data = b''.join(struct.pack('<ffffHxx', x, y, z, 50.0, 3) for x, y, z in points)
    msg = PointCloud2(height=1, width=len(points), fields=fields, is_bigendian=False,
                      point_step=20, row_step=20 * len(points), data=data, is_dense=True)
    msg.header.stamp = stamp
    msg.header.frame_id = 'lidar_link'
    return msg


def xyz(cloud):
    step = cloud.point_step
    return [struct.unpack_from('<fff', bytes(cloud.data), i * step)
            for i in range(cloud.width * cloud.height)]


def test_the_stands_model_moves_merges_and_says_stands():
    world = os.path.join(get_package_share_directory('aav_sim_models'), 'worlds',
                         'test_lot.sdf')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'aav_stands', 'stands.launch.py', f'world:={world}',
         'start_x:=0', 'start_y:=0', 'start_yaw:=0'],
        env=env(), start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        me = rclpy.create_node('stands_nodes_test')
        got = {'source': [], 'truth': [], 'imu': 0, 'fix': 0, 'points': [], 'health': []}
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        me.create_subscription(DataSource, '/system/source',
                               lambda m: got['source'].append(m), latched)
        me.create_subscription(Odometry, '/vehicle/sim/truth',
                               lambda m: got['truth'].append(m.pose.pose.position.x), 10)
        me.create_subscription(Imu, '/sensors/imu/data_raw',
                               lambda m: got.update(imu=got['imu'] + 1), 10)
        me.create_subscription(NavSatFix, '/sensors/gps/fix',
                               lambda m: got.update(fix=got['fix'] + 1), 10)
        me.create_subscription(PointCloud2, '/sensors/lidar/points',
                               lambda m: got['points'].append(m), 10)
        me.create_subscription(DiagnosticStatus, '/system/lidar_merge',
                               lambda m: got['health'].append(m), 10)
        odom = me.create_publisher(Odometry, '/vehicle/odom', 10)
        cmd = me.create_publisher(AckermannDriveStamped, '/ego/actuator_cmd', 10)
        raw = me.create_publisher(PointCloud2, '/sensors/lidar/points_raw', 10)

        def spin(seconds, every=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if every:
                    every()
                rclpy.spin_once(me, timeout_sec=0.05)

        def drive():
            o = Odometry()
            o.header.stamp = me.get_clock().now().to_msg()
            o.twist.twist.linear.x = 1.0
            odom.publish(o)
            cmd.publish(AckermannDriveStamped())

        # Start-up (the lot's world is read), then 3 s at 1 m/s.
        spin(8.0)
        start = got['truth'][-1] if got['truth'] else None
        spin(3.0, drive)
        assert start is not None, 'no /vehicle/sim/truth'
        assert got['truth'][-1] - start > 2.0, f'the twin moved {got["truth"][-1] - start} m'
        assert got['imu'] > 50 and got['fix'] > 5, (got['imu'], got['fix'])

        # A real scan: one point 2 m ahead (kept), one 10 m ahead (replaced).
        for _ in range(10):
            raw.publish(scan(me.get_clock().now().to_msg(), [(2.0, 0.0, 0.0),
                                                              (10.0, 0.0, 0.0)]))
            spin(0.3)
        assert got['points'], 'no merged cloud'
        merged = xyz(got['points'][-1])
        assert (2.0, 0.0, 0.0) in merged
        assert (10.0, 0.0, 0.0) not in merged
        assert len(merged) > 100, 'the lot cast from the twin: its ground and walls'
        health = {v.key: v.value for v in got['health'][-1].values}
        assert got['health'][-1].level == DiagnosticStatus.OK, got['health'][-1].message
        assert health['near'] == '1' and int(health['far']) > 100, health

        # Everything announced is STANDS, from the three stands parts at least.
        announcers = {m.announcer for m in got['source']}
        assert STANDS_NODES <= announcers, announcers
        kinds = {(m.announcer, s.topic, s.source) for m in got['source'] for s in m.sensors}
        assert kinds and all(k[2] == SensorSource.STANDS for k in kinds), kinds
        assert {k[1] for k in kinds} >= {'/sensors/imu/data_raw', '/sensors/gps/fix',
                                         '/sensors/lidar/points'}
        me.destroy_node()
    finally:
        rclpy.shutdown()
        stop(launch)
