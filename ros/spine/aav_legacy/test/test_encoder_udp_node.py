"""
The Rust encoder_udp process itself, fed wheel-encoder packets over UDP on this computer.

Packets of 2 counts every 0.1 s must come out on /vehicle/odom as 2 x metres per count /
0.1 s, in odom -> base_link; packets of 0 counts as a standstill, nearly certain; and no
packets at all as nothing published.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import math
import os
import signal
import socket
import struct
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix
    from nav_msgs.msg import Odometry
    import rclpy
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def test_packets_in_odometry_out():
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(200 + os.getpid() % 10)
    os.environ.update(ROS_DOMAIN_ID=ros_domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    port = free_port()
    exe = os.path.join(get_package_prefix('aav_legacy'), 'lib', 'aav_legacy', 'encoder_udp')
    node = subprocess.Popen(
        [exe, '--ros-args', '-r', '__ns:=/', '-p', f'port:={port}',
         '-p', 'bind_address:=127.0.0.1', '-p', 'wheel_diameter:=0.30',
         '-p', 'counts_per_rev:=8'],
        env=dict(os.environ), start_new_session=True,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rclpy.init()
    try:
        ros = rclpy.create_node('encoder_udp_test')
        odom = []
        ros.create_subscription(Odometry, '/vehicle/odom', odom.append, 10)

        def run(seconds, counts):
            end = time.monotonic() + seconds
            next_packet = 0.0
            while time.monotonic() < end:
                if counts is not None and time.monotonic() >= next_packet:
                    sender.sendto(struct.pack('>i', counts), ('127.0.0.1', port))
                    next_packet = time.monotonic() + 0.1
                rclpy.spin_once(ros, timeout_sec=0.02)

        # Nothing sent: nothing published.
        run(1.0, None)
        assert not odom, 'published with no packets'

        run(3.0, 2)
        assert odom, 'nothing published'
        msg = odom[-1]
        assert (msg.header.frame_id, msg.child_frame_id) == ('odom', 'base_link')
        want = 2 * math.pi * 0.30 / 8 / 0.1
        assert msg.twist.twist.linear.x == pytest.approx(want, rel=0.25)
        assert msg.twist.covariance[0] == pytest.approx(0.05)
        assert msg.pose.covariance[0] == pytest.approx(1e3)

        run(2.0, 0)
        msg = odom[-1]
        assert msg.twist.twist.linear.x == 0.0
        assert msg.twist.covariance[0] == pytest.approx(1e-6)
        ros.destroy_node()
    finally:
        sender.close()
        rclpy.shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)
                node.wait()
    log = node.stdout.read().decode(errors='replace')
    assert node.returncode in (0, -signal.SIGINT), (node.returncode, log)
