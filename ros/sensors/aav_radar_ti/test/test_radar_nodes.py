"""
The Rust radar processes themselves: pcl_pub on two pseudo-terminals, and the pretend radar.

pcl_pub must send the cfg to the command port, then publish a frame from the data port as
x forward, y left (best effort), and send sensorStop when stopped. mock_radar_publisher
must publish its 36 static points.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import os
import pty
import select
import signal
import struct
import subprocess
import termios
import threading
import time
import tty

import pytest

try:
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

MAGIC = b'\x02\x01\x04\x03\x06\x05\x08\x07'


def one_point_frame():
    """One point (TI's x right, y forward) and its SNR: published as (5, -1, 0.5, 12, -2)."""
    return (MAGIC + bytes(20) + struct.pack('<3I', 1, 2, 0)
            + struct.pack('<2I4f', 1, 16, 1.0, 5.0, 0.5, -2.0)
            + struct.pack('<2I2H', 7, 4, 120, 0))


def start(executable, *params):
    exe = os.path.join(get_package_prefix('aav_radar_ti'), 'lib', 'aav_radar_ti', executable)
    args = [exe, '--ros-args']
    for p in params:
        args += ['-p', p]
    return subprocess.Popen(args, env=dict(os.environ), start_new_session=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


def stop(node):
    if node.poll() is None:
        os.killpg(node.pid, signal.SIGINT)
        try:
            node.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(node.pid, signal.SIGKILL)
            node.wait()
    return node.stdout.read().decode(errors='replace')


class Drain(threading.Thread):
    """Reads what the node writes to a pseudo-terminal, so its small buffer never fills."""

    def __init__(self, fd):
        super().__init__(daemon=True)
        self.fd, self.got = fd, b''
        self.done = threading.Event()

    def run(self):
        # select with a timeout, never a blocking read: closing a pseudo-terminal while
        # another thread reads it hangs on macOS.
        while not self.done.is_set():
            ready, _, _ = select.select([self.fd], [], [], 0.1)
            if not ready:
                continue
            try:
                chunk = os.read(self.fd, 4096)
            except OSError:
                return
            if not chunk:
                return
            self.got += chunk


def tty_raw(fd):
    """No echo, no line editing: the bytes pass as they are."""
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    attrs[3] &= ~termios.ECHO
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


@pytest.fixture
def ros():
    os.environ['ROS_DOMAIN_ID'] = (os.environ.get('AAV_TEST_DOMAIN')
                                   or str(190 + os.getpid() % 10))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    node = rclpy.create_node('radar_test')
    yield node
    node.destroy_node()
    rclpy.shutdown()


def floats(msg):
    return [struct.unpack_from('<5f', bytes(msg.data), 20 * i) for i in range(msg.width)]


def test_pcl_pub_sends_the_cfg_and_publishes_a_frame(ros):
    cmd_main, cmd_side = pty.openpty()
    data_main, data_side = pty.openpty()
    for fd in (cmd_side, data_side):
        tty_raw(fd)
    os.set_blocking(data_main, False)
    drain = Drain(cmd_main)
    drain.start()
    clouds = []
    ros.create_subscription(PointCloud2, '/sensors/radar/points', clouds.append,
                            qos_profile_sensor_data)
    node = start('pcl_pub', f'command_port:={os.ttyname(cmd_side)}',
                 f'data_port:={os.ttyname(data_side)}', 'command_baud:=0', 'data_baud:=0',
                 'topic:=/sensors/radar/points')
    try:
        end = time.monotonic() + 20
        while not clouds and time.monotonic() < end and node.poll() is None:
            # Each frame ends where the next one's magic word starts.
            try:
                os.write(data_main, one_point_frame())
            except BlockingIOError:
                pass
            for _ in range(3):
                rclpy.spin_once(ros, timeout_sec=0.1)
        assert clouds, 'no cloud published'
        msg = clouds[-1]
        assert msg.header.frame_id == 'radar_link'
        assert [f.name for f in msg.fields] == ['x', 'y', 'z', 'intensity', 'velocity']
        assert msg.point_step == 20 and msg.width == 1 and msg.is_dense
        assert floats(msg) == [(5.0, -1.0, 0.5, 12.0, -2.0)]
    finally:
        log = stop(node)
    time.sleep(0.3)
    drain.done.set()
    drain.join()
    sent = drain.got.decode(errors='replace')
    with open(os.path.join(get_package_share_directory('aav_radar_ti'), 'cfg', 'base.cfg')) as f:
        first = next(line.strip() for line in f if not line.startswith('%'))
    assert sent.startswith(first + '\n'), sent[:80]
    assert 'sensorStart\n' in sent and sent.endswith('sensorStop\n'), (sent[-80:], log)
    for fd in (cmd_main, cmd_side, data_main, data_side):
        os.close(fd)


def test_mock_radar_publishes_its_static_clusters(ros):
    clouds = []
    ros.create_subscription(PointCloud2, '/sensors/radar/mock_test', clouds.append,
                            qos_profile_sensor_data)
    node = start('mock_radar_publisher', 'topic:=/sensors/radar/mock_test', 'mode:=static')
    try:
        end = time.monotonic() + 20
        while not clouds and time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        assert clouds, 'no cloud published'
        msg = clouds[-1]
        assert msg.width == 36 and msg.header.frame_id == 'radar_link'
        x, y, *_ = floats(msg)[0]
        assert abs(x - (2.2 + 0.15 * 0.55)) < 1e-5 and abs(y - 1.2) < 1e-5
    finally:
        stop(node)
