"""
The Rust ntrip_client process itself, against a pretend caster on this computer.

The caster (a thread here, on 127.0.0.1) answers NTRIP 1's ICY 200 OK and sends RTCM
10403's example message 1005 twice, with noise between. The node must publish each frame,
whole, on /sensors/gps/rtcm; send the login from AAV_NTRIP_USER and AAV_NTRIP_PASSWORD;
and, once a fix comes on /sensors/gps/fix, send its $GPGGA line to the caster.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import base64
import os
import signal
import socket
import subprocess
import tempfile
import threading
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rtcm_msgs.msg import Message
    from sensor_msgs.msg import NavSatFix
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

MSG_1005 = bytes([
    0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4, 0xBD,
    0x62, 0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
])


class Caster(threading.Thread):
    """
    One client: reads its request, streams two frames, then collects what it sends.

    The frames wait for `go`: the test sets it once its subscriber hears the node, so
    they can't all be published before anyone listens (CI, 19 Dec: "no RTCM published").
    """

    def __init__(self):
        super().__init__(daemon=True)
        self.server = socket.socket()
        self.server.bind(('127.0.0.1', 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.request = b''
        self.sent_back = b''
        self.done = threading.Event()
        self.go = threading.Event()

    def run(self):
        conn, _ = self.server.accept()
        conn.settimeout(0.2)
        while b'\r\n\r\n' not in self.request:
            try:
                self.request += conn.recv(1024)
            except socket.timeout:
                pass
        head, _, rest = self.request.partition(b'\r\n\r\n')
        self.request, self.sent_back = head, rest
        self.go.wait(15)
        conn.sendall(b'ICY 200 OK\r\n' + MSG_1005 + b'noise' + MSG_1005)
        while not self.done.is_set():
            try:
                data = conn.recv(1024)
            except socket.timeout:
                continue
            if not data:
                break
            self.sent_back += data
        conn.close()


def test_frames_out_login_and_position_back():
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(170 + os.getpid() % 10)
    caster = Caster()
    caster.start()
    home = tempfile.mkdtemp()
    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               HOME=home, AAV_NTRIP_USER='tester', AAV_NTRIP_PASSWORD='not-a-secret')
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    exe = os.path.join(get_package_prefix('aav_ntrip'), 'lib', 'aav_ntrip', 'ntrip_client')
    node = subprocess.Popen(
        [exe, '--ros-args', '-p', 'host:=127.0.0.1', '-p', f'port:={caster.port}',
         '-p', 'mountpoint:=TEST', '-p', 'ntrip_version:=1', '-p', 'gga_interval:=0.5'],
        env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        ros = rclpy.create_node('ntrip_client_test')
        seen = []
        ros.create_subscription(Message, '/sensors/gps/rtcm', seen.append, 10)
        fixes = ros.create_publisher(NavSatFix, '/sensors/gps/fix', qos_profile_sensor_data)

        def send_fix():
            fix = NavSatFix()
            fix.header.frame_id = 'gps_link'
            fix.status.status = 0
            fix.latitude, fix.longitude, fix.altitude = 45.3867, -75.6961, 63.0
            fixes.publish(fix)

        ros.create_timer(0.1, send_fix)
        end = time.monotonic() + 20
        # The caster streams once the node's RTCM publisher and this subscriber have met.
        while ros.count_publishers('/sensors/gps/rtcm') == 0 and time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        caster.go.set()
        while (len(seen) < 2 or b'$GPGGA' not in caster.sent_back) and time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        assert len(seen) == 2, f'{len(seen)} RTCM frames published, not 2'
        assert all(bytes(m.message) == MSG_1005 for m in seen)
        assert seen[0].header.frame_id == 'gps_link'
        head = caster.request.decode()
        assert head.startswith('GET /TEST HTTP/1.0\r\n'), head
        login = base64.b64encode(b'tester:not-a-secret').decode()
        assert f'Authorization: Basic {login}' in head
        line = caster.sent_back.decode(errors='replace')
        assert '$GPGGA,' in line and ',4523.20200,N,07541.76600,W,1,' in line, line
        ros.destroy_node()
    finally:
        caster.done.set()
        rclpy.shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)
                node.wait()
    log = node.stdout.read().decode(errors='replace')
    assert 'not-a-secret' not in log, 'the password reached the log'
    assert node.returncode in (0, -signal.SIGINT), (node.returncode, log)
