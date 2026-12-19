"""
The Rust battery_monitor process itself, fed VE.Direct text through a pseudo-terminal.

A reading block must come out on /vehicle/battery (volts, amps, a 0 to 1 share, frame
base_link) and /vehicle/battery/heartbeat; a history block and a bad block must not.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import math
import os
import pty
import signal
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import String
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')


def frame(fields):
    """VE.Direct text for one block, with a checksum that makes it sum to 0."""
    body = ''.join(f'\r\n{key}\t{value}' for key, value in fields) + '\r\nChecksum\t'
    total = sum(body.encode('latin-1')) % 256
    return body.encode('latin-1') + bytes([(256 - total) % 256]) + b'\r'


READING = [('V', '51200'), ('I', '-1500'), ('SOC', '987'), ('VS', '12100')]


def test_a_reading_out_history_and_bad_blocks_not():
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(180 + os.getpid() % 10)
    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    main, side = pty.openpty()
    exe = os.path.join(get_package_prefix('aav_battery_victron'), 'lib', 'aav_battery_victron',
                       'battery_monitor')
    node = subprocess.Popen(
        [exe, '--ros-args', '-p', f'port:={os.ttyname(side)}', '-p', 'baud:=0'],
        env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        ros = rclpy.create_node('battery_monitor_test')
        states, beats = [], []
        ros.create_subscription(BatteryState, '/vehicle/battery', states.append, 10)
        ros.create_subscription(String, '/vehicle/battery/heartbeat', beats.append, 10)
        end = time.monotonic() + 20
        # Repeat the reading until it arrives: the first may come before discovery.
        while not (states and beats) and time.monotonic() < end:
            os.write(main, frame(READING))
            for _ in range(5):
                rclpy.spin_once(ros, timeout_sec=0.1)
        assert states and beats, 'nothing published'
        msg = states[-1]
        assert msg.header.frame_id == 'base_link'
        assert math.isclose(msg.voltage, 51.2, rel_tol=1e-6)
        assert math.isclose(msg.current, -1.5, rel_tol=1e-6)
        assert math.isclose(msg.percentage, 0.987, rel_tol=1e-6)
        assert [round(v, 3) for v in msg.cell_voltage] == [51.2, 12.1]
        assert math.isnan(msg.temperature) and msg.present
        assert msg.location == 'Battery Pack' and msg.serial_number == 'BW12500'
        assert beats[-1].data.startswith('Current Time: ')

        # A history block and a bad block: nothing more comes out.
        time.sleep(0.3)
        for _ in range(5):
            rclpy.spin_once(ros, timeout_sec=0.1)
        count = len(states)
        bad = bytearray(frame(READING))
        bad[3] ^= 1
        os.write(main, frame([('H1', '-1000'), ('H2', '-500')]) + bytes(bad))
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        assert len(states) == count
        ros.destroy_node()
    finally:
        rclpy.shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)
                node.wait()
        os.close(main)
        os.close(side)
    log = node.stdout.read().decode(errors='replace')
    assert node.returncode in (0, -signal.SIGINT), (node.returncode, log)
