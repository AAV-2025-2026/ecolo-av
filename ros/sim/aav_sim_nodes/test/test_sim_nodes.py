"""
Ravensim's Rust nodes as processes: each one's topics, fields, QoS and /system/source.

Each test starts one binary with its parameters on a ROS domain of its own, feeds it what
the simulator would, and reads what comes out, as the Python nodes' callers did. Needs
the workspace built and sourced: `colcon test` runs it.
"""

import math
import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.msg import DataSource, SensorSource
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                           ReliabilityPolicy)
    from sensor_msgs.msg import BatteryState
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

LATCHED = None if rclpy is None else QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)
SENSOR_DATA = None if rclpy is None else qos_profile_sensor_data


@pytest.fixture(scope='module')
def ros():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(190 + os.getpid() % 10)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('sim_nodes_test')
    yield node
    node.destroy_node()
    rclpy.shutdown()


class Running:
    """One of the package's binaries, started in its own process group."""

    def __init__(self, name, **params):
        exe = os.path.join(get_package_prefix('aav_sim_nodes'), 'lib', 'aav_sim_nodes', name)
        args = [exe, '--ros-args']
        for key, value in params.items():
            args += ['-p', f'{key}:={value}']
        self.proc = subprocess.Popen(args, start_new_session=True, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.stop()

    def stop(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait()
        return self.proc.stdout.read().decode(errors='replace')


def spin_until(ros, done, seconds=10.0, each=None):
    """Spin until done() (calling each() between spins); return done()."""
    end = time.monotonic() + seconds
    while not done() and time.monotonic() < end:
        if each is not None:
            each()
        rclpy.spin_once(ros, timeout_sec=0.05)
    return done()


def sources_from(ros, announcer, seconds=10.0):
    """The announcer's latched /system/source message."""
    got = []
    sub = ros.create_subscription(
        DataSource, '/system/source',
        lambda m: got.append(m) if m.announcer == announcer else None, LATCHED)
    spin_until(ros, lambda: got, seconds)
    ros.destroy_subscription(sub)
    assert got, f'{announcer} announced nothing'
    return got[-1]


def test_mock_battery_drains_and_says_bench(ros):
    states = []
    sub = ros.create_subscription(BatteryState, '/vehicle/battery', states.append, 10)
    with Running('mock_battery', full_voltage=50.0, empty_voltage=40.0, hours=1.0):
        assert spin_until(ros, lambda: len(states) >= 2), 'no battery'
        msg = states[-1]
        assert msg.header.frame_id == 'base_link'
        assert 49.9 < msg.voltage <= 50.0
        assert math.isclose(msg.percentage, (msg.voltage - 40.0) / 10.0, rel_tol=1e-5)
        assert math.isnan(msg.current) and math.isnan(msg.capacity) and msg.present
        assert msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        said = sources_from(ros, 'mock_battery')
        assert [(s.name, s.topic, s.source) for s in said.sensors] == [
            ('battery', '/vehicle/battery', SensorSource.BENCH)]
    ros.destroy_subscription(sub)


def test_a_stand_in_never_says_real():
    with Running('mock_battery', source='real') as node:
        node.proc.wait(10)
        assert node.proc.returncode not in (0, None)
        assert 'bench or sim' in node.stop()
