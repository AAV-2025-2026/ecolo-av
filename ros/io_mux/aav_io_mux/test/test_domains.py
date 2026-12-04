"""
domains.car_on: who holds a ROS domain (docs/designs/2026-12-03_digital-twin.md, section 3).

On a private domain on this computer: a car announced on /system/car (latched, before the
probe arrives) is found by its name; a node with no announcement is UNNAMED.
"""

import os
import threading

import pytest

try:
    from aav_interfaces.msg import CarInfo
    from aav_io_mux.domains import car_on, free_domain, UNNAMED
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

pytestmark = pytest.mark.skipif(not HAVE_ROS, reason='needs ROS 2 and the built workspace')


class Announcer:
    """A node on `domain`, spun in a thread; with a name, it announces that car."""

    def __init__(self, domain, name=None, node_name='car_test'):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node(node_name, context=self.context)
        if name:
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub = self.node.create_publisher(CarInfo, '/system/car', latched)
            self.pub.publish(CarInfo(name=name, colour='#3cb44b', kind=CarInfo.VIRTUAL_CAR,
                                     domain=domain, car_file='virtual.yaml'))
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        self.thread.join(timeout=5)


@pytest.fixture
def domain():
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    return int(os.environ.get('AAV_TEST_DOMAIN') or free_domain())


def test_car_on_finds_a_car_announced_on_a_free_domain(domain):
    car = Announcer(domain, 'mppi-1')
    try:
        assert car_on(domain, look=5.0) == 'mppi-1'
    finally:
        car.close()


def test_a_stack_with_no_car_file_holds_its_domain_unnamed(domain):
    other = Announcer(domain)
    try:
        assert car_on(domain, look=3.0) == UNNAMED
    finally:
        other.close()


def test_the_launch_processs_own_node_doesnt_hold_the_domain(domain):
    # ros2 launch starts launch_ros_<pid> before the launch file's check (3 Dec).
    launch_node = f'launch_ros_{os.getpid()}'
    own = Announcer(domain, node_name=launch_node)
    try:
        assert car_on(domain, look=3.0) is None
    finally:
        own.close()


def test_an_empty_domain_is_free(domain):
    assert car_on(domain, look=2.0) is None
