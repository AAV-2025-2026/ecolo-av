"""
The ghost_obstacle process, both twins: the Rust one (the default) and the Python one.

Each test starts the built node on a ROS domain of its own, on this computer only, with
config/ghost_obstacle.yaml, plays TF (map -> odom -> base_link, the car at map x 5,
facing +x), and places the ghost as `pixi run ghost` does: set_parameters_atomically.
The scan (720 beams, inf with no ghost) and the marker must say the same in both: the
ghost's near edge 10 m past the bumper, then a new size where it stands, then gone.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import math
import os
import signal
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from aav_description import vehicle
    from geometry_msgs.msg import TransformStamped
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from visualization_msgs.msg import Marker
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

PACKAGES = {'rust': 'aav_ghost', 'python': 'aav_ghost_py'}
CAR_X = 5.0             # m: the car in map, facing +x


def stop(node):
    if node.poll() is None:
        os.killpg(node.pid, signal.SIGINT)
        try:
            return node.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(node.pid, signal.SIGKILL)
            node.wait()
    return None


def link(parent, child, x, stamp):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.header.stamp = stamp
    t.transform.translation.x = x
    t.transform.rotation.w = 1.0
    return t


@pytest.mark.parametrize('impl', ['rust', 'python'])
def test_placed_resized_and_gone_as_the_ghost_command_does(impl):
    domain = int(os.environ.get('AAV_TEST_DOMAIN')
                 or 170 + (os.getpid() + (impl == 'python')) % 20)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    package = PACKAGES[impl]
    exe = os.path.join(get_package_prefix(package), 'lib', package, 'ghost_obstacle')
    config = os.path.join(get_package_share_directory('aav_ghost'), 'config',
                          'ghost_obstacle.yaml')
    node = subprocess.Popen([exe, '--ros-args', '--params-file', config],
                            env=env, start_new_session=True)
    body = vehicle.load()['vehicle']['body']
    front = body['length'] - body['rear_overhang']
    rclpy.init(domain_id=domain)
    try:
        ros = rclpy.create_node('ghost_test')
        seen = {}
        ros.create_subscription(LaserScan, '/safety/ghost/scan',
                                lambda m: seen.__setitem__('scan', m), 10)
        ros.create_subscription(Marker, '/safety/ghost/marker',
                                lambda m: seen.__setitem__('marker', m), 10)
        latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        static = ros.create_publisher(TFMessage, '/tf_static', latched)
        static.publish(TFMessage(transforms=[
            link('map', 'odom', 0.0, ros.get_clock().now().to_msg())]))
        moving = ros.create_publisher(TFMessage, '/tf', 100)
        ros.create_timer(0.05, lambda: moving.publish(TFMessage(transforms=[
            link('odom', 'base_link', CAR_X, ros.get_clock().now().to_msg())])))

        def wait_for(test, seconds, what):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(ros, timeout_sec=0.02)
                if test():
                    return
            raise AssertionError(f'{impl}: {what}')

        def set_atomically(**values):
            client = AsyncParameterClient(ros, '/ghost_obstacle')
            assert client.wait_for_services(timeout_sec=20.0), f'{impl}: no parameters'
            future = client.set_parameters_atomically(
                [Parameter(k, value=v) for k, v in values.items()])
            rclpy.spin_until_future_complete(ros, future, timeout_sec=10.0)
            assert future.result() is not None and future.result().result.successful, impl

        # No ghost: 720 inf beams, the marker DELETE.
        wait_for(lambda: 'scan' in seen and 'marker' in seen, 20, 'the scan and marker')
        scan = seen['scan']
        assert scan.header.frame_id == 'base_link'
        assert len(scan.ranges) == 720 and all(math.isinf(r) for r in scan.ranges)
        assert scan.angle_min == pytest.approx(-math.pi)
        assert scan.angle_increment == pytest.approx(math.radians(0.5))
        assert (scan.range_min, scan.range_max) == pytest.approx((0.2, 30.0))
        assert scan.scan_time == pytest.approx(0.1)
        assert seen['marker'].action == Marker.DELETE

        # ghost ahead 10: the near edge 10 m past the bumper, straight ahead.
        set_atomically(ahead=10.0, enabled=True)
        wait_for(lambda: seen['marker'].action == Marker.ADD, 5, 'the ghost placed')
        m = seen['marker']
        assert m.header.frame_id == 'map' and (m.ns, m.id) == ('ghost', 0)
        assert m.type == Marker.CYLINDER
        assert m.pose.position.x == pytest.approx(CAR_X + front + 10.0 + 0.25)
        assert (m.scale.x, m.scale.z) == pytest.approx((0.5, 1.7))
        wait_for(lambda: math.isfinite(seen['scan'].ranges[360]), 5, 'the ghost in the scan')
        assert seen['scan'].ranges[360] == pytest.approx(front + 10.0, abs=1e-4)
        hits = sum(math.isfinite(r) for r in seen['scan'].ranges)
        assert 5 <= hits <= 7, (impl, hits)
        stamp = seen['scan'].header.stamp
        assert stamp.sec > 0, f"{impl}: the scan has TF's stamp"

        # ghost size 0.3 1.2: where it stands.
        set_atomically(width=0.3, height=1.2)
        wait_for(lambda: seen['marker'].scale.x == pytest.approx(0.3), 5, 'the new size')
        assert seen['marker'].pose.position.x == pytest.approx(CAR_X + front + 10.0 + 0.25)

        # ghost off: gone, and the scan clears.
        set_atomically(enabled=False)
        wait_for(lambda: seen['marker'].action == Marker.DELETE, 5, 'the ghost gone')
        wait_for(lambda: all(math.isinf(r) for r in seen['scan'].ranges), 5, 'a clear scan')
        ros.destroy_node()
    finally:
        rclpy.shutdown()
        code = stop(node)
    assert code in (0, -signal.SIGINT, None), f'{impl}: exit {code}'
