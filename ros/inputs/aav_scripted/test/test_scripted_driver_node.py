"""
The Rust scripted_driver process: a goal driven to the end, one refused, one taken over.

Needs the workspace built and sourced: `colcon test` runs it, on a ROS domain of its own.
"""

import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.action import ScriptedDrive
    from ament_index_python.packages import get_package_prefix
    from ament_index_python.resources import has_resource
    from geometry_msgs.msg import TwistStamped
    import rclpy
    from rclpy.action import ActionClient
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(
    rclpy is None or not has_resource('packages', 'aav_scripted'),
    reason='needs the workspace built and sourced: colcon test')


@pytest.fixture(scope='module')
def ros():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(170 + os.getpid() % 10)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    exe = os.path.join(get_package_prefix('aav_scripted'), 'lib', 'aav_scripted',
                       'scripted_driver')
    proc = subprocess.Popen([exe], start_new_session=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node('scripted_driver_test')
    yield node
    node.destroy_node()
    rclpy.shutdown()
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    assert proc.returncode in (0, -signal.SIGINT), proc.stdout.read().decode()


def wait(ros, future, seconds=20.0, each=None):
    end = time.monotonic() + seconds
    while not future.done() and time.monotonic() < end:
        if each is not None:
            each()
        rclpy.spin_once(ros, timeout_sec=0.02)
    assert future.done(), 'no answer'
    return future.result()


def goal(**fields):
    g = ScriptedDrive.Goal(target_speed=1.0, acceleration=4.0, deceleration=4.0,
                           hold_time=0.3)
    for k, v in fields.items():
        setattr(g, k, v)
    return g


def test_a_goal_speeds_up_holds_slows_and_ends_with_zeros(ros):
    sent = []
    sub = ros.create_subscription(TwistStamped, '/drivers/scripted/cmd_vel', sent.append, 50)
    client = ActionClient(ros, ScriptedDrive, '/scripted_drive')
    assert client.wait_for_server(timeout_sec=10)
    handle = wait(ros, client.send_goal_async(goal(curvature=0.5)))
    assert handle.accepted
    result = wait(ros, handle.get_result_async()).result
    assert result.success and result.message == 'done'
    assert 0.4 < result.duration < 3.0
    end = time.monotonic() + 0.5
    while time.monotonic() < end:
        rclpy.spin_once(ros, timeout_sec=0.02)
    speeds = [m.twist.linear.x for m in sent]
    assert max(speeds) == pytest.approx(1.0)
    assert speeds[-5:] == [0.0] * 5
    top = max(sent, key=lambda m: m.twist.linear.x)
    assert top.twist.angular.z == pytest.approx(0.5) and top.header.frame_id == 'base_link'
    ros.destroy_subscription(sub)


def test_a_goal_above_max_speed_is_refused(ros):
    client = ActionClient(ros, ScriptedDrive, '/scripted_drive')
    assert client.wait_for_server(timeout_sec=10)
    assert not wait(ros, client.send_goal_async(goal(target_speed=3.0))).accepted


def test_someone_else_driving_ends_the_goal(ros):
    mux = ros.create_publisher(TwistStamped, '/control/cmd_vel', 10)
    client = ActionClient(ros, ScriptedDrive, '/scripted_drive')
    handle = wait(ros, client.send_goal_async(goal(hold_time=30.0)))
    assert handle.accepted
    time.sleep(0.3)
    theirs = TwistStamped()
    theirs.twist.linear.x = 0.123
    result = wait(ros, handle.get_result_async(), each=lambda: mux.publish(theirs)).result
    assert not result.success and result.message == 'stopped: someone else is driving'
    ros.destroy_publisher(mux)
