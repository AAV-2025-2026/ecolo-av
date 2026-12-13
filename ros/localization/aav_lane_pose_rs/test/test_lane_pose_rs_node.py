"""
The Rust lane_pose process itself: a lane map, TF and the lane finder's lines in, a pose out.

It starts the built binary on its own ROS domain, on this computer only, with a straight
one-lane road east along y = 0. The filter has the car at (30, 0.5), facing east; the
lines say it is 0.3 m left of the lane's centre: the pose is (30, 0.3), sure across the
lane (y) and unsure along it (x). With no line: nothing. Then a clean exit on Ctrl-C.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import os
import signal
import subprocess
import time

import pytest

try:
    from aav_lane_geometry.msg import LaneGeometry
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    import rclpy
    from tf2_msgs.msg import TFMessage
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

LANES = """roads:
- name: east
  width: 4.5
  lanes: 1
  points: [[-50.0, 0.0], [150.0, 0.0]]
"""


def transform(stamp, parent, child, x=0.0, y=0.0):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x = x
    t.transform.translation.y = y
    t.transform.rotation.w = 1.0
    return t


def test_a_pose_across_the_lane_and_none_without_lines(tmp_path):
    lanes = tmp_path / 'lanes.yaml'
    lanes.write_text(LANES)
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(152 + os.getpid() % 9)
    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain,
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    exe = os.path.join(get_package_prefix('aav_lane_pose_rs'), 'lib', 'aav_lane_pose_rs',
                       'lane_pose')
    node = subprocess.Popen([exe, '--ros-args', '-p', f'lane_map:={lanes}'], env=env,
                            start_new_session=True)
    rclpy.init()
    try:
        ros = rclpy.create_node('lane_pose_rs_test')
        seen = []
        ros.create_subscription(PoseWithCovarianceStamped, '/localization/lane/pose',
                                seen.append, 10)
        tf = ros.create_publisher(TFMessage, '/tf', 100)
        lines = ros.create_publisher(LaneGeometry, '/perception/lane/geometry', 10)
        detected = {'on': True}

        def send():
            now = ros.get_clock().now().to_msg()
            tf.publish(TFMessage(transforms=[transform(now, 'map', 'odom'),
                                             transform(now, 'odom', 'base_link', 30.0, 0.5)]))
            g = LaneGeometry()
            g.header.stamp = now
            g.header.frame_id = 'base_link'
            g.lane_width_m = 3.5
            g.left_poly_c, g.right_poly_c = 1.75 - 0.3, -1.75 - 0.3
            g.left_confidence = g.right_confidence = 0.9
            g.left_lane_detected = g.right_lane_detected = detected['on']
            lines.publish(g)

        ros.create_timer(0.1, send)
        end = time.monotonic() + 20
        while not seen and time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        assert seen, 'no lane pose'
        pose = seen[-1]
        assert pose.header.frame_id == 'map'
        assert abs(pose.pose.pose.position.x - 30.0) < 1e-6
        assert abs(pose.pose.pose.position.y - 0.3) < 1e-6
        cov = pose.pose.covariance
        assert abs(cov[7] - 0.15 ** 2) < 1e-9 and abs(cov[0] - 50.0 ** 2) < 1e-6
        detected['on'] = False
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        seen.clear()
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(ros, timeout_sec=0.1)
        assert not seen, 'a lane pose with no line'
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
    assert node.returncode in (0, -signal.SIGINT), node.returncode
