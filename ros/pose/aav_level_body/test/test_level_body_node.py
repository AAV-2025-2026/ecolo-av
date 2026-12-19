"""
The Rust level_body process itself: an IMU and odometry in, the frames and the status out.

It starts the built binary on its own ROS domain, on this computer only. Standing level, it
publishes base_link -> body and body -> body_lidar on /tf near level, and a status named
level_body; when the IMU goes quiet, the frames keep coming (eased to level) and the status
says STALE. Then a clean exit on Ctrl-C.
Needs the workspace built and sourced: `colcon test` runs it.
"""

import os
import signal
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix
    from diagnostic_msgs.msg import DiagnosticStatus
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')


def test_frames_and_status_then_stale():
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(170 + os.getpid() % 10)
    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain,
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    exe = os.path.join(get_package_prefix('aav_level_body'), 'lib', 'aav_level_body',
                       'level_body')
    node = subprocess.Popen([exe], env=env, start_new_session=True)
    rclpy.init()
    try:
        ros = rclpy.create_node('level_body_test')
        frames, statuses = [], []
        ros.create_subscription(TFMessage, '/tf', frames.append, 100)
        ros.create_subscription(DiagnosticStatus, '/localization/level_body/status',
                                statuses.append, 10)
        imu = ros.create_publisher(Imu, '/sensors/imu/data', qos_profile_sensor_data)
        odom = ros.create_publisher(Odometry, '/localization/odom/local', 10)
        state = {'on': True, 'k': 0}

        def send():
            if not state['on']:
                return
            now = ros.get_clock().now().to_msg()
            o = Odometry()
            o.header.stamp = now
            o.pose.pose.orientation.w = 1.0
            odom.publish(o)
            m = Imu()
            m.header.stamp = now
            m.header.frame_id = 'imu_link'
            state['k'] += 1
            # A hair of noise: a real IMU never repeats for long. vehicle.yaml's mount
            # tilts the IMU 1.9 degrees; level as it is read.
            m.angular_velocity.x = 1e-6 * (state['k'] % 2)
            m.linear_acceleration.z = 9.80665
            imu.publish(m)

        ros.create_timer(0.02, send)

        def spin(seconds, until=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not (until and until()):
                rclpy.spin_once(ros, timeout_sec=0.05)

        def named(child):
            return [t for msg in frames for t in msg.transforms if t.child_frame_id == child]

        spin(20, lambda: named('body') and named('body_lidar') and statuses)
        assert named('body'), 'no base_link -> body'
        body = named('body')[-1]
        assert body.header.frame_id == 'base_link'
        assert named('body_lidar')[-1].header.frame_id == 'body'
        q = body.transform.rotation
        assert abs(q.w) > 0.999, 'standing level, the body is level'
        assert statuses[-1].name == 'level_body'
        keys = {kv.key for kv in statuses[-1].values}
        assert {'state', 'roll', 'pitch', 'pred_pitch', 'yaw'} <= keys
        # The IMU goes quiet: the frames keep coming, the status says STALE.
        state['on'] = False
        spin(1.0)
        frames.clear()
        statuses.clear()
        spin(2.0)
        assert named('body'), 'no frames while the IMU is quiet'
        values = {kv.key: kv.value for kv in statuses[-1].values}
        assert values['state'] == 'STALE'
        assert statuses[-1].level == DiagnosticStatus.WARN
        ros.destroy_node()
    finally:
        rclpy.shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
        try:
            assert node.wait(timeout=10) == 0
        except subprocess.TimeoutExpired:
            os.killpg(node.pid, signal.SIGKILL)
            raise
