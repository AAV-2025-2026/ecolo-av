"""
The voxel_map node itself: clouds and odometry in, the live map's cubes and status out.

It starts the built node on its own ROS domain, on this computer only, and plays a
made-up scene: the road, a person 6 m ahead and a wall 12 m ahead. The cubes must hold
both, in base_link with the cloud's stamp; once the person walks off, the rays to the
wall wear them away and only the wall stays. Needs the workspace built and sourced:
`colcon test` runs it.
"""

import os
import signal
import struct
import subprocess
import time

import numpy as np
import pytest

try:
    from ament_index_python.packages import get_package_prefix
    from diagnostic_msgs.msg import DiagnosticStatus
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_msgs.msg import TFMessage
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

LIDAR = (0.0, 0.0, 1.8)
BODY = (-0.5, 1.9, 0.8)
KEYS = ['ms', 'cubes', 'points', 'rays', 'blocks', 'blocks_dropped', 'voxels_level_1',
        'odometry', 'clouds_dropped', 'background_voxels', 'new_cubes', 'level_body',
        'lidar_roll', 'lidar_pitch', 'deskew', 'ms_in', 'ms_insert', 'ms_rays', 'ms_upkeep',
        'ms_band']


def scene(person):
    """Return the scene's points in the lidar's frame: road, wall, and the person or not."""
    xs, ys = np.meshgrid(np.arange(3.0, 14.0, 0.1), np.arange(-3.0, 3.0, 0.1))
    road = np.stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)], axis=1)
    wy, wz = np.meshgrid(np.arange(-3.0, 3.0, 0.05), np.arange(0.4, 1.6, 0.05))
    wall = np.stack([np.full(wy.size, 12.1), wy.ravel(), wz.ravel()], axis=1)
    parts = [road, wall]
    if person:
        py, pz = np.meshgrid(np.arange(-0.2, 0.2, 0.05), np.arange(0.4, 1.6, 0.05))
        parts.append(np.stack([np.full(py.size, 6.05), py.ravel(), pz.ravel()], axis=1))
    return (np.concatenate(parts) - np.asarray(LIDAR)).astype(np.float32)


def bake_wall(folder):
    """Write the wall as a baked place (base_link, RTVOX1, voxel-map-core file.rs)."""
    side, origin = 0.25, (-900.0, -900.0, 0.0)
    keys = {(int(np.floor((12.1 - origin[0]) / side)),
             int(np.floor((y - origin[1]) / side)),
             int(np.floor((z - origin[2]) / side)))
            for y in np.arange(-3.0, 3.0, 0.05) for z in np.arange(0.4, 1.6, 0.05)}
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, '0_0.bin'), 'wb') as f:
        f.write(b'RTVOX1\n\0' + struct.pack('<I', len(keys)))
        for x, y, z in sorted(keys):
            f.write(struct.pack('<B3iI3f6fIIff', 1, x, y, z, 1, *[0.0] * 9, 1, 0, z * side,
                                z * side))


def test_the_map_keeps_the_wall_and_lets_the_person_go(tmp_path):
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(180 + os.getpid() % 30)
    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain,
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    binary = os.path.join(get_package_prefix('aav_voxel_map'), 'lib', 'aav_voxel_map',
                          'voxel_map')
    # The wall baked beforehand (the Lab's BAKE): only the person is new.
    bake_wall(str(tmp_path / 'voxels'))
    node = subprocess.Popen(
        [binary, '--ros-args', '-p', f'lidar_xyz:={list(LIDAR)}',
         '-p', 'lidar_rpy:=[0.0, 0.0, 0.0]', '-p', f'body:={list(BODY)}',
         '-p', f'background:={tmp_path / "voxels"}', '-p', 'background_frame:=base_link'],
        env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    rclpy.init()
    try:
        me = rclpy.create_node('voxel_map_node_test')
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        got = {'cubes': [], 'ground': [], 'status': [], 'lod': [], 'new': []}
        me.create_subscription(PointCloud2, '/perception/voxel_map/cubes',
                               got['cubes'].append, newest)
        me.create_subscription(PointCloud2, '/perception/voxel_map/ground',
                               got['ground'].append, newest)
        me.create_subscription(PointCloud2, '/perception/voxel_map/lod',
                               got['lod'].append, newest)
        me.create_subscription(PointCloud2, '/perception/voxel_map/new',
                               got['new'].append, newest)
        me.create_subscription(DiagnosticStatus, '/perception/voxel_map/status',
                               got['status'].append, 10)
        out = me.create_publisher(PointCloud2, '/sensors/lidar/points', newest)
        odom = me.create_publisher(Odometry, '/localization/odom/local', 10)
        stamp = [100.0]

        def play(points, clouds):
            for _ in range(clouds):
                header = Header(frame_id='lidar_link')
                header.stamp.sec = int(stamp[0])
                header.stamp.nanosec = int(round((stamp[0] % 1) * 1e9)) % 1_000_000_000
                odom.publish(Odometry())
                out.publish(point_cloud2.create_cloud_xyz32(header, points))
                stamp[0] += 0.1
                for _ in range(4):
                    rclpy.spin_once(me, timeout_sec=0.05)

        end = time.monotonic() + 60.0
        while not all(got.values()) and time.monotonic() < end and node.poll() is None:
            play(scene(person=True), 1)
        assert all(got.values()), ('nothing back: ' + (
            node.stdout.read().decode() if node.poll() is not None
            else str({k: len(v) for k, v in got.items()})))
        play(scene(person=True), 10)

        def xs():
            cloud = got['cubes'][-1]
            assert cloud.header.frame_id == 'base_link'
            assert [f.name for f in cloud.fields] == ['x', 'y', 'z']
            xyz = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'))
            return np.asarray(xyz).reshape(-1, 3)[:, 0]

        both = xs()
        assert ((both > 5.9) & (both < 6.3)).any(), 'the person'
        assert ((both > 11.9) & (both < 12.3)).any(), 'the wall'
        status = got['status'][-1]
        assert [kv.key for kv in status.values] == KEYS
        values = {kv.key: kv.value for kv in status.values}
        # The map to look at: the person 6 m ahead in 0.25 m cubes, the wall in 0.5 m ones.
        lod = got['lod'][-1]
        assert [f.name for f in lod.fields] == ['x', 'y', 'z', 'size', 'level', 'ground']
        shown = np.asarray(point_cloud2.read_points_numpy(
            lod, field_names=('x', 'size'))).reshape(-1, 2)
        assert ((shown[:, 0] > 5.5) & (shown[:, 0] < 6.5) & (shown[:, 1] == 0.25)).any()
        assert ((shown[:, 0] > 11.5) & (shown[:, 0] < 12.5) & (shown[:, 1] == 0.5)).any()
        assert values['odometry'] == 'true' and int(values['rays']) > 0
        # Map subtraction: the baked wall is no news, the person is.
        assert int(values['background_voxels']) > 0
        new = np.asarray(point_cloud2.read_points_numpy(
            got['new'][-1], field_names=('x',))).ravel()
        assert ((new > 5.9) & (new < 6.3)).any(), 'the person is new'
        assert not (new > 11.5).any(), 'the wall was baked'

        play(scene(person=False), 25)
        gone = xs()
        assert not ((gone > 5.9) & (gone < 6.3)).any(), 'the person left: no cubes there'
        assert ((gone > 11.9) & (gone < 12.3)).any(), 'the wall stays'
        me.destroy_node()
    finally:
        rclpy.try_shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)
    assert node.returncode == 0, 'the node did not stop cleanly on Ctrl-C'


def test_the_lidar_rides_the_level_bodys_frames():
    """level_body:=true: the mount on base_link -> body -> body_lidar at each cloud's stamp."""
    ros_domain = os.environ.get('AAV_TEST_DOMAIN') or str(150 + os.getpid() % 20)
    env = dict(os.environ, ROS_DOMAIN_ID=ros_domain,
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    binary = os.path.join(get_package_prefix('aav_voxel_map'), 'lib', 'aav_voxel_map',
                          'voxel_map')
    node = subprocess.Popen(
        [binary, '--ros-args', '-p', f'lidar_xyz:={list(LIDAR)}',
         '-p', 'lidar_rpy:=[0.0, 0.0, 0.0]', '-p', f'body:={list(BODY)}',
         '-p', 'level_body:=true', '-p', 'deskew:=true'],
        env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    # The body 2 degrees nose down (REP-103: + pitch) about base_link's origin.
    pitch = np.radians(2.0)
    c, s_ = np.cos(pitch), np.sin(pitch)
    turn = np.array([[c, 0.0, s_], [0.0, 1.0, 0.0], [-s_, 0.0, c]])
    # What the tilted lidar sees: the scene in base_link, turned back by the body's pitch.
    seen = ((scene(person=False) + np.asarray(LIDAR)) @ turn - np.asarray(LIDAR)).astype(
        np.float32)
    rclpy.init()
    try:
        me = rclpy.create_node('voxel_map_level_test')
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        status = []
        me.create_subscription(DiagnosticStatus, '/perception/voxel_map/status',
                               status.append, 10)
        out = me.create_publisher(PointCloud2, '/sensors/lidar/points', newest)
        odom = me.create_publisher(Odometry, '/localization/odom/local', 10)
        tf = me.create_publisher(TFMessage, '/tf', 100)
        stamp = 100.0

        def frame(parent, child, header, q):
            t = TransformStamped(header=Header(stamp=header.stamp, frame_id=parent),
                                 child_frame_id=child)
            t.transform.rotation.y, t.transform.rotation.w = q
            return t

        def values():
            return {kv.key: kv.value for kv in status[-1].values} if status else {}

        end = time.monotonic() + 60.0
        while (values().get('level_body') != 'on' and time.monotonic() < end
               and node.poll() is None):
            header = Header(frame_id='lidar_link')
            header.stamp.sec = int(stamp)
            header.stamp.nanosec = int(round((stamp % 1) * 1e9)) % 1_000_000_000
            tf.publish(TFMessage(transforms=[
                frame('base_link', 'body', header, (np.sin(pitch / 2), np.cos(pitch / 2))),
                frame('body', 'body_lidar', header, (0.0, 1.0))]))
            odom.publish(Odometry())
            out.publish(point_cloud2.create_cloud_xyz32(header, seen))
            stamp += 0.1
            for _ in range(4):
                rclpy.spin_once(me, timeout_sec=0.05)
        got = values()
        assert got.get('level_body') == 'on', (
            node.stdout.read().decode() if node.poll() is not None else str(got))
        assert abs(float(got['lidar_pitch']) - pitch) < 1e-3
        assert abs(float(got['lidar_roll'])) < 1e-6
        assert got['deskew'] == 'no time field'
        me.destroy_node()
    finally:
        rclpy.try_shutdown()
        if node.poll() is None:
            os.killpg(node.pid, signal.SIGINT)
            try:
                node.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(node.pid, signal.SIGKILL)
    assert node.returncode == 0, 'the node did not stop cleanly on Ctrl-C'
