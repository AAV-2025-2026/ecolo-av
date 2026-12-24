r"""
A recorded drive's lidar clouds into one file, for voxel-map-core's replay example.

Reads a bag (MCAP) with /sensors/lidar/points and /localization/odom/local, and, where
there, /vehicle/sim/truth (Ravensim's). Writes, little-endian: b'AAVCLD1\n'; the lidar's
mount (x y z, r p y), the body box (x from, x to, half width) and the band (min and max
height, range), 12 f64; then each cloud: its stamp, the car in odom at the stamp
(x y yaw, between the two odometry poses round it, as voxel_map does), the truth then
(x y yaw, NaN without it), 7 f64; its point count, u32; x y z f32 each, in the lidar's
frame.

    pixi run tools/ros.sh python3 ros/perception/aav_voxel_map/tools/clouds_from_bag.py \
        BAG OUT.bin
"""

import bisect
import importlib.util
import math
import struct
import sys

from aav_description import vehicle
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

MAGIC = b'AAVCLD1\n'


def car_numbers():
    """Return the node's parameters, as navigation.launch.py gives them."""
    path = get_package_share_directory('aav_navigation') + '/launch/navigation.launch.py'
    spec = importlib.util.spec_from_file_location('navigation_launch', path)
    nav = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(nav)
    cfg = vehicle.load()
    car = nav.voxels_car(cfg)
    low, high = vehicle.obstacle_heights(cfg['vehicle'])
    return [*car['lidar_xyz'], *car['lidar_rpy'], *car['body'], low, high, 30.0]


def stamp_of(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def pose_of(msg):
    p = msg.pose.pose
    q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return (p.position.x, p.position.y, yaw)


def at(track, t):
    """Return the pose at t: between the two round it, or the nearest end; NaN with none."""
    if not track:
        return (math.nan,) * 3
    times = [s for s, _ in track]
    i = bisect.bisect_left(times, t)
    if i == 0:
        return track[0][1]
    if i == len(track):
        return track[-1][1]
    (t0, a), (t1, b) = track[i - 1], track[i]
    k = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
    turn = (b[2] - a[2] + math.pi) % math.tau - math.pi
    return (a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]), a[2] + k * turn)


def main(bag, out):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    odom, truth, clouds = [], [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/localization/odom/local':
            m = deserialize_message(data, Odometry)
            odom.append((stamp_of(m.header), pose_of(m)))
        elif topic == '/vehicle/sim/truth':
            m = deserialize_message(data, Odometry)
            truth.append((stamp_of(m.header), pose_of(m)))
        elif topic == '/sensors/lidar/points':
            clouds.append(data)
    odom.sort(key=lambda s: s[0])
    truth.sort(key=lambda s: s[0])
    with open(out, 'wb') as f:
        f.write(MAGIC)
        f.write(struct.pack('<12d', *car_numbers()))
        for data in clouds:
            m = deserialize_message(data, PointCloud2)
            t = stamp_of(m.header)
            xyz = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'),
                                                 skip_nans=True).astype('<f4')
            f.write(struct.pack('<7dI', t, *at(odom, t), *at(truth, t), len(xyz)))
            f.write(np.ascontiguousarray(xyz).tobytes())
    print(f'{len(clouds)} clouds, {len(odom)} odometry, {len(truth)} truth -> {out}')


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:3]))
