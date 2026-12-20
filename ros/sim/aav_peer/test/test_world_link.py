"""
Two world links on one computer find each other on a world domain, with nothing between.

Car a and car b each run world_link on a private domain of their own; the world domain is a
third, LOCALHOST. Each car's pose goes in on its own domain; each sees the other's body on
/world/virtual/bodies, at the other's place. Car b stops: its body is gone from car a's
list within 2.5 s. No aav_world runs. Needs the workspace built and sourced: `colcon test`.
"""

import contextlib
import math
import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.msg import Bodies
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

# Car b's body centre is this far ahead of its rear axle (vehicle.yaml: 2.121 / 2 - 0.40).
AHEAD = 2.121 / 2.0 - 0.40


@pytest.fixture(scope='module')
def domains():
    """
    Car a's domain, car b's and the world's: none of them another run's.

    Inside `pixi run test` the run holds only AAV_TEST_DOMAIN, so the other two are taken
    from domain_coordinator, as the run's own was, and held until these tests end. Until
    20 Dec they were AAV_TEST_DOMAIN + 1 and + 2: another package's (19 Dec: aav_io_mux's
    guard test, on + 1, found car_stand_in and world_link there and failed, "another run
    shares this ROS domain").
    """
    base = os.environ.get('AAV_TEST_DOMAIN')
    if base is None:
        base = 150 + os.getpid() % 25
        yield base, base + 1, base + 2
        return
    import domain_coordinator
    with contextlib.ExitStack() as held:
        more = [held.enter_context(domain_coordinator.domain_id()) for _ in range(2)]
        yield (int(base), *more)


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def link(name, private, world, whole_map=False):
    env = dict(os.environ, ROS_DOMAIN_ID=str(private), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env.pop('ROS_STATIC_PEERS', None)
    return subprocess.Popen(
        ['ros2', 'run', 'aav_peer', 'world_link', '--ros-args',
         '-p', f'peer:=test/{name}', '-p', 'car_kind:=virtual', '-p', 'sim_time:=false',
         '-p', 'pose_topic:=/test/pose', '-p', f'world_domain:={world}',
         '-p', 'world_range:=LOCALHOST', '-p', 'map_id:=lot@00000000',
         '-p', 'datum_lat:=45.38', '-p', 'datum_lon:=-75.69',
         '-p', f'whole_map:={str(whole_map).lower()}'],
        env=env, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


class Car:
    """One car's private domain: its pose in, the others' bodies out."""

    def __init__(self, domain, x, y):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('car_stand_in', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.pose = self.node.create_publisher(Odometry, '/test/pose', 10)
        self.heard = []
        self.node.create_subscription(Bodies, '/world/virtual/bodies', self.heard.append, 10)
        self.x, self.y = x, y

    def tick(self):
        m = Odometry()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = self.x, self.y
        m.pose.pose.orientation.w = 1.0
        self.pose.publish(m)
        self.executor.spin_once(timeout_sec=0.0)

    def newest_ids(self):
        return [b.id for b in self.heard[-1].bodies] if self.heard else None

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


def run_for(cars, seconds, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for car in cars:
            car.tick()
        if until and until():
            return True
        time.sleep(0.05)
    return False


def test_two_links_see_each_other_and_a_stopped_one_goes(domains):
    da, db, world = domains
    links = {'a': link('a', da, world), 'b': link('b', db, world)}
    a = Car(da, 0.0, 0.0)
    b = Car(db, 10.0, 5.0)
    try:
        both = run_for([a, b], 20.0, lambda: a.newest_ids() == ['test/b/car']
                       and b.newest_ids() == ['test/a/car'])
        assert both, f'a heard {a.newest_ids()}, b heard {b.newest_ids()}'
        seen = a.heard[-1].bodies[0]
        assert math.isclose(seen.pose.position.x, 10.0 + AHEAD, abs_tol=0.05)
        assert math.isclose(seen.pose.position.y, 5.0, abs_tol=0.05)
        stop(links['b'])
        start = time.monotonic()
        gone = run_for([a], 6.0, lambda: a.newest_ids() == [])
        assert gone, f'b stopped, a still hears {a.newest_ids()}'
        # leaving drops it at once; at the latest the 2 s silence does.
        assert time.monotonic() - start < 2.5
    finally:
        for p in links.values():
            stop(p)
        a.close()
        b.close()


def test_a_virtual_cars_ravensim_takes_the_far_cars_too(domains):
    """
    whole_map (sim_bodies on): a car 200 m off is passed on; without it, only 150 m.

    15 Dec: on the campus two virtual cars start 160 m apart, so neither placed the other
    and each waited on "0 of 1 other cars placed" for good.
    """
    da, db, world = domains
    links = {'a': link('a', da, world, whole_map=True), 'b': link('b', db, world)}
    a = Car(da, 0.0, 0.0)
    b = Car(db, 200.0, 0.0)
    try:
        heard = run_for([a, b], 20.0, lambda: a.newest_ids() == ['test/b/car']
                        and b.newest_ids() == [])
        assert heard, f'a heard {a.newest_ids()}, b heard {b.newest_ids()}'
    finally:
        for p in links.values():
            stop(p)
        a.close()
        b.close()
