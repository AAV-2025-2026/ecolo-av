"""
A ROS domain nobody else on this computer is using, for a test or a check.

The guard test (test_real_backend_guard.py), sim_check.py and bench_check.py each run a
whole graph on a private domain, picked from 150-230. Picked at random, two runs can land
on one domain and see each other: on 24 Oct a guard test's REAL spine_bridge latched a
Gazebo check's output mux (domain 193). free_domain looks first: a domain counts as free
when a probe node there sees no other node and no topic but ROS's own for `look` s.

Discovery stays on this computer (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST), as in the
runs that use it. Two runs probing the same empty domain at the same moment can still
both pick it; the random order makes that rare.

car_on does the same for a car (docs/designs/2026-12-03_digital-twin.md, section 3): what is
on the domain, and the name the car there announces on /system/car (aav_parts'
car_announcer). car.launch.py and sim.launch.py, given car_file:=, refuse a domain that
already has one.
"""

import os
import random
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# ROS's own topics: every domain with a node has them.
QUIET_TOPICS = {'/rosout', '/parameter_events'}


def _others(probe) -> list:
    """
    Return the nodes the probe sees, less itself and this process's own launch node.

    ros2 launch starts a node of its own, launch_ros_<pid>, on the same domain before the
    launch file's check runs (seen 3 Dec: every car_file:= start was refused, "domain 61
    already has car 'a stack with no car file'").
    """
    own = {'domain_probe', f'launch_ros_{os.getpid()}'}
    return [n for n, _ in probe.get_node_names_and_namespaces() if n not in own]


def in_use(domain: int, look: float = 1.5) -> list:
    """Return what a probe node on `domain` sees in `look` s: other nodes and topics."""
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    try:
        probe = rclpy.create_node('domain_probe', context=context)
        time.sleep(look)
        found = _others(probe)
        found += sorted({t for t, _ in probe.get_topic_names_and_types()} - QUIET_TOPICS)
        probe.destroy_node()
        return found
    finally:
        rclpy.shutdown(context=context)


# A domain in use whose nodes don't announce a car (a stack started without car_file:=).
UNNAMED = 'a stack with no car file'


def car_on(domain: int, look: float = 1.5):
    """
    Return who holds `domain`: the car's name, UNNAMED, or None when nobody is there.

    A probe node listens `look` s: for /system/car (latched, so an announcement made before
    it arrived still reaches it) and for any other node or topic (in_use).
    """
    from aav_interfaces.msg import CarInfo
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    try:
        probe = rclpy.create_node('domain_probe', context=context)
        names = []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        probe.create_subscription(CarInfo, '/system/car', lambda m: names.append(m.name),
                                  latched)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(probe)
        end = time.monotonic() + look
        while time.monotonic() < end and not names:
            executor.spin_once(timeout_sec=0.1)
        found = _others(probe)
        # Less the probe's own subscription: with it, an empty domain looked held (3 Dec).
        topics = {t for t, _ in probe.get_topic_names_and_types()} - QUIET_TOPICS
        found += sorted(topics - {'/system/car'})
        executor.shutdown()
        probe.destroy_node()
    finally:
        rclpy.shutdown(context=context)
    if names:
        return names[0]
    return UNNAMED if found else None


def free_domain(low: int = 150, high: int = 230, look: float = 1.5) -> int:
    """Return a domain from low to high that nobody on this computer uses now."""
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    for domain in random.sample(range(low, high + 1), high - low + 1):
        if not in_use(domain, look):
            return domain
    raise RuntimeError(f'every ROS domain from {low} to {high} is in use on this computer')
