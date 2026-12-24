"""
The parts keeper in a running virtual car: a swap pauses the car and lets it go on.

The digital twin, step 3 (docs/designs/2026-12-03_digital-twin.md, section 5). Each test
starts sim.launch.py keeper:=true (the empty world, no cameras, no lidar, no navigation:
the keeper holds the gps slot) on a free ROS domain, on this computer only, and stops it
by its process group.

1. Swap gps from real to world through /system/swap_part: /system/parts says SWAPPING,
   then LIVE world (SIM). On a quick computer that swap leaves the GPS silent for less
   than the watchdog's max_age (2 s), so the car need not stop; to see the pause for
   certain, world -> off -> world: the sensor watchdog sees the GPS go silent (STALE, its
   lock on), then lets go by itself. Never a JUMP; the output gate never says STOP.
2. A GPS part whose announcement comes late (sim_gps announce_delay 30 s): FAILED after
   10 s ("no announcement"), and the output gate never says STOP (nothing latches).
3. The IMU slot goes LIVE and stays so past the keeper's 10 s: sim_imu announces itself.

Needs the workspace built and sourced: `colcon test` runs it.
"""

import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.msg import Parts, PartSlot, SensorSource
    from aav_interfaces.srv import SwapPart
    from aav_io_mux.domains import free_domain
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

# Ravensim headless and light: what a computer with no GPU (CI) runs.
LIGHT = ['world:=empty', 'cameras:=false', 'lidar:=false', 'radar:=false', 'nav:=false',
         'web:=false', 'keeper:=true']
START_WITHIN = 120.0    # s: the simulator and the gps part up on a busy computer


def start(*extra):
    """Start the virtual car on this test's domain (the ros fixture's), its own group."""
    return subprocess.Popen(['ros2', 'launch', 'aav_bringup', 'sim.launch.py', *LIGHT, *extra],
                            env=dict(os.environ), start_new_session=True)


def stop(launch):
    """
    Stop the launch's whole process group: SIGINT, then SIGKILL after 30 s.

    Always the group, even when the launch itself has ended: a launch that fails part way
    leaves the nodes it started behind, in its group.
    """
    def signal_group(number):
        try:
            os.killpg(launch.pid, number)
        except ProcessLookupError:
            pass

    signal_group(signal.SIGINT)
    try:
        launch.wait(30)
    except subprocess.TimeoutExpired:
        pass
    time.sleep(2.0)
    signal_group(signal.SIGKILL)
    launch.wait()


class Watch:
    """What the test hears: /system/parts, the watchdog, the output gate."""

    def __init__(self, launch):
        self.launch = launch
        self.node = rclpy.create_node('parts_keeper_test')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gps = None             # the newest gps PartSlot
        self.gps_states = []        # each (state, part) /system/parts said, in order
        self.imu = None             # the newest imu PartSlot
        self.watchdog = ''
        self.watchdog_lines = []
        self.lock = None
        self.gates = set()
        self.node.create_subscription(Parts, '/system/parts', self.on_parts, latched)
        self.node.create_subscription(String, '/safety/sensor_watchdog/state',
                                      self.on_watchdog, 10)
        self.node.create_subscription(Bool, '/safety/sensor_watchdog/lock',
                                      lambda m: setattr(self, 'lock', m.data), 10)
        self.node.create_subscription(String, '/safety/output_mux/state',
                                      lambda m: self.gates.add(m.data.split(' ')[0]), 10)
        self.swap = self.node.create_client(SwapPart, '/system/swap_part')

    def on_parts(self, msg):
        for slot in msg.slots:
            if slot.slot == 'imu':
                self.imu = slot
            if slot.slot == 'gps':
                self.gps = slot
                step = (slot.state, slot.part)
                if not self.gps_states or self.gps_states[-1] != step:
                    self.gps_states.append(step)

    def on_watchdog(self, msg):
        self.watchdog = msg.data
        self.watchdog_lines.append(msg.data)

    def wait_for(self, test, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if test():
                return
            if self.launch.poll() is not None:
                raise AssertionError(f'{what}: the launch ended ({self.launch.returncode})')
        raise AssertionError(f'{what}: gps {self.gps_states}, watchdog {self.watchdog!r}, '
                             f'gate {sorted(self.gates)}')

    def gps_is(self, state, part):
        return self.gps is not None and (self.gps.state, self.gps.part) == (state, part)

    def ask(self, slot, part):
        assert self.swap.wait_for_service(timeout_sec=10)
        future = self.swap.call_async(SwapPart.Request(slot=slot, part=part, who='test'))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        return future.result()


@pytest.fixture
def ros():
    """Give this test a free ROS domain, on this computer only, and rclpy on it."""
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('AAV_TEST_DOMAIN') or str(free_domain())
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    yield
    rclpy.shutdown()


def gps_fine(line):
    """Whether the watchdog's line says nothing about the GPS."""
    return 'gps ' not in line


def settle(watch, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(watch.node, timeout_sec=0.05)


def test_swap_gps_from_real_to_world_pauses_then_goes_on(ros):
    launch = start()
    try:
        watch = Watch(launch)
        watch.wait_for(lambda: watch.gps_is(PartSlot.LIVE, 'real'), START_WITHIN,
                       'gps real LIVE at the start')
        watch.wait_for(lambda: watch.watchdog and gps_fine(watch.watchdog)
                       and watch.lock is not None, 30, 'the watchdog content with the GPS')
        settle(watch, 2.0)
        lock_before = watch.lock
        # Refused: not an allowed part; the part already live.
        assert not watch.ask('gps', 'moon').accepted
        assert not watch.ask('gps', 'real').accepted

        # real -> world: SWAPPING, then LIVE world (SIM). On a quick computer the GPS is
        # silent for less than the watchdog's max_age (2 s), so it may not hold at all.
        reply = watch.ask('gps', 'world')
        assert reply.accepted, reply.why
        watch.wait_for(lambda: watch.gps_is(PartSlot.LIVE, 'world'), 30, 'gps world LIVE')
        assert (PartSlot.SWAPPING, 'world') in watch.gps_states
        assert watch.gps.source_kind == SensorSource.SIM
        assert watch.gps.swapped_by == 'test'
        watch.wait_for(lambda: gps_fine(watch.watchdog), 15, 'the GPS fine after the swap')

        # The pause, for certain: world -> off leaves the GPS silent: the watchdog holds
        # the car (STALE, its lock on); off -> world, and it lets go by itself.
        assert watch.ask('gps', 'off').accepted
        watch.wait_for(lambda: 'gps STALE' in watch.watchdog and watch.lock is True, 15,
                       'the watchdog holds the car while the GPS is silent')
        assert watch.ask('gps', 'world').accepted
        watch.wait_for(lambda: watch.gps_is(PartSlot.LIVE, 'world'), 30, 'world again')
        watch.wait_for(lambda: gps_fine(watch.watchdog) and watch.lock is lock_before, 15,
                       'the watchdog lets go by itself')
        # A little longer: no JUMP (real and world read the same truth), nothing latched.
        settle(watch, 3.0)
        assert not any('gps JUMP' in line for line in watch.watchdog_lines)
        assert gps_fine(watch.watchdog), watch.watchdog
        assert 'STOP' not in watch.gates, watch.gates
        watch.node.destroy_node()
    finally:
        stop(launch)


def test_a_late_announcement_fails_the_slot_and_latches_nothing(ros):
    launch = start('gps_announce_delay:=30.0')
    try:
        watch = Watch(launch)
        watch.wait_for(lambda: watch.gps is not None, START_WITHIN, '/system/parts')
        watch.wait_for(lambda: watch.gps_is(PartSlot.FAILED, 'real'), 30, 'gps FAILED')
        assert 'no announcement on /system/source' in watch.gps.why, watch.gps.why
        # The gate holds or waits while the GPS is gone, but nothing latches a STOP.
        settle(watch, 8.0)
        assert 'STOP' not in watch.gates, watch.gates
        assert watch.gps_is(PartSlot.FAILED, 'real'), 'a FAILED slot stays empty'
        watch.node.destroy_node()
    finally:
        stop(launch)


def test_the_imu_slot_stays_live_past_the_announcement_deadline(ros):
    launch = start()
    try:
        watch = Watch(launch)
        watch.wait_for(lambda: watch.imu is not None
                       and watch.imu.state in (PartSlot.LIVE, PartSlot.FAILED),
                       START_WITHIN, 'the imu slot LIVE or FAILED')
        assert watch.imu.state == PartSlot.LIVE, watch.imu.why
        assert watch.imu.source_kind == SensorSource.SIM
        settle(watch, 12.0)
        assert watch.imu.state == PartSlot.LIVE, watch.imu.why
        watch.node.destroy_node()
    finally:
        stop(launch)
