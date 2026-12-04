#!/usr/bin/env python3
"""
The virtual CUJ 4: the stands model checked in Ravensim, without the car (twin step 7).

    tools/ros.sh --local python3 tools/stands_check.py [--world campus] [--keep-log FILE]

Ravensim's car stands on its stands and plays the real one: its rear wheels and its lidar
feed the stands model (sim.launch.py stands_twin:=true), which drives a twin on the
world. This tool is the interlock too: a node named stands_beat, beating /safety/stands
at 10 Hz (stands_publisher:=stands_beat). Then, in order:

    1. the gate opens (target stands, everything STANDS)
    2. a goal 15 m ahead: the twin moves on the campus; the simulator's body stays put
    3. lidar_merge: far points from the campus; near points from the garage
    4. a person-sized post 3 m in front of the body (spawn_entity, set_entity_state):
       the near points jump and the car stops
    5. the heartbeat goes silent: the gate STOPs, and stays STOP when it comes back

Each step prints PASS or FAIL; the exit code is the number failed. It starts the sim
itself, in its own process group on this computer's ROS_DOMAIN_ID, and stops it at the
end. Never beside a real car: run it through tools/ros.sh --local.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time

from aav_description import vehicle
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from simulation_interfaces.srv import DeleteEntity, SetEntityState, SpawnEntity
from std_msgs.msg import Bool, String

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BEAT = 'stands_beat'
POST = os.path.join('ros', 'sim', 'aav_sim_models', 'models', 'post', 'model.sdf')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_of(msg):
    p = msg.pose.pose
    return p.position.x, p.position.y, yaw_of(p.orientation)


class Check(Node):
    """The interlock's node, and the eyes on what the stands model does."""

    def __init__(self):
        super().__init__(BEAT)
        self.beating = True
        self.beat = self.create_publisher(Bool, '/safety/stands', 10)
        self.create_timer(0.1, self.on_beat)
        self.gate = ''
        self.twin = self.body = self.health = None
        self.speed = 0.0
        self.near_max = 0
        self.create_subscription(String, '/safety/output_mux/state',
                                 lambda m: setattr(self, 'gate', m.data), 10)
        self.create_subscription(Odometry, '/vehicle/sim/truth',
                                 lambda m: setattr(self, 'twin', pose_of(m)), 10)
        self.create_subscription(Odometry, '/vehicle/sim/body/truth',
                                 lambda m: setattr(self, 'body', pose_of(m)), 10)
        self.create_subscription(Odometry, '/vehicle/odom',
                                 lambda m: setattr(self, 'speed', m.twist.twist.linear.x), 10)
        self.create_subscription(DiagnosticStatus, '/system/lidar_merge', self.on_health, 10)
        # The stop zone's word: action_type 1 is a stop (aav_stop_zone).
        self.stop_zone = 0
        self.create_subscription(CollisionMonitorState, '/safety/stop_zone/state',
                                 lambda m: setattr(self, 'stop_zone', m.action_type), 10)
        self.nav = ActionClient(self, NavigateToPose,
                                vehicle.navigator_action('navigate_to_pose'))
        self.spawn = self.create_client(SpawnEntity, '/vehicle/sim/spawn_entity')
        self.place = self.create_client(SetEntityState, '/vehicle/sim/set_entity_state')
        self.delete = self.create_client(DeleteEntity, '/vehicle/sim/delete_entity')

    def on_beat(self):
        if self.beating:
            self.beat.publish(Bool(data=True))

    def on_health(self, msg):
        self.health = {v.key: v.value for v in msg.values}
        self.health['level'] = int.from_bytes(msg.level, 'little') if isinstance(
            msg.level, bytes) else int(msg.level)
        self.near_max = max(self.near_max, int(self.health['near']))

    def spin_for(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if until is not None and until():
                return True
        return until is None

    def call(self, client, request, timeout=20.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        self.spin_for(timeout, future.done)
        return future.result() if future.done() else None


RESULTS = []


def result(name, good, detail):
    RESULTS.append(good)
    print(f'{"PASS" if good else "FAIL"}  {name}: {detail}', flush=True)


def ahead(pose, metres):
    x, y, yaw = pose
    return x + metres * math.cos(yaw), y + metres * math.sin(yaw), yaw


def run(me, args):
    # 1. The gate opens on the heartbeat.
    opened = me.spin_for(args.start_timeout,
                         lambda: me.gate.startswith('OPEN') or me.sim.poll() is not None)
    opened = opened and me.gate.startswith('OPEN')
    result('the gate opens on the heartbeat', opened, me.gate or 'no /safety/output_mux/state')
    if not opened:
        return
    me.spin_for(5.0, lambda: me.twin is not None and me.body is not None)
    if me.twin is None or me.body is None:
        result('the twin and the body', False, f'twin {me.twin}, body {me.body}')
        return
    twin0, body0 = me.twin, me.body

    # 2. A goal 15 m ahead of the twin, on the campus.
    gx, gy, gyaw = ahead(twin0, args.goal)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
    goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)
    accepted = None
    if me.nav.wait_for_server(timeout_sec=60.0):
        end = time.monotonic() + 60.0
        while time.monotonic() < end:
            sent = me.nav.send_goal_async(goal)
            me.spin_for(10.0, sent.done)
            if sent.done() and sent.result().accepted:
                accepted = sent.result()
                break
            me.spin_for(2.0)
    result('the navigator takes a goal 15 m ahead', accepted is not None,
           f'({gx:.1f}, {gy:.1f})')
    if accepted is None:
        return
    me.spin_for(args.drive, lambda: math.dist(me.twin[:2], twin0[:2]) > 6.0)
    moved = math.dist(me.twin[:2], twin0[:2])
    stayed = math.dist(me.body[:2], body0[:2])
    result('the stands model moves on the campus', moved > 3.0,
           f"the twin {moved:.1f} m, the simulator's body on its stands {stayed:.2f} m")
    result("the simulator's car stays on its stands", stayed < 0.2, f'{stayed:.2f} m')

    # 3. Near and far merge.
    h = me.health or {}
    far = int(h.get('far', 0))
    result('lidar_merge adds the campus beyond 4 m', far > 100 and h.get('level') == 0,
           f'far {far}, near {h.get("near")}, cut {h.get("cut")}, gap {h.get("gap_ms")} ms')

    # 4. A person 3 m in front of the car on its stands: seen for real, and the car stops.
    near_before = int(h.get('near', 0))
    px, py, _ = ahead(body0, args.person)
    spawn = SpawnEntity.Request(name='person', uri=os.path.join(ROOT, POST),
                                allow_renaming=False)
    spawn.initial_pose = PoseStamped()
    spawn.initial_pose.header.frame_id = 'map'
    spawn.initial_pose.pose.position.x, spawn.initial_pose.pose.position.y = px, py
    spawned = me.call(me.spawn, spawn)
    place = SetEntityState.Request(entity='person')
    place.state.header.frame_id = 'map'
    place.state.pose.position.x, place.state.pose.position.y = px, py
    placed = me.call(me.place, place)
    ok = (spawned is not None and spawned.result.result == 1
          and placed is not None and placed.result.result == 1)
    result(f'a person placed {args.person:.0f} m in front (spawn_entity, set_entity_state)',
           ok, f'spawn {spawned and spawned.result.error_message!r}, '
               f'place {placed and placed.result.error_message!r}')
    seen = me.spin_for(5.0, lambda: int((me.health or {}).get('near', 0)) > near_before + 20)
    result('the real lidar sees the person within 4 m', seen,
           f'near points {near_before} -> {(me.health or {}).get("near")}')
    stopped_at = None

    def stopped():
        nonlocal stopped_at
        if abs(me.speed) < 0.05:
            stopped_at = stopped_at or time.monotonic()
            return time.monotonic() - stopped_at > 1.0
        stopped_at = None
        return False

    halted = me.spin_for(10.0, stopped)
    result('the car stops for the person', halted and me.stop_zone == 1,
           f'wheels {me.speed:.2f} m/s; the stop zone '
           f'{"stops" if me.stop_zone == 1 else "is clear"}; '
           f'twin at {math.dist(me.twin[:2], twin0[:2]):.1f} m of {args.goal:.0f}')
    me.call(me.delete, DeleteEntity.Request(entity='person'))

    # 5. The heartbeat goes silent: STOP, latched.
    me.beating = False
    latched = me.spin_for(3.0, lambda: me.gate.startswith('STOP'))
    result('a silent heartbeat latches STOP', latched, me.gate)
    me.beating = True
    me.spin_for(2.0)
    result('the STOP stays when the heartbeat comes back', me.gate.startswith('STOP'), me.gate)
    if accepted is not None:
        accepted.cancel_goal_async()
        me.spin_for(1.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--world', default='campus')
    parser.add_argument('--goal', type=float, default=15.0, help='m ahead (15)')
    parser.add_argument('--person', type=float, default=3.0, help='m ahead (3)')
    parser.add_argument('--drive', type=float, default=40.0, help='s to drive (40)')
    parser.add_argument('--start-timeout', type=float, default=180.0)
    parser.add_argument('--log', default=os.path.join('log', 'stands_check.log'))
    parser.add_argument('--launch', nargs='*', default=[],
                        help='more name:=value for sim.launch.py')
    args = parser.parse_args()
    os.makedirs(os.path.dirname(args.log) or '.', exist_ok=True)
    command = ['ros2', 'launch', 'aav_bringup', 'sim.launch.py', 'setup:=car',
               f'world:={args.world}', 'stands_twin:=true', f'stands_publisher:={BEAT}',
               'esp32:=false', 'faults:=false', 'cameras:=false', 'perception:=false',
               *args.launch]
    print('stands_check: ' + ' '.join(command) + f'  (log: {args.log})', flush=True)
    with open(args.log, 'w') as log:
        sim = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    rclpy.init()
    try:
        me = Check()
        me.sim = sim
        run(me, args)
        me.destroy_node()
    finally:
        rclpy.try_shutdown()
        if sim.poll() is None:
            os.killpg(sim.pid, signal.SIGINT)
            try:
                sim.wait(30)
            except subprocess.TimeoutExpired:
                os.killpg(sim.pid, signal.SIGKILL)
                sim.wait()
    failed = RESULTS.count(False)
    print(f'stands_check: {len(RESULTS) - failed} passed, {failed} failed', flush=True)
    return failed


if __name__ == '__main__':
    sys.exit(main())
