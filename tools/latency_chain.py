#!/usr/bin/env python3
"""
Time the latency chain: how long each part of the stack takes to show a new post.

0.7, P2: a post appears in front of the moving car; how long until each part of the
stack shows it, and where the delay builds up.

    pixi run latency                  # once; the table
    pixi run latency --runs 3         # three times, each its own car
    pixi run latency --ahead 6        # the post 6 m ahead of the car (8)

    t0 ─▶ lidar ─▶ cubes ─▶ costmap ─▶ plan ─▶ steering ─▶ the car turns

It starts one virtual car at the s-course's start on lot P5 (`course_run.car_on`: this
computer only, a free domain of 61-80, its own process group), sends it to the course's
first gate, 23 m straight on. Once it rolls steadily (1 m/s, its steering under 0.04 rad
for 0.5 s: it swings right as it pulls away) it places a 0.5 m post on the plan, `--ahead`
m along it from the car (SpawnEntity). t0 is the sim time the simulator said "placed".
From then it watches, in sim time as each message arrives:

| Stage | Shows the post when |
|---|---|
| lidar | a cloud has 5 points within 0.6 m of it, 0.3 m up (in `lidar_link`, by tf) |
| cubes | the voxel map's cubes (`base_link`, at their stamp's true pose) have 5 there |
| costmap | the local costmap (odom, by the map -> odom tf) has a lethal cell within 0.6 m |
| plan | a new `/plan` keeps 0.8 m from it all along |
| steering | ego's steering is past 0.08 rad |
| car | the true car has turned 3° from its heading at t0 |

The local costmap is a 20 m window round the car: a post further than 10 m ahead
enters it only once the car is that near, so its time would hold that wait; hence 8 m. The plan
reads the global costmap, so it can come before the local one.

The numbers: `latency.py` (no ROS, tested). Sim time, so a slow computer's sim (under
real time) does not count against the stack. One at a time, on a quiet computer.

Into `--out` (~/aav-tests/latency/<time>/): `latency.md` (each run's table, then the
medians), `run-<n>/` (the car's log). Ends 0 (a stage that never showed is "never"); 2: no
run could be made.

Subscribes  /sensors/lidar/points, /perception/voxel_map/cubes (PointCloud2),
            /drivers/nav/costmap/local (OccupancyGrid), /plan (Path),
            /ego/actuator_cmd (AckermannDriveStamped), /vehicle/sim/truth (Odometry), /tf
Calls       /vehicle/sim/spawn_entity (SpawnEntity), /navigate_to_pose (our navigator)
"""

import argparse
import bisect
import math
from pathlib import Path
import statistics
import sys
import time

import course_run
import courses
import latency
from profile_run import commit
import results
import results_import

OUT = Path.home() / 'aav-tests' / 'latency'
POST = course_run.PERSON          # 0.5 x 0.5 x 1.8 m
ROLLING = 1.0                     # m/s: the post is placed once the car goes this fast
STEADY = 0.5                      # s of sim time steering under STEER / 2 first
WATCH = 30.0                      # s of sim time to watch after t0
WAIT = 90.0                       # s of wall time for the car to roll


def say(what):
    """Print one line, with the time."""
    print(f'latency ({time.strftime("%H:%M:%S")}): {what}', flush=True)


def watch(course, ahead):
    """
    On this process's domain: drive, place the post, time the stages.

    Return (latency.Chain or None, why not).
    """
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
    import rclpy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from simulation_interfaces.srv import SpawnEntity
    import tf2_ros
    import virtual_goal

    rclpy.init()
    node = virtual_goal.GoalSender(0)
    tf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf, node)
    truth = []           # (s, x, y, yaw, speed) in map, sim time
    state = {'chain': None, 'post': None, 'line': None, 'plan': [], 'turned': None}

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def pose_at(t):
        """Return the true pose nearest sim time `t`."""
        if not truth:
            return None
        i = bisect.bisect_left(truth, (t,))
        near = min((j for j in (i - 1, i) if 0 <= j < len(truth)),
                   key=lambda j: abs(truth[j][0] - t))
        return truth[near][1:4]

    def chain():
        return state['chain']

    def on_truth(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v = msg.twist.twist.linear
        t = virtual_goal.seconds(msg.header.stamp)
        truth.append((t, p.x, p.y, 2.0 * math.atan2(q.z, q.w), math.hypot(v.x, v.y)))
        c, line = chain(), state['line']
        if c and line and latency.turned(truth[-1][3], line[2]):
            c.saw('car', now())

    def cloud_xyz(msg):
        return point_cloud2.read_points_list(msg, field_names=('x', 'y', 'z'), skip_nans=True)

    def post_in(frame_pose, extra=(0.0, 0.0)):
        """Return the post in the frame at `frame_pose` (map), less a mount's (x, y)."""
        x, y = latency.to_frame(*state['post'], frame_pose)
        return x - extra[0], y - extra[1]

    def on_lidar(msg):
        c = chain()
        if not c or 'lidar' in c.first:
            return
        pose = pose_at(virtual_goal.seconds(msg.header.stamp))
        try:
            mount = tf.lookup_transform('base_link', msg.header.frame_id, Time())
        except tf2_ros.TransformException:
            return
        m = mount.transform.translation
        points = [(x, y, z + m.z) for x, y, z in cloud_xyz(msg)]
        if pose and latency.on_post(points, post_in(pose, (m.x, m.y))):
            c.saw('lidar', now())

    def on_cubes(msg):
        c = chain()
        if not c or 'cubes' in c.first:
            return
        pose = pose_at(virtual_goal.seconds(msg.header.stamp))
        if pose and latency.on_post(cloud_xyz(msg), post_in(pose)):
            c.saw('cubes', now())

    def on_costmap(msg):
        c = chain()
        if not c or 'costmap' in c.first:
            return
        try:
            odom = tf.lookup_transform(msg.header.frame_id, 'map', Time())
        except tf2_ros.TransformException:
            return
        tr, q = odom.transform.translation, odom.transform.rotation
        yaw = 2.0 * math.atan2(q.z, q.w)
        px, py = state['post']
        post = (tr.x + math.cos(yaw) * px - math.sin(yaw) * py,
                tr.y + math.sin(yaw) * px + math.cos(yaw) * py)
        o = msg.info.origin.position
        if latency.grid_marks(msg.data, msg.info.width, msg.info.resolution, (o.x, o.y), post):
            c.saw('costmap', now())

    def on_plan(msg):
        c = chain()
        path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if msg.header.frame_id not in ('map', ''):
            return
        if not c:
            state['plan'] = path
            return
        if 'plan' in c.first:
            return
        if latency.goes_round(path, state['post']):
            c.saw('plan', now())

    def on_steer(msg):
        c = chain()
        if abs(msg.drive.steering_angle) >= latency.STEER / 2 or state['turned'] is None:
            state['turned'] = now()
        if c and abs(msg.drive.steering_angle) >= latency.STEER:
            c.saw('steering', now())

    node.create_subscription(Odometry, '/vehicle/sim/truth', on_truth, 50)
    node.create_subscription(PointCloud2, '/sensors/lidar/points', on_lidar, 2)
    node.create_subscription(PointCloud2, '/perception/voxel_map/cubes', on_cubes, 2)
    node.create_subscription(OccupancyGrid, '/drivers/nav/costmap/local', on_costmap, 2)
    node.create_subscription(PathMsg, '/plan', on_plan, 5)
    node.create_subscription(AckermannDriveStamped, '/ego/actuator_cmd', on_steer, 20)
    spawn = node.create_client(SpawnEntity, '/vehicle/sim/spawn_entity')
    try:
        if not node.spin_until(spawn.service_is_ready, course_run.START_TIME):
            return None, 'the simulator never offered spawn_entity'
        if virtual_goal.wait_ready(node) is not True:
            return None, 'the car never got ready'
        gate = course.gates[0].pose
        sent = node.nav.send_goal_async(virtual_goal.goal_of(gate.x, gate.y, gate.yaw))
        if not node.spin_until(sent.done, 30.0) or not sent.result().accepted:
            return None, 'the navigator refused the goal'

        def steady():
            return (truth and truth[-1][4] >= ROLLING and state['turned'] is not None
                    and now() - state['turned'] >= STEADY)

        if not node.spin_until(steady, WAIT):
            return None, f'the car never rolled steadily at {ROLLING} m/s'
        _, x, y, yaw, _ = truth[-1]
        state['line'] = (x, y, yaw)
        # On the plan, where the car is going; its own heading if there is none yet.
        on_plan = latency.along(state['plan'], (x, y), ahead)
        state['post'] = on_plan[:2] if on_plan else (x + ahead * math.cos(yaw),
                                                     y + ahead * math.sin(yaw))
        request = SpawnEntity.Request(name='latency_post', uri=str(POST))
        request.initial_pose.header.frame_id = 'map'
        request.initial_pose.pose.position.x, request.initial_pose.pose.position.y = \
            state['post']
        request.initial_pose.pose.orientation.w = 1.0
        if not course_run.place(node, spawn, request):
            return None, 'the simulator did not place the post'
        state['chain'] = latency.Chain(t0=now())
        say(f'the post placed {ahead:.0f} m ahead at ({state["post"][0]:.1f}, '
            f'{state["post"][1]:.1f}), sim time {state["chain"].t0:.1f}')
        end = now() + WATCH
        node.spin_until(lambda: state['chain'].done() or now() > end, WATCH * 20)
        return state['chain'], ''
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def medians(chains):
    """Return the median s after t0 of each stage over the runs that saw it."""
    lines = ['| Stage | Median s after t0 | Runs that saw it |', '|---|---:|---:|']
    for name, _ in latency.STAGES:
        seen = [c.first[name] for c in chains if name in c.first]
        mid = f'{statistics.median(seen):.2f}' if seen else 'never'
        lines.append(f'| {name} | {mid} | {len(seen)} of {len(chains)} |')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('--runs', type=int, default=1, help='runs, each its own car (1)')
    parser.add_argument('--ahead', type=float, default=8.0,
                        help='m from the car to the post when placed (8)')
    parser.add_argument('--follower', default='mpc', help='the car (mpc)')
    parser.add_argument('--out', type=Path, default=OUT, help=f'the folder ({OUT})')
    args = parser.parse_args(argv)
    course = courses.load('s-course')
    folder = args.out / time.strftime('%Y-%m-%d-%H%M%S')
    folder.mkdir(parents=True, exist_ok=True)
    report = [f'# Latency chain, {time.strftime("%Y-%m-%d %H:%M")}, commit '
              f'{commit()}', '',
              f'A post placed on the plan {args.ahead:g} m ahead of the car, rolling '
              f'steadily at {ROLLING:g} m/s or more, on lot P5. Seconds of sim time.', '']
    chains = []
    for n in range(1, args.runs + 1):
        out = folder / f'run-{n}'
        out.mkdir()
        with course_run.car_on(course, args.follower, False, out) as why_not:
            chain, why = (None, why_not) if why_not else watch(course, args.ahead)
        if chain is None:
            say(f'run {n}: no run: {why}')
            report += [f'## Run {n}: no run ({why})', '']
            continue
        chains.append(chain)
        say(f'run {n}:')
        print(latency.table(chain))
        report += [f'## Run {n}', '', latency.table(chain), '']
    if chains and len(chains) > 1:
        report += ['## Medians', '', medians(chains), '']
        print(medians(chains))
    (folder / 'latency.md').write_text('\n'.join(report))
    results.keep(results_import.latency_record, folder / 'latency.md')
    say(f'the report: {folder / "latency.md"}')
    return 0 if chains else 2


if __name__ == '__main__':
    sys.exit(main())
