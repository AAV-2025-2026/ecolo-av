#!/usr/bin/env python3
"""
Drive a test course in the simulator and score it (docs/designs/2026-12-10_test-courses.md).

    pixi run course                     # the courses there are
    pixi run course s-course            # one virtual car drives it; the score
    pixi run course s-course --follower mpc
    pixi run course s-course --launch voxel_map:=false  # the scan's costmap, the baseline
    pixi run course s-course --in-the-way   # one more cone, in the first straight's middle:
                                        # the car must go round it, and still pass
    pixi run course s-course --blocked  # a fence of cones right across the first straight:
                                        # this must NOT pass, or the score is worth nothing

It starts one virtual car (`virtual_cars.py`'s own command, on a free domain of 61-80, this
computer only) at the course's start, places the cones in its Ravensim, and sends the gates
to the navigator one at a time, each once the last is reached: the goals any drive gets. A
gate the navigator gives up on ends the run. Then the score (`courses.score`), from
Ravensim's truth. A course's `people:` (courses.Walker) walk in Ravensim from GO: each a
person mid-step (models/person_walking; its lidar box the post's), set moving along its
path (SetEntityState, a pose and a velocity, again at each corner), until the crowd peer
of the P2P world design walks them instead.
The car's locks and limits are as in every simulated drive; the course's
`speed` is the launch's sim_speed, and no course can ask for more than `courses.FASTEST`.

Never the real car: it refuses any domain outside 61-80.

The run's folder (`--out`, ~/aav-tests/courses/<time>-<name>): `truth.csv` (s, x, y, yaw),
`things.jsonl` (what /world/things said, in the map frame: `pixi run perception` scores it),
`detections.jsonl` (the detector's boxes, beside it), `contacts.jsonl` (what Ravensim said
the car touched: a wall, a person - a hit, the run fails in red - or a cone it pushed),
`cones.json` (where each cone stood at the end: a pushed one moved),
`result.yaml` (the score), `path.png` (the drive from above), `course.log` (the car's).
Ends 0: passed, 1: not, 2: can't run.

The course's area goes to both costmaps first, as a fence (`courses.fence`, lethal outside):
the planner keeps the car inside, as the score wants (`--no-fence`: not).

Subscribes  /vehicle/sim/truth (nav_msgs/Odometry), /world/things (aav_interfaces/Things),
            /vehicle/sim/contacts (aav_interfaces/Contact), /vehicle/sim/entities
            (visualization_msgs/MarkerArray) and /vehicle/sim/entity_poses
            (geometry_msgs/PoseArray): where the cones ended,
            /perception/detections (vision_msgs/Detection2DArray), TF, and what
            `virtual_goal.GoalSender` does
Publishes   /drivers/nav/costmap/painted (nav2_msgs/Costmap, latched: the fence)
Calls       /vehicle/sim/spawn_entity (simulation_interfaces/SpawnEntity),
            /vehicle/sim/set_entity_state (simulation_interfaces/SetEntityState, the people),
            /navigate_to_pose (nav2_msgs/NavigateToPose, our navigator)
"""

import argparse
import contextlib
import csv
import dataclasses
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import courses
import virtual_cars
import yaml

ROOT = virtual_cars.ROOT
CONE = ROOT / 'ros/sim/aav_sim_models/models/cone/model.sdf'
PERSON = ROOT / 'ros/sim/aav_sim_models/models/person_walking/model.sdf'   # mid-step, 1.76 m
MODELS = ROOT / 'ros/sim/aav_sim_models/models'
WALK_EVERY = 0.2      # s between the people's new poses and velocities (sim time)
RESULTS = Path.home() / 'aav-tests/courses'
START_TIME = 120.0    # s of wall time for the launch to start its nodes
CAN_NOT = 2           # the exit code: the run could not be made, so there is no score


def say(what):
    """Print one line, with the time."""
    print(f'course ({time.strftime("%H:%M:%S")}): {what}', flush=True)


RED, PLAIN = '\033[1;41;97m', '\033[0m'


def table(score, colour=False):
    """Return the score as lines to read; a person hit first, as a big red line."""
    hit = score.hit_line()
    banner = []
    if hit:
        line = f'  !!!  {hit}  !!!'
        banner = [RED + line + PLAIN if colour else line]
    lines = banner + [f'  {"PASS" if ok else "FAIL"}  {question:34s} {what}'
                      for question, ok, what in score.answers()]
    closest = 'no cones' if math.isinf(score.closest) else f'{score.closest:.2f} m'
    if score.off_end is not None:
        past, left = score.off_end
        lines.append(f'        {"Stopped, from the last gate":34s} {abs(past):.2f} m '
                     f'{"past" if past > 0 else "short"}, {abs(left):.2f} m to the side')
    if score.pushed:
        lines.append(f'        {"Cones pushed":34s} ' + ', '.join(
            f'cone {i} {m:.2f} m' for i, m in sorted(score.pushed.items())))
    if score.walls:
        lines.append(f'        {"Stopped against":34s} ' + ', '.join(
            sorted({h.other for h in score.walls})))
    return lines + [f'        {"Closest to a cone":34s} {closest}',
                    f'        {"Time, distance":34s} {score.seconds:.0f} s, '
                    f'{score.metres:.0f} m']


def result(course, score, follower, why):
    """Return what result.yaml keeps."""
    return {
        'course': course.name, 'where': 'simulator', 'follower': follower,
        'passed': score.ok, 'why': why,
        **({'HIT': score.hit_line()} if score.people_hit else {}),
        'answers': [{'question': q, 'passed': ok, 'what': w} for q, ok, w in score.answers()],
        'gates_at_s': [round(t - score.began, 1) for t in score.passed],
        'closest_m': None if math.isinf(score.closest) else round(score.closest, 3),
        'off_end_m': None if score.off_end is None else [round(v, 3) for v in score.off_end],
        'seconds': round(score.seconds, 1), 'metres': round(score.metres, 1),
        'people_hit': [{'name': h.other, 'speed_mps': round(h.speed, 2),
                        'at_s': round(h.t - score.began, 1),
                        'x': round(h.x, 2), 'y': round(h.y, 2)} for h in score.people_hit],
        'cones_pushed_m': {i: round(m, 3) for i, m in sorted(score.pushed.items())},
        'stopped_against': sorted({h.other for h in score.walls})}


def with_cones(course, more):
    """Return the course with more cones on it, scored as its own are."""
    return dataclasses.replace(course, cones=course.cones + tuple(more))


def in_the_way(course):
    """Return the place half way from the start to the first gate."""
    a, b = course.start, course.gates[0].pose
    return ((a.x + b.x) / 2, (a.y + b.y) / 2)


def fence(course, every=0.8):
    """Return cones right across the area there, too close together for the car."""
    ahead, _ = course.corner.seen(*in_the_way(course))
    wide = course.area[1]
    places = (course.corner.put(ahead, every / 2 + i * every) for i in range(int(wide / every)))
    return [(p.x, p.y) for p in places]


def picture(course, poses, score, path):
    """Draw the drive from above, in the course's own frame."""
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    own = [course.corner.seen(x, y) for _, x, y, _ in poses]
    long, wide = course.area
    fig, ax = plt.subplots(figsize=(10, 10 * wide / long + 1.2))
    ax.add_patch(plt.Rectangle((0, 0), long, wide, fill=False, ec='0.5', lw=1.5))
    for i, g in enumerate(course.gates, 1):
        x, y = course.corner.seen(g.pose.x, g.pose.y)
        yaw = g.pose.yaw - course.corner.yaw
        dx, dy = -math.sin(yaw) * g.width / 2, math.cos(yaw) * g.width / 2
        ax.plot([x - dx, x + dx], [y - dy, y + dy], color='0.6', lw=3)
        ax.annotate(str(i), (x + dx, y + dy), color='0.3', fontsize=12)
    for i, cone in enumerate(course.cones, 1):
        ax.plot(*course.corner.seen(*cone), marker='^', ms=9,
                color='#b5121b' if i in score.touched else '#f28c0d')
    if own:
        ax.plot([x for x, _ in own], [y for _, y in own], color='#1e6fe0', lw=2.5)
    for h in score.people_hit:
        ax.plot(*course.corner.seen(h.x, h.y), marker='X', ms=28, color='#d00000',
                mec='white', mew=2)
    ax.set(aspect='equal', xlim=(-1, long + 1), ylim=(-1, wide + 1), xlabel='m', ylabel='m')
    ax.set_title(score.hit_line() if score.people_hit else
                 f'{course.name}: {"passed" if score.ok else "not passed"}',
                 color='#d00000' if score.people_hit else 'black',
                 fontweight='bold' if score.people_hit else 'normal')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def place(node, spawn, request, wait=10.0):
    """Ask the simulator to place one thing, again if its reply is lost; True once placed."""
    attempt = 0
    while True:
        attempt += 1
        placed = spawn.call_async(request)
        code = placed.result().result.result if node.spin_until(placed.done, wait) else None
        answer = courses.spawn_answer(attempt, code)
        if answer != 'again':
            return answer == 'placed'


class People:
    """The course's walkers in Ravensim: placed once, then moved along their paths."""

    def __init__(self, node, walkers):
        from simulation_interfaces.srv import SetEntityState
        self.walkers = walkers
        self.client = node.create_client(SetEntityState, '/vehicle/sim/set_entity_state')
        self.request = SetEntityState.Request
        self.began = None
        self.asked, self.moved, self.refused = [], 0, ''

    def place(self, node, spawn):
        """Put each walker at its start; return why not, or ''."""
        from simulation_interfaces.srv import SpawnEntity
        for w in self.walkers:
            request = SpawnEntity.Request(name=w.name, uri=str(PERSON))
            request.initial_pose.header.frame_id = 'map'
            request.initial_pose.pose.position.x, request.initial_pose.pose.position.y = \
                w.path[0]
            request.initial_pose.pose.orientation.w = 1.0
            if not place(node, spawn, request):
                return f'the simulator did not place {w.name} ({courses.SPAWN_TRIES} tries)'
        return ''

    def go(self, now):
        """GO: the walkers' clocks start now (s)."""
        self.began = now

    def step(self, now):
        """Send each walker's pose and velocity for `now` (s); fire and forget."""
        for f in [f for f in self.asked if f.done()]:
            self.asked.remove(f)
            answer = f.result()
            if answer is not None and answer.result.result == 1:
                self.moved += 1
            elif answer is not None:
                self.refused = answer.result.error_message
        if self.began is None or not self.client.service_is_ready():
            return
        for w in self.walkers:
            x, y, vx, vy = w.at(now - self.began)
            request = self.request(entity=w.name)
            request.state.header.frame_id = 'map'
            request.state.pose.position.x, request.state.pose.position.y = x, y
            # The model's origin is on the ground (0.9 lifted the walker off it, 19 Dec).
            request.state.pose.position.z = 0.0
            yaw = math.atan2(vy, vx) if vx or vy else 0.0
            request.state.pose.orientation.z = math.sin(yaw / 2)
            request.state.pose.orientation.w = math.cos(yaw / 2)
            request.state.twist.linear.x, request.state.twist.linear.y = vx, vy
            self.asked.append(self.client.call_async(request))

    def said(self):
        """Return how the walkers went, in words."""
        if not self.walkers:
            return ''
        return (f'the people: {self.moved} moves taken by Ravensim'
                + (f', refused: {self.refused}' if self.refused else ''))


def drive(course, truth_file, fenced=True, things_file=None):
    """
    Place the cones and things, and drive the gates, on this process's own ROS domain.

    Return (arrived, why not). Every true pose goes into `truth_file` from the first goal on.
    `fenced`: the area's edge is painted into the costmaps first (courses.fence).
    `things_file`: each /world/things message from the first goal on, as one JSON line in
    the map frame (by the map -> odom tf), as `watch_things` says; `pixi run perception`
    scores it (perception_score.py).
    """
    from nav_msgs.msg import Odometry
    import rclpy
    from simulation_interfaces.srv import SpawnEntity
    import virtual_goal

    rclpy.init()
    node = virtual_goal.GoalSender(0)
    rows, on = [], [False]

    def truth(msg):
        if on[0]:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            rows.append((virtual_goal.seconds(msg.header.stamp), p.x, p.y,
                         2.0 * math.atan2(q.z, q.w)))

    node.create_subscription(Odometry, '/vehicle/sim/truth', truth, 50)
    contacts = watch_contacts(node, on)
    cones_now = watch_cones(node)
    seen_things, boxes = [], []
    if things_file is not None:
        seen_things = watch_things(node, on)
        boxes = watch_boxes(node, on)
    if fenced:
        # The area's edge, as a painting both costmaps keep (latched): the planner keeps
        # the car inside it, as the score does (courses.fence).
        from nav2_msgs.msg import Costmap
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rung_painted import costmap_msg, TOPIC
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_publisher(Costmap, TOPIC, latched).publish(
            costmap_msg(courses.fence(course)))
    spawn = node.create_client(SpawnEntity, '/vehicle/sim/spawn_entity')
    people = People(node, course.people)

    def clock():
        return node.get_clock().now().nanoseconds * 1e-9

    node.create_timer(WALK_EVERY, lambda: people.step(clock()))
    try:
        if not node.spin_until(spawn.service_is_ready, START_TIME):
            return None, 'the simulator never offered spawn_entity'
        for i, (x, y) in enumerate(course.cones, 1):
            request = SpawnEntity.Request(name=f'course_cone_{i}', uri=str(CONE))
            request.initial_pose.header.frame_id = 'map'
            request.initial_pose.pose.position.x = x
            request.initial_pose.pose.position.y = y
            request.initial_pose.pose.orientation.w = 1.0
            if not place(node, spawn, request):
                return None, (f'the simulator did not place cone {i} '
                              f'({courses.SPAWN_TRIES} tries)')
        why = people.place(node, spawn)
        if why:
            return None, why
        for i, t in enumerate(course.things, 1):
            model, _ = courses.THING_KINDS[t.kind]
            request = SpawnEntity.Request(name=f'course_{t.kind}_{i}',
                                          uri=str(MODELS / model / 'model.sdf'))
            request.initial_pose.header.frame_id = 'map'
            request.initial_pose.pose.position.x = t.pose.x
            request.initial_pose.pose.position.y = t.pose.y
            request.initial_pose.pose.orientation.z = math.sin(t.pose.yaw / 2.0)
            request.initial_pose.pose.orientation.w = math.cos(t.pose.yaw / 2.0)
            if not place(node, spawn, request):
                return None, f'the simulator did not place thing {i} ({t.kind})'
        say(f'{len(course.cones)} cones, {len(course.things)} things and '
            f'{len(course.people)} people placed; waiting for the car')
        if virtual_goal.wait_ready(node) is not True:
            return None, 'the car never got ready'
        on[0] = True
        people.go(clock())
        progress = virtual_goal.campus_routes.Progress()
        for at, x, y, yaw in course.goals():
            goal = virtual_goal.campus_routes.Waypoint(x, y, yaw, at)
            ok, why, took = virtual_goal.drive_leg(node, goal, progress)
            say(f'{"REACHED" if ok else "FAIL"} {at} after {took:.0f} s{"" if ok else ": " + why}')
            if not ok:
                return False, f'{at}: {why}'
        return True, ''
    finally:
        if people.said():
            say(people.said())
        with open(truth_file, 'w', newline='') as f:
            out = csv.writer(f)
            out.writerow(('s', 'x', 'y', 'yaw'))
            out.writerows(rows)
        with open(truth_file.with_name('contacts.jsonl'), 'w') as f:
            f.writelines(json.dumps(line) + '\n' for line in contacts)
        truth_file.with_name('cones.json').write_text(json.dumps(
            {k: v for k, v in cones_now().items() if courses.cone_number(k) is not None}))
        if things_file is not None:
            with open(things_file, 'w') as f:
                f.writelines(json.dumps(line) + '\n' for line in seen_things)
            with open(things_file.with_name('detections.jsonl'), 'w') as f:
                f.writelines(json.dumps(line) + '\n' for line in boxes)
        node.destroy_node()
        rclpy.try_shutdown()


def watch_contacts(node, on):
    """
    Keep each /vehicle/sim/contacts message while `on[0]`; return the list.

    Each kept: {'t', 'other', 'kind' (wall, person, pushed), 'speed', 'x', 'y', 'impulse'}.
    """
    from aav_interfaces.msg import Contact
    import virtual_goal
    kept = []

    def heard(msg):
        if not on[0] or msg.kind >= len(courses.CONTACT_KINDS):
            return
        kept.append({'t': virtual_goal.seconds(msg.header.stamp), 'other': msg.b,
                     'kind': courses.CONTACT_KINDS[msg.kind], 'speed': msg.speed,
                     'x': msg.where.x, 'y': msg.where.y, 'impulse': msg.impulse})
        if msg.kind == Contact.PERSON:
            say(f'A PERSON WAS HIT: {msg.b} at {msg.speed:.1f} m/s')

    node.create_subscription(Contact, '/vehicle/sim/contacts', heard, 10)
    return kept


def watch_cones(node):
    """Follow where each placed model stands (latched lists); return a getter {name: (x, y)}."""
    from geometry_msgs.msg import PoseArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    names, poses = [], []

    def listed(msg):
        names[:] = [m.ns for m in msg.markers if m.action != Marker.DELETEALL]

    def placed(msg):
        poses[:] = [(p.position.x, p.position.y) for p in msg.poses]

    node.create_subscription(MarkerArray, '/vehicle/sim/entities', listed, latched)
    node.create_subscription(PoseArray, '/vehicle/sim/entity_poses', placed, latched)
    return lambda: dict(zip(names, poses)) if len(names) == len(poses) else {}


def read_contacts(path):
    """Return the contacts `drive` kept, as courses.Hit each (none: no file)."""
    if not path.is_file():
        return []
    return [courses.Hit(c['other'], c['kind'], c['t'], c['speed'], c['x'], c['y'])
            for c in map(json.loads, path.read_text().splitlines()) if c]


def read_cones(path):
    """Return where each cone stood at the end, {name: (x, y)} (none: no file)."""
    return {k: tuple(v) for k, v in json.loads(path.read_text()).items()} \
        if path.is_file() else {}


def watch_boxes(node, on):
    """
    Keep each /perception/detections message while `on[0]`; return the list.

    Each kept: [t, frame, [[label, score, u, v, width, height], ...]] (pixels, the box's
    middle and size): what the detector said, to tell a thing never named because nothing
    boxed it from one boxed but not matched.
    """
    from vision_msgs.msg import Detection2DArray
    import virtual_goal

    kept = []

    def heard(msg):
        if not on[0]:
            return
        kept.append([virtual_goal.seconds(msg.header.stamp), msg.header.frame_id, [
            [d.results[0].hypothesis.class_id if d.results else '',
             round(d.results[0].hypothesis.score, 3) if d.results else 0.0,
             round(d.bbox.center.position.x, 1), round(d.bbox.center.position.y, 1),
             round(d.bbox.size_x, 1), round(d.bbox.size_y, 1)] for d in msg.detections]])

    node.create_subscription(Detection2DArray, '/perception/detections', heard, 10)
    return kept


def watch_things(node, on):
    """
    Keep each /world/things message, in the map frame, while `on[0]`; return the list.

    Each kept: [t, [[id, kind, x, y, length, width, vx, vy, height], ...], frames] (t: the
    message's stamp, s; vx, vy turned into the map frame; the boxes keep odom's axes).
    `frames`: {'map_odom': [x, y, yaw], 'odom_base': [x, y, yaw]}, the newest of each when
    the message came: the car's place in odom lets `perception_score.py` put the things
    on the car's true pose instead, so a map -> odom jump is not scored as perception's.
    """
    from aav_interfaces.msg import Things
    from rclpy.time import Time
    import tf2_ros
    import virtual_goal

    buffer = tf2_ros.Buffer()
    node._course_tf = tf2_ros.TransformListener(buffer, node)   # kept alive with the node
    kept = []

    def pose(parent, child):
        tf = buffer.lookup_transform(parent, child, Time())
        tr, q = tf.transform.translation, tf.transform.rotation
        return [round(tr.x, 3), round(tr.y, 3), round(2.0 * math.atan2(q.z, q.w), 5)]

    def heard(msg):
        if not on[0]:
            return
        try:
            map_odom = pose('map', msg.header.frame_id)
            odom_base = pose(msg.header.frame_id, 'base_link')
        except tf2_ros.TransformException:
            return
        tx, ty, yaw = map_odom
        c, s = math.cos(yaw), math.sin(yaw)
        kept.append([virtual_goal.seconds(msg.header.stamp), [
            [t.id, t.kind, round(tx + c * t.x - s * t.y, 3), round(ty + s * t.x + c * t.y, 3),
             round(t.length, 2), round(t.width, 2),
             round(c * t.vx - s * t.vy, 3), round(s * t.vx + c * t.vy, 3), round(t.height, 2)]
            for t in msg.things], {'map_odom': map_odom, 'odom_base': odom_base}])

    node.create_subscription(Things, '/world/things', heard, 10)
    return kept


def read_truth(path):
    """Return the poses `drive` kept: (s, x, y, yaw) each."""
    with open(path, newline='') as f:
        return [tuple(float(r[k]) for k in ('s', 'x', 'y', 'yaw')) for r in csv.DictReader(f)]


@contextlib.contextmanager
def car_on(course, follower, cameras, out, launch=()):
    """
    Start one virtual car at the course's start, on a free domain of 61-80; stop it after.

    Yields None once its launch has started its nodes (this process is then on its
    domain), else why not (a str). `tools/latency_chain.py` starts its car the same way.
    """
    from aav_io_mux.domains import free_domain
    template = virtual_cars.CAR_FILE.read_text()
    allowed = yaml.safe_load(template)['slots']['follower']['allowed']

    def free(domain):
        try:
            free_domain(domain, domain)
            return True
        except RuntimeError:
            return False

    domain, = virtual_cars.pick_domains(1, free)
    start = course.start
    car, = virtual_cars.plan([follower], [domain], allowed,
                             tours=[(('', 0), (start.x, start.y, start.yaw))])
    car_file, log = out / 'car.yaml', out / 'course.log'
    car_file.write_text(virtual_cars.car_file_text(template, car))
    say(f'{course.name} on lot {course.lot}: {car.name} on domain {domain}, its page '
        f'http://127.0.0.1:{car.web_port}; the run in {out}')
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    with log.open('w') as f:
        launch = subprocess.Popen(
            virtual_cars.command(car, car_file, 'campus', cameras,
                                 [f'sim_speed:={course.speed}', *launch]),
            cwd=ROOT, start_new_session=True, stdout=f, stderr=subprocess.STDOUT)
    try:
        # A node on the domain before the launch's own check makes it refuse the domain.
        end = time.monotonic() + START_TIME
        started = None
        while not virtual_cars.launched(log.read_text(errors='replace')):
            if launch.poll() is not None or time.monotonic() > end:
                started = f'the car did not start: {log}'
                break
            time.sleep(1.0)
        yield started
    finally:
        virtual_cars.stop([launch])


def run(course, follower, cameras, out, fenced=True, launch=()):
    """Start the car, drive the course, stop the car; return (score or None, why not)."""
    with car_on(course, follower, cameras, out, launch) as why_not:
        if why_not:
            return None, why_not
        arrived, why = drive(course, out / 'truth.csv', fenced, out / 'things.jsonl')
        if arrived is None:
            return None, why
        return courses.score(course, read_truth(out / 'truth.csv'), arrived,
                             contacts=read_contacts(out / 'contacts.jsonl'),
                             cones_now=read_cones(out / 'cones.json')), why


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('course', nargs='?', help='a course of tools/courses, or a file')
    parser.add_argument('--follower', default='mpc', help='the car (mpc)')
    parser.add_argument('--cameras', action='store_true', help='with the cameras (slower)')
    parser.add_argument('--in-the-way', action='store_true',
                        help='one more cone, half way to the first gate')
    parser.add_argument('--blocked', action='store_true',
                        help='a fence of cones across the area there: it must not pass')
    parser.add_argument('--out', type=Path, help="the run's folder")
    parser.add_argument('--launch', action='append', default=[], metavar='NAME:=VALUE',
                        help='one more sim.launch.py argument, such as voxel_map:=true (a '
                             'challenger on the same course); again for more')
    parser.add_argument('--no-fence', action='store_true',
                        help="leave the area's edge out of the costmaps (as before 15 Dec)")
    args = parser.parse_args(argv)
    if not args.course:
        for name in courses.names():
            c = courses.load(name)
            print(f'{name}: {c.about}, on lot {c.lot} ({len(c.gates)} gates, '
                  f'{len(c.cones)} cones, {c.speed:g} m/s at most)')
        return 0
    try:
        course = courses.load(args.course)
    except courses.BadCourse as e:
        print(f'course: {e}', file=sys.stderr)
        return CAN_NOT
    if not (ROOT / 'maps' / 'campus' / 'campus.sdf').is_file():
        # The lots are on the campus world, which is made, not kept in git.
        print('course: no maps/campus/campus.sdf in this checkout: make it once with '
              '`pixi run campus`', file=sys.stderr)
        return CAN_NOT
    out = args.out or RESULTS / f'{time.strftime("%Y-%m-%d-%H%M%S")}-{course.name}'
    out.mkdir(parents=True, exist_ok=True)

    def interrupted(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupted)
    if args.in_the_way:
        course = with_cones(course, [in_the_way(course)])
    if args.blocked:
        course = with_cones(course, fence(course))
    try:
        score, why = run(course, args.follower, args.cameras, out, not args.no_fence,
                         args.launch)
    except KeyboardInterrupt:
        say('stopped: no score')
        return 130
    except (RuntimeError, ValueError) as e:
        score, why = None, str(e)
    if score is None:
        say(f'NO SCORE: {why}')
        return CAN_NOT
    (out / 'result.yaml').write_text(
        yaml.safe_dump(result(course, score, args.follower, why), sort_keys=False))
    picture(course, read_truth(out / 'truth.csv'), score, out / 'path.png')
    say(f'{course.name}: {"PASSED" if score.ok else "NOT PASSED"}{": " + why if why else ""}')
    print('\n'.join(table(score, colour=sys.stdout.isatty())))
    return 0 if score.ok else 1


if __name__ == '__main__':
    sys.exit(main())
