#!/usr/bin/env python3
"""
A crowd on the world domain: a course file's people (and cones) as a peer of the world.

    pixi run crowd s-course-walker                # its people: list, this computer only
    pixi run crowd s-course-walker --cones        # its cones too
    pixi run crowd --person 20,5                  # one person standing at map x 20, y 5
    pixi run crowd --person 20,5 --world SUBNET --world-peers orin.local
    pixi run crowd s-course-walker --print        # the parameters only, nothing started

It starts `aav_peer crowd` (docs/designs/2026-12-14_p2p-world.md, section 5): every car
with `world_peer:=true` sees them, and a car with `virtual_things:=true` stops for them.
GO is the moment the crowd starts: each walker appears `start_after` s later.

The crowd joins only the world domain (101), never a car's own domain: it is the one
stand-in that may reach the network, and only with `--world SUBNET` (the README's "stand-ins
stay local" rule names it). By default the world stays on this computer (LOCALHOST).
"""

import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import sys

from _source_tree import ROOT
import courses

NAVSAT = ROOT / 'ros' / 'pose' / 'aav_localization' / 'config' / 'navsat.yaml'
CAMPUS = ROOT / 'maps' / 'campus' / 'campus.sdf'


def walkers_json(course):
    """Return the course's people as crowd's `walkers` parameter (JSON, map frame)."""
    return json.dumps([{'id': w.name, 'path': [list(p) for p in w.path], 'speed': w.speed,
                        'start_after': w.start_after, 'then': w.then}
                       for w in course.people])


def person_json(text, number):
    """Return one standing person at 'X,Y' (map frame) as a walker: a path on the spot."""
    x, y = (float(v) for v in text.split(','))
    return {'id': f'person-{number}', 'path': [[x, y], [x + 0.01, y]], 'speed': 0.001,
            'start_after': 0.0, 'then': 'stop'}


def parameters(args, course=None):
    """Return crowd's ROS parameters as name:=value strings."""
    from aav_description import world_map
    world = Path(args.world_file)
    walkers = json.loads(walkers_json(course)) if course else []
    walkers += [person_json(p, i) for i, p in enumerate(args.person or [], 1)]
    cones = [list(c) for c in course.cones] if course and args.cones else []
    place = world.parent / 'place.yaml'
    lat, lon = world_map.datum(str(NAVSAT), str(place))
    name = world.stem
    return [f'peer:={socket.gethostname().split(".")[0]}/{args.name}',
            # Quoted, so ROS reads the JSON as a string, not as a YAML list.
            f"walkers:='{json.dumps(walkers)}'", f"cones:='{json.dumps(cones)}'",
            f'map_id:={world_map.map_id(name, world_file=str(world) if world.is_file() else None)}',
            f'datum_lat:={lat}', f'datum_lon:={lon}',
            f'world_range:={args.world}', f"world_peers:='{','.join(args.world_peers)}'",
            f'world_domain:={args.world_domain}']


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('course', nargs='?', help='a course of tools/courses, or a file')
    parser.add_argument('--person', action='append', metavar='X,Y',
                        help='a person standing here (map frame); again for more')
    parser.add_argument('--cones', action='store_true', help="the course's cones too")
    parser.add_argument('--name', default='crowd', help="the peer's name (computer/NAME)")
    parser.add_argument('--world', default='LOCALHOST', choices=['LOCALHOST', 'SUBNET'],
                        help='the world domain on this computer only, or the network')
    parser.add_argument('--world-peers', default='', type=lambda s: [p for p in s.split(',')
                                                                      if p],
                        help='static peers for the world domain (where multicast is blocked)')
    parser.add_argument('--world-domain', type=int, default=101)
    parser.add_argument('--world-file', default=str(CAMPUS),
                        help='the world: its place.yaml gives the datum (the campus)')
    parser.add_argument('--print', action='store_true', help='print the parameters only')
    args = parser.parse_args(argv)
    if not args.course and not args.person:
        parser.error('give a course, or --person X,Y')
    course = courses.load(args.course) if args.course else None
    params = parameters(args, course)
    if args.print:
        print('\n'.join(params))
        return 0
    cmd = ['ros2', 'run', 'aav_peer', 'crowd', '--ros-args']
    for p in params:
        cmd += ['-p', p]
    os.execvp(cmd[0], cmd) if os.name == 'posix' else sys.exit(subprocess.call(cmd))
    return 0


if __name__ == '__main__':
    sys.exit(main())
