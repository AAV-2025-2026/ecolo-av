"""
A robot's or a drone's outline from its URDF, for the P2P world's body (no ROS).

Ravensim reads the whole URDF itself (`sim-core` `urdf.rs`); the world link only needs the
box that holds every collision shape, from `base_link`: length, width, height and how far
it reaches behind `base_link` (`rear_overhang`). Joints add their xyz; rotations are left
out (a wheel's cylinder lying on its side counts as standing), so the box is a little
generous. Units: m.

`namespace`: the ROS namespace a vehicle's own topics and TF tree go under (0.8).
"""

import re
from typing import Dict, Tuple
import xml.etree.ElementTree as ET


def namespace(name):
    """
    Return the ROS namespace for a vehicle's name: `rover-1` -> `rover_1`.

    A ROS name holds letters, digits and underscores, and starts with a letter.
    """
    plain = re.sub(r'[^A-Za-z0-9_]', '_', name.strip()) or 'vehicle'
    return plain if plain[0].isalpha() else f'v_{plain}'


def _numbers(text, default):
    return [float(n) for n in (text or default).split()]


def _extent(geometry) -> Tuple[float, float, float]:
    """Return a shape's half sizes (x, y, z), or zeros for a mesh (not read)."""
    box = geometry.find('box')
    if box is not None:
        x, y, z = _numbers(box.get('size'), '0 0 0')
        return x / 2, y / 2, z / 2
    cylinder = geometry.find('cylinder')
    if cylinder is not None:
        r, half = float(cylinder.get('radius', 0)), float(cylinder.get('length', 0)) / 2
        return r, r, half
    sphere = geometry.find('sphere')
    if sphere is not None:
        r = float(sphere.get('radius', 0))
        return r, r, r
    return 0.0, 0.0, 0.0


def outline(text: str) -> Dict[str, float]:
    """Return {'length', 'width', 'height', 'rear_overhang'} of a URDF's collision shapes."""
    robot = ET.fromstring(text)
    if robot.tag != 'robot':
        raise ValueError('not a URDF: its root is not <robot>')
    parent = {}
    offset = {}
    for joint in robot.findall('joint'):
        child = joint.find('child').get('link')
        parent[child] = joint.find('parent').get('link')
        origin = joint.find('origin')
        offset[child] = _numbers(origin.get('xyz') if origin is not None else None, '0 0 0')

    def where(link):
        x = y = z = 0.0
        while link in parent:
            dx, dy, dz = offset[link]
            x, y, z = x + dx, y + dy, z + dz
            link = parent[link]
        return x, y, z

    low, high = [float('inf')] * 3, [float('-inf')] * 3
    for link in robot.findall('link'):
        base = where(link.get('name'))
        for shape in link.findall('collision'):
            origin = shape.find('origin')
            at = _numbers(origin.get('xyz') if origin is not None else None, '0 0 0')
            half = _extent(shape.find('geometry'))
            for i in range(3):
                low[i] = min(low[i], base[i] + at[i] - half[i])
                high[i] = max(high[i], base[i] + at[i] + half[i])
    if low[0] == float('inf'):
        raise ValueError('no collision shape gives the body a size')
    return {'length': high[0] - low[0], 'width': high[1] - low[1],
            'height': high[2] - low[2], 'rear_overhang': -low[0]}
