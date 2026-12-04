"""
The other cars' body (models/car/model.sdf, the digital twin, step 5) against vehicle.yaml.

No ROS needed. The lidar meets its "outline" (the rays only) and the physics its collision:
both must be the measured box, so a car's lidar sees another car's true outline. What the
cameras draw must sit inside that box, at the measured wheel and sensor places.
"""

import math
from pathlib import Path
from xml.etree import ElementTree

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
MODEL = PACKAGE / 'models' / 'car' / 'model.sdf'
VEHICLE_YAML = (PACKAGE.parents[1] / 'bringup' / 'aav_description' / 'config'
                / 'vehicle.yaml')
RAYS_ONLY = '1'
CAMERAS_ONLY = '2'


def numbers(text):
    return [float(v) for v in text.split()]


def shapes(tag):
    link = ElementTree.parse(MODEL).getroot().find('model/link')
    return {s.get('name'): s for s in link.findall(tag)}


def vehicle():
    return yaml.safe_load(VEHICLE_YAML.read_text())


def close(a, b):
    return all(math.isclose(x, y, abs_tol=1e-3) for x, y in zip(a, b, strict=True))


def test_the_lidar_and_the_physics_meet_the_measured_box():
    body = vehicle()['vehicle']['body']
    size = [body['length'], body['width'], body['height']]
    centre = [body['length'] / 2 - body['rear_overhang'], 0.0, body['height'] / 2]
    outline = shapes('visual')['outline']
    collision = shapes('collision')['outline']
    assert outline.findtext('visibility_flags') == RAYS_ONLY
    for shape in (outline, collision):
        assert close(numbers(shape.findtext('geometry/box/size')), size)
        assert close(numbers(shape.findtext('pose'))[:3], centre)
    assert len(shapes('collision')) == 1, 'one collision: the measured box'


def test_the_cameras_draw_a_car_inside_the_outline():
    car = vehicle()
    v = car['vehicle']
    body = v['body']
    drawn = {n: s for n, s in shapes('visual').items() if n != 'outline'}
    assert {'chassis', 'mast', 'lidar', 'gps'} <= set(drawn)
    assert all(s.findtext('visibility_flags') == CAMERAS_ONLY for s in drawn.values())
    wheels = [s for n, s in drawn.items() if n.startswith('wheel_')]
    assert len(wheels) == 4
    radius = v['wheel_diameter'] / 2
    for wheel in wheels:
        x, y, z = numbers(wheel.findtext('pose'))[:3]
        assert min(abs(x), abs(x - v['wheelbase'])) < 1e-3, 'on an axle'
        assert math.isclose(abs(y), v['track'] / 2, abs_tol=1e-3)
        assert math.isclose(z, radius, abs_tol=1e-3)
        assert math.isclose(float(wheel.findtext('geometry/cylinder/radius')), radius)
        assert math.isclose(float(wheel.findtext('geometry/cylinder/length')),
                            v['wheel_width'])
    sensors = car['sensors']
    assert close(numbers(drawn['lidar'].findtext('pose'))[:3], sensors['lidar_link']['xyz'])
    assert close(numbers(drawn['gps'].findtext('pose'))[:3], sensors['gps_link']['xyz'])
    chassis = numbers(drawn['chassis'].findtext('geometry/box/size'))
    assert chassis[0] <= body['length'] and chassis[1] <= body['width']
