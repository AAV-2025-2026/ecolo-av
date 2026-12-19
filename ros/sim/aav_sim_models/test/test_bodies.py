"""bodies.py: the sample robots' outlines from their URDFs."""

import os

from aav_sim_models import bodies
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))


def read(name):
    with open(os.path.join(HERE, '..', 'robots', name, f'{name}.urdf')) as f:
        return f.read()


def test_the_quad_spans_its_rotors():
    box = bodies.outline(read('quad'))
    # Rotor centres 0.17 m out, 0.08 m radius: 0.5 m across; legs to rotors 0.22 m high.
    assert box['length'] == pytest.approx(0.5)
    assert box['width'] == pytest.approx(0.5)
    assert box['height'] == pytest.approx(0.22)
    assert box['rear_overhang'] == pytest.approx(0.25)


def test_the_rover_is_its_box_and_wheels():
    box = bodies.outline(read('rover'))
    assert box['length'] == pytest.approx(0.6)
    assert box['rear_overhang'] == pytest.approx(0.3)
    # Its wheels' cylinders lie on their sides: taken standing, the box is a little wide.
    assert 0.5 <= box['width'] <= 0.65


def test_not_a_urdf_is_refused():
    with pytest.raises(ValueError):
        bodies.outline('<sdf/>')
    with pytest.raises(ValueError):
        bodies.outline('<robot name="x"><link name="base_link"/></robot>')


def test_a_vehicles_name_becomes_its_namespace():
    assert bodies.namespace('rover-1') == 'rover_1'
    assert bodies.namespace('drone-1') == 'drone_1'
    assert bodies.namespace('2nd bot') == 'v_2nd_bot'
    assert bodies.namespace('') == 'vehicle'
