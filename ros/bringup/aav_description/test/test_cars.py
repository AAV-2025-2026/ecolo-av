"""Who's who: a real car only on 42, a virtual car only on 61-80, the rest refused."""

from aav_description import cars
import pytest


def test_a_real_car_only_on_42():
    assert cars.check_domain('real', 42) == 42
    for domain in (0, 41, 43, 61, 150):
        with pytest.raises(ValueError, match=r'a real car runs only on ROS domain 42, not'):
            cars.check_domain('real', domain)


def test_a_virtual_car_only_on_61_to_80():
    assert [d for d in range(0, 233) if d in cars.DOMAINS['virtual']] == list(range(61, 81))
    for domain in (61, 70, 80):
        assert cars.check_domain('virtual', domain) == domain
    for domain in (0, 42, 60, 81, 150):
        with pytest.raises(ValueError, match=r'only on ROS domain 61-80, not'):
            cars.check_domain('virtual', domain)


def test_the_refusal_names_the_car_and_the_fix():
    with pytest.raises(ValueError) as why:
        cars.check_domain('virtual', 42, 'mppi-1')
    assert str(why.value) == ("car 'mppi-1' is virtual: a virtual car runs only on ROS "
                              'domain 61-80, not 42 (export ROS_DOMAIN_ID=61)')
    assert cars.taken(61, 'mppi-1') == "domain 61 already has car 'mppi-1'"


def test_an_unknown_kind_is_refused():
    with pytest.raises(ValueError, match='pick real or virtual'):
        cars.check_domain('ghost', 42)


def test_cars_and_tests_never_share_a_domain():
    for kind in cars.DOMAINS.values():
        assert not set(kind) & set(cars.TEST_DOMAINS)
    assert max(cars.TEST_DOMAINS) <= 232       # Fast DDS breaks above


def test_the_domain_comes_from_the_environment():
    assert cars.domain_from_env({}) == 0
    assert cars.domain_from_env({'ROS_DOMAIN_ID': ' 61 '}) == 61
    with pytest.raises(ValueError, match='not a number'):
        cars.domain_from_env({'ROS_DOMAIN_ID': 'x'})


def test_a_car_file_says_who_the_car_is(tmp_path):
    path = tmp_path / 'mppi.yaml'
    path.write_text("name: mppi-1\ncolour: '#3cb44b'\nkind: virtual\nslots: {}\n")
    assert cars.load(str(path)) == {'name': 'mppi-1', 'colour': '#3cb44b', 'kind': 'virtual'}


@pytest.mark.parametrize('text, why', [
    ("colour: '#3cb44b'\nkind: virtual\n", 'no name'),
    ("name: a\nkind: virtual\n", 'no colour'),
    ("name: a\ncolour: green\nkind: virtual\n", 'is not #rrggbb'),
    ("name: a\ncolour: '#3cb44b'\nkind: boat\n", 'pick real or virtual'),
    ('- a list\n', 'not a car file'),
])
def test_a_car_file_missing_who_it_is_is_refused(text, why):
    with pytest.raises(ValueError, match=why):
        cars.parse(text, 'x.yaml')


def car_file(tmp_path, kind='virtual', name='mppi-1'):
    path = tmp_path / f'{name}.yaml'
    path.write_text(f"name: {name}\ncolour: '#3cb44b'\nkind: {kind}\n")
    return str(path)


def test_a_start_checks_the_kind_the_domain_and_who_is_there(tmp_path):
    virtual = car_file(tmp_path)
    assert cars.check_start(virtual, 'virtual', 61, lambda d: None)['name'] == 'mppi-1'
    with pytest.raises(ValueError, match="is virtual, but this launch starts a real car"):
        cars.check_start(virtual, 'real', 42)
    with pytest.raises(ValueError, match='not 42'):
        cars.check_start(virtual, 'virtual', 42)
    with pytest.raises(ValueError, match="^domain 62 already has car 'mpc-1'$"):
        cars.check_start(virtual, 'virtual', 62, lambda d: 'mpc-1')
    real = car_file(tmp_path, 'real', 'orin')
    assert cars.check_start(real, 'real', 42)['kind'] == 'real'
