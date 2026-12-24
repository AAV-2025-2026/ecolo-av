"""RUN ALL's plan: each test laid out inside the place's area (run_all_plan.py, no ROS)."""

import math

import pytest
import run_all_plan as p

# A car like ours: 1.7 m ahead of base_link, 0.4 behind, 1 m wide; a stopping law of
# about our car's (1.2 s of delay, braking at 1 m/s²).
CAR = p.Car(front=1.72, rear=0.4, half_width=0.51, stop=lambda v: 1.47 * v + v * v / 2.0)


def inside_all(plan, car=CAR):
    """Every placed run's sweep, moved to its start, inside the area by the margin."""
    for r in plan.placed():
        test = p.TESTS[r.test]
        scale = r.speed / test.top
        pts = p.needs(p.sweep(test.rows(scale), test.up, test.down), car)
        x, y, yaw = r.start
        c, s = math.cos(yaw), math.sin(yaw)
        for px, py in pts:
            ax, ay = x + c * px - s * py, y + s * px + c * py
            assert p.MARGIN - 1e-6 <= ax <= plan.area.length - p.MARGIN + 1e-6, (r, ax)
            assert p.MARGIN - 1e-6 <= ay <= plan.area.width - p.MARGIN + 1e-6, (r, ay)


def test_an_area_turns_between_its_frame_and_the_map():
    a = p.Area.parse('60x36', '10,-5,90')
    assert (a.length, a.width) == (60.0, 36.0)
    x, y, yaw = a.to_map(2.0, 1.0, 0.0)
    assert (x, y) == pytest.approx((9.0, -3.0))
    assert yaw == pytest.approx(math.pi / 2)
    assert a.to_area(x, y, yaw) == pytest.approx((2.0, 1.0, 0.0))
    assert a.holds(9.0, -3.0)
    assert not a.holds(11.0, -3.0)          # behind the corner's edge
    assert not a.holds(9.0, -3.0, margin=1.5)
    with pytest.raises(ValueError):
        p.Area.parse('0x10')


def test_a_sweep_follows_the_set_speeds_and_ends_standing():
    path = p.sweep(((0.0, 1.0, 0.0), (5.0, 0.0, 0.0)), up=1.0, down=1.0)
    x, y, yaw, v = path[-1]
    assert v == 0.0
    # 1 s up (0.5 m), 4 s at 1 m/s, 1 s down (0.5 m): 5 m straight.
    assert x == pytest.approx(5.0, abs=0.1)
    assert y == pytest.approx(0.0) and yaw == pytest.approx(0.0)
    # A held curvature turns it left.
    assert p.sweep(((0.0, 1.0, 0.2), (5.0, 0.0, 0.2)), 1.0, 1.0)[-1][2] > 0.5


def test_the_stop_room_grows_with_speed():
    slow = p.needs([(0.0, 0.0, 0.0, 0.5)], CAR)
    fast = p.needs([(0.0, 0.0, 0.0, 2.5)], CAR)
    assert max(x for x, _ in fast) > max(x for x, _ in slow) + 5.0


def test_a_lot_of_a_realistic_size_holds_every_test_at_its_own_speed():
    area = p.Area.parse('60x36')
    plan = p.plan(['steer', 'springs'], CAR, area, (5.0, 18.0, 0.0))
    assert [r.status for r in plan.runs] == ['fits'] * 6
    assert [r.speed for r in plan.runs] == [1.0] * 3 + [2.5] * 3
    inside_all(plan)
    # The first starts near where the car stands, near its heading: little to drive (a
    # start keeps its straight lead-in, LEAD_IN m, inside too).
    x, y, yaw = plan.runs[0].start
    assert math.hypot(x - 5.0, y - 18.0) <= p.LEAD_IN
    assert abs(yaw) <= math.radians(30)
    for r in plan.runs:
        bx = r.start[0] - (p.LEAD_IN + CAR.rear) * math.cos(r.start[2])
        by = r.start[1] - (p.LEAD_IN + CAR.rear) * math.sin(r.start[2])
        assert area.holds(*area.to_map(bx, by)[:2], margin=p.MARGIN)
    # Each next run starts nearest the last one's end.
    for a, b in zip(plan.runs, plan.runs[1:]):
        assert math.hypot(b.start[0] - a.end[0], b.start[1] - a.end[1]) < area.length
    lines = plan.lines()
    assert lines[0].startswith('the area 60 x 36 m')
    assert any(line.startswith('springs: fits at 2.50 m/s') for line in lines)


def test_a_small_lot_shortens_what_still_measures_and_skips_the_rest():
    area = p.Area.parse('30x20')
    plan = p.plan(['steer', 'springs'], CAR, area, (5.0, 10.0, 0.0))
    steer = [r for r in plan.runs if r.test == 'steer']
    springs = [r for r in plan.runs if r.test == 'springs']
    assert {r.status for r in steer} == {'shortened'}
    # All three runs alike, so car-fit's checks compare like with like.
    assert len({r.speed for r in steer}) == 1
    assert p.TESTS['steer'].lowest <= steer[0].speed < p.TESTS['steer'].top
    assert {r.status for r in springs} == {'skipped'}
    assert 'at its lowest 1.5 m/s' in springs[0].why and 'the area gives 26 x 16' in \
        springs[0].why
    inside_all(plan)
    lines = plan.lines()
    assert any(line.startswith('steer: SHORTENED to') for line in lines)
    assert any(line.startswith('springs: SKIPPED') for line in lines)
    saved = plan.as_dict()
    assert saved['area']['length'] == 30.0
    assert [r['status'] for r in saved['runs']].count('skipped') == 3


def test_the_envelope_covers_a_car_that_turns_less_and_starts_off_heading():
    test = p.TESTS['springs']
    plain = p.needs(p.sweep(test.rows(), test.up, test.down), CAR)
    pts, end = p.envelope(test, 1.0, CAR)
    assert set(plain) <= set(pts)
    # A car turning 0.7 of the asked, started 20 degrees off: its points are in the envelope's
    # box at every heading.
    rows = tuple((t, v, 0.7 * k) for t, v, k in test.rows())
    off = p.needs(p.sweep(rows, test.up, test.down), CAR)
    c, s = math.cos(p.YAW_SLACK), math.sin(p.YAW_SLACK)
    off = [(c * x - s * y, s * x + c * y) for x, y in off]
    for h in range(p.HEADINGS):
        yaw = 2 * math.pi * h / p.HEADINGS
        a, b = p.box(pts, yaw), p.box(off, yaw)
        assert a[0] <= b[0] + 1e-9 and b[1] <= a[1] + 1e-9
    # Its end is the planned one: the whole curvature.
    assert end == pytest.approx(p.sweep(test.rows(), test.up, test.down)[-1][:3])


def test_a_run_fits_from_where_the_car_really_stands():
    area = p.Area.parse('60x36')
    plan = p.plan(['springs'], CAR, area, (5.0, 18.0, 0.0), runs=1)
    pts, _ = p.envelope(p.TESTS['springs'], 1.0, CAR)
    start = plan.runs[0].start
    assert p.fits_at(pts, area, start)
    # Turned round, the same spot sends the drive out of the lot.
    assert not p.fits_at(pts, area, (start[0], start[1], start[2] + math.pi))


def test_a_lot_too_small_for_anything_skips_it_all():
    plan = p.plan(['steer', 'springs'], CAR, p.Area.parse('8x6'), (3.0, 3.0, 0.0))
    assert plan.placed() == []
    assert {r.status for r in plan.runs} == {'skipped'}


def test_a_turned_lot_is_the_same_lot():
    # The area's corner and heading in the map change nothing in its own frame.
    a = p.plan(['steer'], CAR, p.Area.parse('30x20'), (5.0, 10.0, 0.0))
    b = p.plan(['steer'], CAR, p.Area.parse('30x20', '100,-40,33'), (5.0, 10.0, 0.0))
    assert [r.start for r in a.runs] == [r.start for r in b.runs]


def test_the_steering_test_is_the_scripted_drivers_goals():
    rows = p.TESTS['steer'].rows()
    # A goal each curvature: up to speed, then 0, the curvature held through.
    assert [k for _, v, k in rows if v > 0] == list(p.CURVES)
    half = p.TESTS['steer'].rows(0.5)
    assert max(v for _, v, _ in half) == 0.5
    assert p.TESTS['springs'].rows(0.8)[1] == (2.0, 2.0, 0.0)


def test_what_ends_run_all():
    w = p.Watch(p.Area.parse('20x12'))
    assert w.event() == ''
    w.pose = (5.0, 5.0)
    assert w.event() == ''
    w.pose = (25.0, 5.0)
    assert w.event().startswith('the car left the area')
    w.locks = {'geofence': False, 'sensor watchdog': True}
    assert w.event() == 'a lock: sensor watchdog'
    w.person = 'the RC'
    assert w.event() == 'a person drove (the RC)'
    w.estop = True
    assert w.event() == 'the E-STOP'


def test_a_car_stopped_a_little_off_its_start_still_fits():
    # 22 Dec: placed for 20 degrees of slack, the car stood 0.7 m and 9 degrees off its
    # start; checked with the 20 degrees again around that heading, it "did not fit" three
    # times and RUN ALL ended. Standing, its heading is known: HERE_SLACK only.
    area = p.Area.parse('60x36')
    test = p.TESTS['springs']
    placing, _ = p.envelope(test, 1.0, CAR, approach=True)
    worst = []
    for here in ((5.0, 18.0, 0.0), (40.0, 16.0, math.radians(150)), (30.0, 30.0, 1.0)):
        plan = p.plan(['springs'], CAR, area, here, runs=1)
        x, y, yaw = plan.runs[0].start
        here_pts, _ = p.envelope(test, 1.0, CAR, slack=p.HERE_SLACK)
        for dyaw in (-9.0, 9.0):
            for dx, dy in ((0.5, 0.5), (-0.5, 0.5), (0.5, -0.5), (-0.5, -0.5)):
                stood = (x + dx, y + dy, yaw + math.radians(dyaw))
                assert p.fits_at(here_pts, area, stood), (here, stood)
        twice, _ = p.envelope(test, 1.0, CAR)
        worst.append(p.fits_at(twice, area, (x + 0.5, y + 0.5, yaw + math.radians(9.0))))
    # The old check failed at least one of these.
    assert not all(worst)
