"""body_run.py's plans and verdicts (no ROS)."""

import math

import body_run


def test_the_plan_runs_in_order_then_ends():
    plan = ((1.0, 0.5, 0.0), (2.0, 0.0, 1.0))
    assert body_run.plan_at(plan, 0.5) == (0.5, 0.0)
    assert body_run.plan_at(plan, 2.9) == (0.0, 1.0)
    assert body_run.plan_at(plan, 3.1) is None


def test_the_robot_plan_ends_standing_still():
    total = sum(length for length, _, _ in body_run.ROBOT_PLAN)
    assert body_run.plan_at(body_run.ROBOT_PLAN, total - 0.1) == (0.0, 0.0)


def test_a_drive_that_went_turned_and_stopped_passes():
    poses = [(t * 0.1, min(t, 40) * 0.1, 0.0, 0.0, min(t, 40) * math.pi / 80)
             for t in range(60)]
    passed, why = body_run.judge_robot(poses)
    assert passed, why


def test_a_robot_that_never_moved_fails():
    poses = [(t * 0.1, 0.0, 0.0, 0.0, 0.0) for t in range(60)]
    assert not body_run.judge_robot(poses)[0]
    assert body_run.judge_robot([])[1] == 'no truth heard'


def flight(top, end_x, end_z):
    up = [(t * 0.1, 0.0, 0.0, top * t / 30, 0.0) for t in range(31)]
    return up + [(3.1, end_x, 0.0, end_z, 0.0)]


def test_a_drone_that_rose_flew_and_landed_passes():
    passed, why = body_run.judge_drone(flight(3.0, 15.0, 0.0))
    assert passed, why
    assert body_run.landed_at_goal(flight(3.0, 15.0, 0.0))


def test_a_drone_too_low_or_short_or_still_up_fails():
    assert not body_run.judge_drone(flight(2.0, 15.0, 0.0))[0]
    assert not body_run.judge_drone(flight(3.0, 12.0, 0.0))[0]
    assert not body_run.judge_drone(flight(3.0, 15.0, 1.0))[0]
    assert not body_run.landed_at_goal(flight(3.0, 15.0, 1.0))


def test_the_mission_names_the_height_and_goal():
    assert body_run.MISSION.startswith('takeoff 3;')
    assert 'goto 15 0' in body_run.MISSION
