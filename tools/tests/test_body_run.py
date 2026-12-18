"""body_run.py's plan and verdict (no ROS)."""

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
    poses = [(t * 0.1, min(t, 40) * 0.1, 0.0, min(t, 40) * math.pi / 80) for t in range(60)]
    passed, why = body_run.judge_robot(poses)
    assert passed, why


def test_a_robot_that_never_moved_fails():
    poses = [(t * 0.1, 0.0, 0.0, 0.0) for t in range(60)]
    assert not body_run.judge_robot(poses)[0]
    assert body_run.judge_robot([])[1] == 'no truth heard'
