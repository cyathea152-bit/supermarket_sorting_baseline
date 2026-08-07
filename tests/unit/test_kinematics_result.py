import math

from core.kinematics_result import joint_positions_or_none, validate_ik_solutions


LIMITS = [(-1.0, 1.0)] * 7


def test_empty_ik_is_failure():
    result = validate_ik_solutions([], 7, LIMITS)
    assert not result.success
    assert result.reason == "ik_returned_empty"


def test_non_finite_ik_is_failure():
    result = validate_ik_solutions([[0, 0, 0, math.nan, 0, 0, 0]], 7, LIMITS)
    assert not result.success
    assert result.reason == "non_finite_joint_position"


def test_wrong_joint_count_is_failure():
    result = validate_ik_solutions([[0, 0, 0]], 7, LIMITS)
    assert not result.success
    assert result.reason == "wrong_joint_count"


def test_out_of_limit_ik_is_failure():
    result = validate_ik_solutions([[0, 0, 0, 2.0, 0, 0, 0]], 7, LIMITS)
    assert not result.success
    assert result.reason == "joint_limit_violation"


def test_failed_ik_is_never_published():
    result = validate_ik_solutions([], 7, LIMITS)
    published = []
    positions = joint_positions_or_none(result)
    if positions is not None:
        published.append(positions)
    assert published == []

