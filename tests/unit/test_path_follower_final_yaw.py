import math

import pytest

from core.path_follower import final_yaw_rate


def test_final_yaw_turn_is_bounded():
    rate, aligned = final_yaw_rate(0.0, 1.0, tolerance=0.03, kp=2.0, maximum=0.35)
    assert not aligned
    assert rate == pytest.approx(0.35)


def test_final_yaw_uses_short_wrapped_direction():
    rate, aligned = final_yaw_rate(math.pi - 0.01, -math.pi + 0.01, tolerance=0.005, kp=1.0, maximum=0.35)
    assert not aligned
    assert 0.0 < rate < 0.03


def test_final_yaw_stops_inside_tolerance():
    assert final_yaw_rate(1.0, 1.02, tolerance=0.03, kp=2.0, maximum=0.35) == (0.0, True)
