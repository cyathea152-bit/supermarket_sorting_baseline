from core.safety_limits import BaseCommandSafety, SafetyConfig
from core.safety_reasons import SafetyReason


def test_navigation_desired_is_zero_while_manipulation_locked():
    safety = BaseCommandSafety(
        SafetyConfig(max_linear_acceleration=100.0, max_angular_acceleration=100.0)
    )
    safety.receive_desired(0.45, 0.5, stamp=1.0, now=1.0)
    safety.set_sensor_stop(
        SafetyReason.MANIPULATION_LOCK,
        1.0,
        source="manipulation_interlock",
    )
    output = safety.tick(1.01)
    assert output.command.is_zero
    assert output.stop_reason == SafetyReason.MANIPULATION_LOCK.value

    safety.clear_sensor_stop(SafetyReason.MANIPULATION_LOCK, 1.02)
    resumed = safety.tick(1.02)
    assert not resumed.command.is_zero
