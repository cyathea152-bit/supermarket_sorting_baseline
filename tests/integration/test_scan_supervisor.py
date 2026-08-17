import math
from types import SimpleNamespace

from core.scan_safety import ScanSafetyConfig, evaluate_scan
from core.safety_limits import BaseCommandSafety, SafetyConfig, VelocityOverride
from core.safety_reasons import SafetyReason


def guard():
    return BaseCommandSafety(
        SafetyConfig(
            command_publish_hz=50.0,
            command_ttl_sec=0.25,
            max_linear_velocity=0.45,
            max_angular_velocity=1.2,
            max_linear_acceleration=100.0,
            max_angular_acceleration=100.0,
            zero_publish_count_on_shutdown=5,
        )
    )


def scan(obstacle_indices=(), distance=0.4):
    values = [3.0] * 360
    for index in obstacle_indices:
        values[index] = distance
    return SimpleNamespace(
        ranges=values,
        angle_min=-math.pi,
        angle_increment=2 * math.pi / 360,
        range_min=0.05,
        range_max=5.0,
    )


def test_front_obstacle_overrides_nonzero_desired_and_recovers():
    safety = guard()
    safety.receive_desired(0.3, 0.0, stamp=1.0, now=1.0)
    decision = evaluate_scan(
        scan(range(175, 185)), ScanSafetyConfig(minimum_valid_points=8)
    )
    safety.set_sensor_stop(SafetyReason.FRONT_OBSTACLE_EMERGENCY, 1.0)
    safety.set_velocity_override(
        VelocityOverride(linear_scale=decision.linear_scale, block_forward=True)
    )
    stopped = safety.tick(1.01)
    assert stopped.command.is_zero
    assert stopped.safety_state.value == "RECOVERABLE_STOP"
    safety.clear_sensor_stop(SafetyReason.FRONT_OBSTACLE_EMERGENCY, 2.0)
    safety.set_velocity_override(VelocityOverride())
    safety.receive_desired(0.3, 0.0, stamp=2.0, now=2.0)
    resumed = safety.tick(2.01)
    assert resumed.command.linear_x > 0.0


def test_scan_stale_reason_clearing_preserves_external_stop():
    safety = guard()
    safety.set_sensor_stop(SafetyReason.SCAN_STALE, 1.0)
    safety.set_external_stop(SafetyReason.EXTERNAL_RECOVERABLE_STOP.value, 1.0)
    safety.clear_sensor_stop(SafetyReason.SCAN_STALE, 2.0)
    output = safety.tick(2.0)
    assert output.command.is_zero
    assert output.stop_reason == SafetyReason.EXTERNAL_RECOVERABLE_STOP.value


def test_scan_slowdown_scales_forward_command():
    safety = guard()
    safety.receive_desired(0.4, 0.0, stamp=1.0, now=1.0)
    decision = evaluate_scan(
        scan(range(175, 185), distance=0.9), ScanSafetyConfig(minimum_valid_points=8)
    )
    safety.set_velocity_override(VelocityOverride(linear_scale=decision.linear_scale))
    output = safety.tick(1.01)
    assert 0.0 < output.command.linear_x < 0.4


def test_scan_sector_distances_logged():
    decision = evaluate_scan(scan(range(175, 185), distance=0.9))
    fields = decision.sector_distances()
    assert set(fields) == {
        "front_center_distance", "front_left_distance", "front_right_distance",
        "left_side_distance", "right_side_distance", "rear_distance",
    }
    assert fields["front_center_distance"] == 0.9
    invalid = evaluate_scan(SimpleNamespace(ranges=[]))
    assert all(value is None for value in invalid.sector_distances().values())
