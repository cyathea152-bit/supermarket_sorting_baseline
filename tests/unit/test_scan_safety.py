import math
from array import array
from types import SimpleNamespace

from core.scan_safety import ScanSafetyConfig, evaluate_scan


CONFIG = ScanSafetyConfig(
    minimum_valid_points=8,
    minimum_obstacle_cluster_points=3,
)


def scan_with(obstacle_indices=(), obstacle_distance=0.4, invalid_indices=()):
    size = 360
    ranges = [3.0] * size
    for index in obstacle_indices:
        ranges[index % size] = obstacle_distance
    for index in invalid_indices:
        ranges[index % size] = math.nan
    return SimpleNamespace(
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=2 * math.pi / size,
        range_min=0.05,
        range_max=5.0,
    )


def test_nan_scan_values_are_filtered():
    decision = evaluate_scan(scan_with(invalid_indices=range(10)), CONFIG)
    assert decision.valid
    assert decision.valid_points == 350


def test_inf_scan_values_are_filtered():
    scan = scan_with()
    scan.ranges[10] = math.inf
    decision = evaluate_scan(scan, CONFIG)
    assert decision.valid
    assert decision.valid_points == 359


def test_ros_array_ranges_are_accepted():
    scan = scan_with()
    scan.ranges = array("f", scan.ranges)
    assert evaluate_scan(scan, CONFIG).valid


def test_insufficient_valid_scan_causes_stop():
    decision = evaluate_scan(scan_with(invalid_indices=range(360)), CONFIG)
    assert not decision.valid
    assert decision.reason == "insufficient_valid_points"


def test_front_obstacle_causes_emergency_stop():
    decision = evaluate_scan(scan_with(obstacle_indices=range(175, 185)), CONFIG)
    assert decision.front_emergency
    assert decision.reason == "FRONT_OBSTACLE_EMERGENCY"


def test_front_obstacle_causes_slowdown():
    decision = evaluate_scan(
        scan_with(obstacle_indices=range(175, 185), obstacle_distance=0.9), CONFIG
    )
    assert not decision.front_emergency
    assert 0.0 < decision.linear_scale < 1.0


def test_side_obstacle_limits_turning():
    decision = evaluate_scan(scan_with(obstacle_indices=range(265, 276)), CONFIG)
    assert decision.left_side_blocked
    assert decision.reason == "SIDE_OBSTACLE"


def test_rear_obstacle_blocks_reverse():
    decision = evaluate_scan(scan_with(obstacle_indices=range(0, 8)), CONFIG)
    assert decision.rear_emergency
    assert decision.reason == "REAR_OBSTACLE"


def test_single_noise_point_does_not_false_stop():
    decision = evaluate_scan(scan_with(obstacle_indices=[180]), CONFIG)
    assert not decision.front_emergency


def test_obstacle_cluster_triggers_stop():
    decision = evaluate_scan(scan_with(obstacle_indices=[179, 180, 181]), CONFIG)
    assert decision.front_emergency
