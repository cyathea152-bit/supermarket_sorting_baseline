import math
from types import SimpleNamespace

from navigation.costmap import CostmapConfig, Pose2D, RollingLocalCostmap


def scan_front(distance=1.0):
    values = [math.nan] * 9
    values[4] = distance
    return SimpleNamespace(
        ranges=values,
        angle_min=-math.pi / 2,
        angle_increment=math.pi / 8,
        range_min=0.05,
        range_max=5.0,
    )


def costmap(**overrides):
    values = {
        "resolution": 0.1,
        "width": 4.0,
        "height": 4.0,
        "robot_radius": 0.2,
        "inflation_radius": 0.1,
        "obstacle_ttl_sec": 1.0,
        "occupied_threshold": 1,
    }
    values.update(overrides)
    return RollingLocalCostmap(CostmapConfig(**values))


def test_scan_points_update_costmap():
    grid = costmap()
    assert grid.update_scan(scan_front(), Pose2D(0.0, 0.0), 0.0)
    assert grid.obstacle_layer
    assert grid.occupied_cells


def test_robot_footprint_is_inflated():
    grid = costmap()
    grid.insert_obstacle_world(0.8, 0.0, 0.0)
    assert grid.is_occupied_world(0.55, 0.0)


def test_expired_obstacle_is_removed():
    grid = costmap(obstacle_ttl_sec=0.5)
    grid.insert_obstacle_world(0.8, 0.0, 0.0)
    assert grid.obstacle_layer
    grid.clear_expired(0.6)
    assert not grid.obstacle_layer


def test_temporary_block_layer_is_explicit():
    grid = costmap()
    grid.add_temporary_block(10, 10)
    assert grid.is_occupied_cell((10, 10))

