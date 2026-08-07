from navigation.a_star import AStarPlanner
from navigation.costmap import CostmapConfig, RollingLocalCostmap
from navigation.planner_types import PlanRequest, PlannerFailureReason


def grid(**overrides):
    values = {
        "resolution": 0.2,
        "width": 4.0,
        "height": 4.0,
        "robot_radius": 0.0,
        "inflation_radius": 0.0,
        "obstacle_ttl_sec": 10.0,
        "occupied_threshold": 1,
    }
    values.update(overrides)
    return RollingLocalCostmap(CostmapConfig(**values))


def test_astar_finds_free_path():
    costmap = grid()
    result = AStarPlanner().plan(costmap, PlanRequest((-1.0, -1.0), (1.0, 1.0)))
    assert result.success
    assert result.path


def test_astar_reports_no_path():
    costmap = grid()
    for gy in range(costmap.cells_y):
        costmap.add_temporary_block(costmap.cells_x // 2, gy)
    result = AStarPlanner().plan(costmap, PlanRequest((-1.0, 0.0), (1.0, 0.0)))
    assert not result.success
    assert result.reason == PlannerFailureReason.NO_PATH.value


def test_start_in_obstacle_is_rejected():
    costmap = grid()
    costmap.insert_obstacle_world(-1.0, -1.0, 0.0)
    result = AStarPlanner().plan(costmap, PlanRequest((-1.0, -1.0), (1.0, 1.0)))
    assert result.reason == PlannerFailureReason.START_OCCUPIED.value


def test_goal_in_obstacle_is_rejected():
    costmap = grid()
    costmap.insert_obstacle_world(1.0, 1.0, 0.0)
    result = AStarPlanner().plan(costmap, PlanRequest((-1.0, -1.0), (1.0, 1.0)))
    assert result.reason == PlannerFailureReason.GOAL_OCCUPIED.value


def test_empty_path_is_not_success():
    costmap = grid()
    result = AStarPlanner().plan(costmap, PlanRequest((0.0, 0.0), (0.0, 0.0)))
    assert result.success
    assert result.path


def test_planner_timeout_is_reported():
    costmap = grid(width=20.0, height=20.0)
    result = AStarPlanner(max_expanded_nodes=1).plan(
        costmap, PlanRequest((-9.0, -9.0), (9.0, 9.0))
    )
    assert not result.success
    assert result.reason == PlannerFailureReason.PLANNER_TIMEOUT.value


def test_path_cannot_cross_inflated_obstacle():
    costmap = grid(robot_radius=0.2, inflation_radius=0.2)
    costmap.insert_obstacle_world(0.0, 0.0, 0.0)
    result = AStarPlanner().plan(costmap, PlanRequest((-1.0, 0.0), (1.0, 0.0)))
    assert result.success
    assert not costmap.path_intersects(result.path)
