from navigation.costmap import CostmapConfig, Pose2D, RollingLocalCostmap
from navigation.planner_types import PathPoint
from core.path_follower import PathFollower, PathFollowerConfig


PATH = (PathPoint(0.0, 0.0), PathPoint(1.0, 0.0), PathPoint(2.0, 0.0))


def follower(**overrides):
    values = {
        "linear_speed": 0.2,
        "max_angular_speed": 1.0,
        "heading_kp": 2.0,
        "lookahead_distance": 0.3,
        "goal_tolerance": 0.1,
        "path_deviation_threshold": 0.5,
        "no_progress_timeout_sec": 1.0,
        "minimum_progress_distance": 0.05,
        "obstacle_stop_replan_count": 2,
        "replan_cooldown_sec": 0.5,
    }
    values.update(overrides)
    return PathFollower(PathFollowerConfig(**values))


def map_for_path():
    return RollingLocalCostmap(
        CostmapConfig(
            resolution=0.1,
            width=5.0,
            height=4.0,
            robot_radius=0.2,
            inflation_radius=0.1,
            obstacle_ttl_sec=2.0,
        )
    )


def test_path_follower_tracks_path():
    controller = follower()
    controller.set_path(PATH, 0.0)
    output = controller.tick(Pose2D(0.0, 0.0, 0.0), 0.1, costmap=map_for_path())
    assert output.reason == "TRACKING"
    assert output.command.linear_x > 0.0


def test_path_blocked_triggers_replan():
    controller = follower(obstacle_stop_replan_count=1)
    grid = map_for_path()
    grid.insert_obstacle_world(1.0, 0.0, 0.0)
    controller.set_path(PATH, 0.0)
    output = controller.tick(Pose2D(0.0, 0.0, 0.0), 0.1, costmap=grid)
    assert output.replan_requested
    assert output.reason == "PATH_BLOCKED"
    assert output.command.is_zero


def test_no_progress_triggers_replan():
    controller = follower(no_progress_timeout_sec=0.1)
    controller.set_path(PATH, 0.0)
    controller.tick(Pose2D(0.0, 0.0, 0.0), 0.0, costmap=map_for_path())
    output = controller.tick(Pose2D(0.0, 0.0, 0.0), 0.2, costmap=map_for_path())
    assert output.replan_requested
    assert output.reason == "NO_PROGRESS"


def test_sensor_stale_stops_path_follower():
    controller = follower()
    controller.set_path(PATH, 0.0)
    output = controller.tick(
        Pose2D(0.0, 0.0, 0.0), 0.1, costmap=map_for_path(), sensors_ready=False
    )
    assert output.command.is_zero
    assert output.reason == "SENSOR_STALE"


def test_goal_is_reported_reached():
    controller = follower()
    controller.set_path(PATH, 0.0)
    output = controller.tick(Pose2D(2.0, 0.0, 0.0), 0.1, costmap=map_for_path())
    assert output.reached_goal
    assert output.command.is_zero
