import inspect

from core.perception import ObjectPose
from navigation import NavigationManager, SearchBehavior, SearchGoal
from navigation.costmap import CostmapConfig, Pose2D, RollingLocalCostmap
from navigation.planner_types import PathPoint, PlanResult
from semantic_map import ObjectInstance, SemanticMap


def instance():
    return ObjectInstance(
        "kele-0001",
        "kele",
        ObjectPose(2.0, 0.0, 1.0, "map", 1.0, 0.9),
        0.8,
        1.0,
    )


def test_search_goal_format():
    target = instance()
    goal = SearchGoal(target, Pose2D(1.4, 0.0, 0.0), 0.8)
    assert goal.target_instance is target
    assert goal.goal_pose.x == 1.4


def test_known_candidate_generates_relative_approach_goal():
    semantic_map = SemanticMap()
    semantic_map.add_instance(instance())
    result = SearchBehavior(approach_distance_m=0.6).generate(
        "kele", semantic_map, Pose2D(0.0, 0.0, 0.0)
    )
    assert result.success
    assert result.reason == "KNOWN_CANDIDATES"
    assert result.goals[0].goal_pose.x == 1.4


def test_unknown_target_without_global_search_areas_is_explicit_failure():
    result = SearchBehavior().generate(
        "kele", SemanticMap(), Pose2D(0.0, 0.0, 0.0)
    )
    assert not result.success
    assert result.reason == "SEARCH_AREA_UNKNOWN"


class FakePlanner:
    def __init__(self):
        self.calls = []

    def plan(self, costmap, request):
        self.calls.append((costmap, request))
        return PlanResult(True, (PathPoint(*request.goal),), "ok", 0.01, 1, costmap.map_version)


def test_navigation_manager_only_calls_planner():
    costmap = RollingLocalCostmap(CostmapConfig(width=5.0, height=5.0))
    planner = FakePlanner()
    manager = NavigationManager(planner, costmap)
    goal = SearchGoal(instance(), Pose2D(1.0, 1.0), 0.8)
    result = manager.plan_to_search_goal(goal, Pose2D(0.0, 0.0))
    assert result.success
    assert len(planner.calls) == 1
    assert planner.calls[0][1].goal == (1.0, 1.0)
    assert not hasattr(manager, "publisher")


def test_navigation_manager_never_publishes_cmd_vel():
    module = __import__("navigation.navigation_manager", fromlist=["NavigationManager"])
    source = inspect.getsource(module)
    assert "create_publisher" not in source
    assert "/cmd_vel" not in source
