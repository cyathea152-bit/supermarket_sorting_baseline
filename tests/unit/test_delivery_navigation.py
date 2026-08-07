from navigation import NavigationManager
from navigation.costmap import CostmapConfig, Pose2D, RollingLocalCostmap
from navigation.delivery import DeliveryGoal
from navigation.planner_types import PathPoint, PlanResult


class FakePlanner:
    def __init__(self):
        self.calls = []

    def plan(self, costmap, request):
        self.calls.append(request)
        return PlanResult(True, (PathPoint(*request.goal),), "ok", 0.01, 1, costmap.map_version)


def test_delivery_navigation_uses_planner_only():
    planner = FakePlanner()
    manager = NavigationManager(planner, RollingLocalCostmap(CostmapConfig(width=5.0, height=5.0)))
    goal = DeliveryGoal("kele-1", "slot_1", Pose2D(1.0, 1.0), 0.15, 0.9)
    result = manager.plan_to_delivery_goal(goal, Pose2D(0.0, 0.0))
    assert result.success
    assert planner.calls[0].goal == (1.0, 1.0)
