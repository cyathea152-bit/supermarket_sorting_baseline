"""Adapter that passes SearchGoal poses to the M2 planner only."""

from __future__ import annotations

from typing import Protocol

from navigation.costmap import Pose2D, RollingLocalCostmap
from navigation.planner_types import PlanRequest, PlanResult
from navigation.search import SearchGoal
from navigation.delivery import DeliveryGoal


class Planner(Protocol):
    def plan(self, costmap: RollingLocalCostmap, request: PlanRequest) -> PlanResult:
        ...


class NavigationManager:
    """Invoke a planner; publishing velocity remains PathFollower's responsibility."""

    def __init__(
        self,
        planner: Planner,
        costmap: RollingLocalCostmap,
        *,
        planning_timeout_sec: float = 0.20,
    ) -> None:
        if not hasattr(planner, "plan"):
            raise TypeError("planner must provide plan(costmap, request)")
        if not isinstance(costmap, RollingLocalCostmap):
            raise TypeError("costmap must be a RollingLocalCostmap")
        if planning_timeout_sec <= 0.0:
            raise ValueError("planning_timeout_sec must be positive")
        self.planner = planner
        self.costmap = costmap
        self.planning_timeout_sec = float(planning_timeout_sec)

    def plan_to_search_goal(self, goal: SearchGoal, start_pose: Pose2D) -> PlanResult:
        if not isinstance(goal, SearchGoal):
            raise TypeError("goal must be a SearchGoal")
        if not isinstance(start_pose, Pose2D):
            raise TypeError("start_pose must be a Pose2D")
        request = PlanRequest(
            start=(start_pose.x, start_pose.y),
            goal=(goal.goal_pose.x, goal.goal_pose.y),
            planning_timeout_sec=self.planning_timeout_sec,
        )
        return self.planner.plan(self.costmap, request)

    def plan_to_delivery_goal(self, goal: DeliveryGoal, start_pose: Pose2D) -> PlanResult:
        if not isinstance(goal, DeliveryGoal):
            raise TypeError("goal must be a DeliveryGoal")
        if not isinstance(start_pose, Pose2D):
            raise TypeError("start_pose must be a Pose2D")
        request = PlanRequest(
            start=(start_pose.x, start_pose.y),
            goal=(goal.goal_pose.x, goal.goal_pose.y),
            planning_timeout_sec=self.planning_timeout_sec,
        )
        return self.planner.plan(self.costmap, request)
