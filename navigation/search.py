"""Generate navigation-ready search goals without fixed shelf coordinates."""

from __future__ import annotations

import math
from dataclasses import dataclass

from navigation.costmap import Pose2D
from semantic_map import ObjectInstance, SemanticMap


@dataclass(frozen=True)
class SearchGoal:
    target_instance: ObjectInstance | None
    goal_pose: Pose2D
    confidence: float

    def __post_init__(self) -> None:
        if self.target_instance is not None and not isinstance(
            self.target_instance, ObjectInstance
        ):
            raise TypeError("target_instance must be an ObjectInstance or None")
        if not isinstance(self.goal_pose, Pose2D):
            raise TypeError("goal_pose must be a Pose2D")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("search goal confidence must be finite and in [0, 1]")


@dataclass(frozen=True)
class SearchPlanResult:
    success: bool
    goals: tuple[SearchGoal, ...]
    reason: str

    def __post_init__(self) -> None:
        if self.success != bool(self.goals):
            raise ValueError("successful search plans must contain goals")
        if not self.reason:
            raise ValueError("search plan reason cannot be empty")


class SearchBehavior:
    """Prefer known object candidates, otherwise use explicit configured areas."""

    def __init__(
        self,
        *,
        approach_distance_m: float = 0.60,
        search_area_goals: tuple[Pose2D, ...] = (),
    ) -> None:
        if not math.isfinite(approach_distance_m) or approach_distance_m <= 0.0:
            raise ValueError("approach_distance_m must be finite and positive")
        if any(not isinstance(goal, Pose2D) for goal in search_area_goals):
            raise TypeError("search_area_goals must contain Pose2D values")
        self.approach_distance_m = approach_distance_m
        self.search_area_goals = tuple(search_area_goals)

    def generate(
        self,
        target_kind: str,
        semantic_map: SemanticMap,
        robot_pose: Pose2D,
    ) -> SearchPlanResult:
        if not isinstance(semantic_map, SemanticMap):
            raise TypeError("semantic_map must be a SemanticMap")
        if not isinstance(robot_pose, Pose2D):
            raise TypeError("robot_pose must be a Pose2D")
        candidates = semantic_map.query_object(target_kind)
        if candidates:
            goals = tuple(self._goal_for_instance(instance, robot_pose) for instance in candidates)
            return SearchPlanResult(True, goals, "KNOWN_CANDIDATES")
        if not self.search_area_goals:
            return SearchPlanResult(False, (), "SEARCH_AREA_UNKNOWN")
        goals = tuple(SearchGoal(None, pose, 0.1) for pose in self.search_area_goals)
        return SearchPlanResult(True, goals, "CONFIGURED_SEARCH_AREAS")

    def _goal_for_instance(
        self, instance: ObjectInstance, robot_pose: Pose2D
    ) -> SearchGoal:
        dx = instance.pose.x - robot_pose.x
        dy = instance.pose.y - robot_pose.y
        distance = math.hypot(dx, dy)
        if distance <= self.approach_distance_m or distance == 0.0:
            goal_pose = Pose2D(robot_pose.x, robot_pose.y, robot_pose.yaw)
        else:
            unit_x = dx / distance
            unit_y = dy / distance
            goal_x = instance.pose.x - unit_x * self.approach_distance_m
            goal_y = instance.pose.y - unit_y * self.approach_distance_m
            goal_yaw = math.atan2(dy, dx)
            goal_pose = Pose2D(goal_x, goal_y, goal_yaw)
        confidence = min(instance.confidence, instance.pose.confidence)
        return SearchGoal(instance, goal_pose, confidence)
