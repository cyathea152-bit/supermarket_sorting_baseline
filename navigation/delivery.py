"""Generate a planner-only DeliveryGoal from a legally anchored platform."""

from __future__ import annotations

import math
from dataclasses import dataclass

from delivery import DeliveryPlatformModel
from navigation.costmap import Pose2D


@dataclass(frozen=True)
class DeliveryGoal:
    instance_id: str
    delivery_slot_id: str
    goal_pose: Pose2D
    maximum_linear_velocity: float
    confidence: float

    def __post_init__(self) -> None:
        if not isinstance(self.goal_pose, Pose2D):
            raise TypeError("goal_pose must be Pose2D")
        if not math.isfinite(self.maximum_linear_velocity) or not 0.0 < self.maximum_linear_velocity < 0.45:
            raise ValueError("delivery maximum velocity must be below 0.45 m/s")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be in [0, 1]")


@dataclass(frozen=True)
class DeliveryGoalResult:
    success: bool
    goal: DeliveryGoal | None
    reason: str


def generate_delivery_goal(
    platform: DeliveryPlatformModel,
    *,
    instance_id: str,
    delivery_slot_id: str,
) -> DeliveryGoalResult:
    if not platform.navigation_ready:
        return DeliveryGoalResult(False, None, "DELIVERY_PLATFORM_POSE_UNKNOWN")
    pose = platform.resolve_world_pose(delivery_slot_id)
    confidence = platform.platform_pose.confidence
    return DeliveryGoalResult(
        True,
        DeliveryGoal(
            instance_id,
            delivery_slot_id,
            Pose2D(pose.x, pose.y, pose.yaw),
            platform.delivery_max_linear_velocity,
            confidence,
        ),
        "OK",
    )
